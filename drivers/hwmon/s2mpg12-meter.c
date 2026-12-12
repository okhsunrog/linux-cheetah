// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power meters of the Samsung S2MPG12 and S2MPG13 PMICs (Google gs201)
 *
 * Each PMIC has twelve meter channels. A channel samples one of the PMIC's
 * own bucks or LDOs, or the voltage across an external shunt resistor, and
 * adds the power of every sample into a 41-bit accumulator. Setting ASYNC_RD
 * latches all accumulators and the 20-bit sample count into readable
 * registers and clears them. So, between two latches,
 *
 *   average power = acc * resolution / count
 *   energy        = average power * time between the latches
 *
 * The second is acc * resolution / sample rate with the rate measured from
 * the count, as Google's driver does: the PMIC's clock is only good to
 * 12.5%, which this keeps out of the energy.
 *
 * The meter can get stuck with its sample count saturated, and then only
 * its software reset in the MT_TRIM block brings it back. The driver resets
 * it when a latch shows a saturated count, more samples than the elapsed
 * time allows, or the same values as the previous latch, at most once per
 * ten minutes. It does not reset it otherwise: on S2MPG13 the same reset
 * restarts the NTC thermistor engine (s2mpg13-adc), which also carries the
 * PMIC's own over-temperature shutdown.
 *
 * The other way round, s2mpg13-adc resets the meter when it (re)starts the
 * NTC engine. So every latch reads the meter's configuration back and
 * writes it again if it was lost (that window is dropped), and a window
 * with fewer samples than its time allows only counts the samples taken.
 *
 * The register layout and the per-rail resolutions come from Google's GPL
 * sources (s2mpg1x-meter.h, s2mpg12/13-powermeter.c and odpm.c).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* The same meter registers (type 0xa) on S2MPG12 and S2MPG13 */
#define S2MPG12_METER_CTRL1		0x08
#define   S2MPG12_METER_EN		BIT(0)
#define   S2MPG12_EXT_METER_EN		BIT(1)
#define   S2MPG12_INT_SAMP_RATE		GENMASK(4, 2)
#define S2MPG12_METER_CTRL2		0x09
#define   S2MPG12_ASYNC_RD		BIT(7)
#define   S2MPG12_EXT_CHANNEL_EN	GENMASK(5, 3)
#define   S2MPG12_EXT_SAMP_RATE		GENMASK(2, 0)
#define S2MPG12_METER_CTRL4		0x0b	/* channels 0-7, 0: power */
#define S2MPG12_METER_CTRL5		0x0c
#define   S2MPG12_ACC_MODE_HI		GENMASK(3, 0)	/* channels 8-11 */
#define S2MPG12_METER_BUCKEN1		0x0f	/* and BUCKEN2 */
#define S2MPG12_METER_MUXSEL(ch)	(0x11 + (ch))
#define   S2MPG12_MUXSEL		GENMASK(6, 0)
#define S2MPG12_METER_ACC_DATA(ch)	(0x63 + 6 * (ch))
#define S2MPG12_METER_ACC_COUNT		0xab

/* What every latch reads back: CTRL1 to MUXSEL11 */
#define S2MPG12_METER_CFG_LEN		(S2MPG12_METER_MUXSEL(11) - \
					 S2MPG12_METER_CTRL1 + 1)

/* S2MPG13 only: the NTC engine in the same block, see s2mpg13-adc */
#define S2MPG13_METER_CTRL3		0x0a	/* NTC channel enables */
#define   S2MPG13_NTC_SAMP_RATE		GENMASK(7, 5)	/* in CTRL1 */
#define S2MPG13_METER_NTC_THR		0x3d	/* OT_WARN0 to UT_WARN7 */
#define S2MPG13_METER_NTC_THR_LEN	24

/* MT_TRIM block (type 0xe): the register differs, the reset bit does not */
#define S2MPG12_MT_TRIM_METER_RST	BIT(7)
#define S2MPG12_METER_RST_DELAY_US	2

#define S2MPG12_METER_CHANNELS		12
#define S2MPG12_ACC_BITS		41
#define S2MPG12_COUNT_BITS		20
#define S2MPG12_COUNT_MAX		GENMASK(S2MPG12_COUNT_BITS - 1, 0)

/* The least time between two resets for a stuck meter */
#define S2MPG12_RESET_HOLDOFF_MS	(10 * 60 * MSEC_PER_SEC)

/* 125 Hz: the rate Google uses, and ACC_COUNT then lasts 139 minutes */
#define S2MPG12_INT_125HZ		4
#define S2MPG12_RATE_HZ			125
/* 31.25 Hz for the external channels, as stock programs them */
#define S2MPG12_EXT_31P25HZ		2
#define S2MPG12_FLUSH_PERIOD		(30 * 60 * HZ)
/* The count can saturate legitimately after a window this long (sleep) */
#define S2MPG12_SATURATE_US		((s64)S2MPG12_COUNT_MAX * 8 * USEC_PER_SEC / \
					 (9 * S2MPG12_RATE_HZ))

/*
 * The measured sample rate is used for a window of at least 20 samples,
 * whose latch took less than 100 ms and whose rate is within the clock's
 * 12.5% (Google's limits); otherwise the nominal one.
 */
#define S2MPG12_RATE_MIN_COUNT		20
#define S2MPG12_RATE_MAX_IO_US		(100 * USEC_PER_MSEC)

#define S2MPG12_INTERVAL_MIN_MS		100
#define S2MPG12_INTERVAL_MAX_MS		60000
#define S2MPG12_INTERVAL_DEF_MS		1000

/* Multiplexer inputs: bucks at 0x01-0x10, LDOn at 0x20 + n */
#define BUCK(n)		(n)
#define BUCKD		0x0b
#define BUCKA		0x0c
#define BUCKC		0x0d
#define BUCKBOOST	0x10
#define LDO(n)		(0x20 + (n))
#define VSEN_C(n)	(0x5c + (n))	/* external shunts, n = 0..2 */
#define MUX_TABLE_SIZE	0x40

/* Power resolution in picowatts per LSB (Google's mW/LSB * 1e9) */
#define CMS		6105006
#define CMD		12210012
#define CMT		18315018
#define VM		12210012
#define BB		10989011
#define DVS_NLDO_150	457875
#define PLDO_150	915751
#define NLDO_300	915751
#define PLDO_300	1831502
#define NLDO_450	1373626
#define PLDO_600	3663004
#define DVS_NLDO_800	1221001
#define NLDO_800	2442002
#define PLDO_800	4884005
#define NLDO_1200	1418251

/*
 * External channels: the resolution is VRAIL (2.1978021 mV/LSB) times
 * VSHUNT (0.7935698 mA/LSB per 10 mOhm) times the trim (8), divided by the
 * shunt resistance: this constant is pW/LSB times micro-ohms.
 */
#define EXT_PW_UOHM		139528749835ULL
#define EXT_SHUNT_MIN_UOHM	1000

static const u32 s2mpg12_res_pw[MUX_TABLE_SIZE] = {
	[BUCK(1)] = CMS,	[BUCK(2)] = CMT,	[BUCK(3)] = CMD,
	[BUCK(4)] = CMS,	[BUCK(5)] = CMT,	[BUCK(6)] = CMS,
	[BUCK(7)] = CMS,	[BUCK(8)] = CMS,	[BUCK(9)] = CMS,
	[BUCK(10)] = CMT,
	[LDO(1)] = NLDO_300,	[LDO(2)] = PLDO_800,	[LDO(3)] = NLDO_300,
	[LDO(4)] = PLDO_150,	[LDO(5)] = DVS_NLDO_150, [LDO(6)] = NLDO_450,
	[LDO(7)] = DVS_NLDO_800, [LDO(8)] = NLDO_300,	[LDO(9)] = PLDO_150,
	[LDO(10)] = PLDO_150,	[LDO(11)] = DVS_NLDO_800, [LDO(12)] = DVS_NLDO_800,
	[LDO(13)] = DVS_NLDO_800, [LDO(14)] = PLDO_150,	[LDO(15)] = DVS_NLDO_800,
	[LDO(16)] = NLDO_800,	[LDO(17)] = DVS_NLDO_800, [LDO(18)] = PLDO_150,
	[LDO(19)] = DVS_NLDO_800, [LDO(20)] = PLDO_150,	[LDO(21)] = PLDO_300,
	[LDO(22)] = DVS_NLDO_800, [LDO(23)] = PLDO_150,	[LDO(24)] = PLDO_600,
	[LDO(25)] = PLDO_150,	[LDO(26)] = PLDO_300,	[LDO(27)] = PLDO_150,
	[LDO(28)] = NLDO_450,
};

static const u32 s2mpg13_res_pw[MUX_TABLE_SIZE] = {
	[BUCK(1)] = CMT,	[BUCK(2)] = CMT,	[BUCK(3)] = CMS,
	[BUCK(4)] = CMS,	[BUCK(5)] = CMS,	[BUCK(6)] = CMS,
	[BUCK(7)] = VM,		[BUCK(8)] = CMS,	[BUCK(9)] = CMS,
	[BUCK(10)] = CMS,	[BUCKD] = VM,		[BUCKA] = VM,
	[BUCKC] = CMS,		[BUCKBOOST] = BB,
	[LDO(1)] = DVS_NLDO_800, [LDO(2)] = NLDO_800,	[LDO(3)] = NLDO_800,
	[LDO(4)] = PLDO_150,	[LDO(5)] = PLDO_150,	[LDO(6)] = PLDO_150,
	[LDO(7)] = PLDO_150,	[LDO(8)] = NLDO_1200,	[LDO(9)] = DVS_NLDO_150,
	[LDO(10)] = PLDO_150,	[LDO(11)] = PLDO_150,	[LDO(12)] = PLDO_300,
	[LDO(13)] = PLDO_150,	[LDO(14)] = PLDO_300,	[LDO(15)] = PLDO_150,
	[LDO(16)] = PLDO_150,	[LDO(17)] = PLDO_150,	[LDO(18)] = PLDO_150,
	[LDO(19)] = PLDO_150,	[LDO(20)] = PLDO_150,	[LDO(21)] = NLDO_800,
	[LDO(22)] = PLDO_150,	[LDO(23)] = DVS_NLDO_800, [LDO(24)] = DVS_NLDO_800,
	[LDO(25)] = DVS_NLDO_800, [LDO(26)] = NLDO_300,	[LDO(27)] = PLDO_300,
	[LDO(28)] = PLDO_150,
};

struct s2mpg12_meter_variant {
	const char *name;
	const u32 *res_pw;
	unsigned int mt_trim_reg;
	bool ntc;		/* S2MPG13: the NTC engine shares the reset */
};

struct s2mpg12_meter_channel {
	const char *label;
	u64 res_pw;		/* picowatts per LSB */
	u64 energy_uj;
	u32 energy_rem_pj;
	u64 power_uw;		/* average over the last latch window */
	u8 mux;
	bool used;
};

/* A register field the configuration sets, read back on every latch */
struct s2mpg12_meter_field {
	u8 reg;
	u8 mask;
	u8 val;
};

#define S2MPG12_METER_FIELDS		(6 + S2MPG12_METER_CHANNELS)

struct s2mpg12_meter_stats {
	u64 latches;
	u64 nominal_rate;	/* windows counted at the nominal rate */
	u64 short_windows;	/* fewer samples than the time allows */
	u64 reconfigs;		/* configuration found lost */
	u64 resets;
	u64 dropped;
	u32 last_count;
	s64 last_elapsed_us;
};

struct s2mpg12_meter {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *mt_trim;
	unsigned int mt_trim_reg;
	bool ntc;
	struct mutex lock;	/* the latch and the channel totals */
	struct delayed_work flush;
	ktime_t last;		/* boot time of the last latch */
	ktime_t last_reset;
	bool reset_done;
	unsigned int interval_ms;
	u16 bucken;
	bool ext;
	struct s2mpg12_meter_field cfg[S2MPG12_METER_FIELDS];
	unsigned int n_cfg;
	u64 prev_acc[S2MPG12_METER_CHANNELS];
	u32 prev_count;
	struct s2mpg12_meter_stats stats;
	struct s2mpg12_meter_channel ch[S2MPG12_METER_CHANNELS];
};

static bool reset_at_probe;
module_param(reset_at_probe, bool, 0644);
MODULE_PARM_DESC(reset_at_probe,
		 "Reset the meter at probe, as Google's driver does (default: only when stuck)");

static bool s2mpg12_meter_is_ext(u32 mux)
{
	return mux >= VSEN_C(0) && mux <= VSEN_C(2);
}

/* Bit in BUCKEN1/2 that enables metering of a buck, or -1 */
static int s2mpg12_meter_bucken_bit(u8 mux)
{
	if (mux >= BUCK(1) && mux <= BUCKA)
		return mux - 1;
	if (mux == BUCKC)	/* shares BUCKA's bit in Google's gs201 DT */
		return BUCKA - 1;
	if (mux == BUCKBOOST)
		return 12;
	return -1;
}

/*
 * Whether the sample rate measured over a window can be trusted: enough
 * samples, a latch that was not held up, and a rate within the clock's
 * tolerance. A meter that was stopped or reset during the window falls
 * below that, and then the nominal rate counts the samples it did take.
 */
static bool s2mpg12_meter_rate_ok(u32 count, s64 elapsed_us, s64 io_us)
{
	u64 expected;

	if (count < S2MPG12_RATE_MIN_COUNT || elapsed_us <= 0 ||
	    io_us >= S2MPG12_RATE_MAX_IO_US)
		return false;

	/* count / elapsed within 7/8 and 9/8 of the nominal rate */
	expected = (u64)elapsed_us * S2MPG12_RATE_HZ;

	return (u64)count * 8 * USEC_PER_SEC >= expected * 7 &&
	       (u64)count * 8 * USEC_PER_SEC <= expected * 9;
}

static void s2mpg12_meter_account(struct s2mpg12_meter_channel *ch, u64 acc,
				  u32 count, s64 elapsed_us, bool rate_ok)
{
	u64 power_pw, pj;

	if (!count)
		return;

	power_pw = mul_u64_u64_div_u64(acc, ch->res_pw, count);
	if (rate_ok)
		pj = mul_u64_u64_div_u64(power_pw, elapsed_us, USEC_PER_SEC);
	else
		pj = mul_u64_u64_div_u64(acc, ch->res_pw, S2MPG12_RATE_HZ);

	pj += ch->energy_rem_pj;
	ch->energy_uj += div_u64_rem(pj, 1000000, &ch->energy_rem_pj);
	ch->power_uw = div_u64(power_pw, 1000000);
}

/*
 * Latch the accumulators and the count, which also clears them, and read
 * them. *latched is the boot time right after the latch was requested,
 * where one window ends and the next starts; *io_us how long the request
 * took.
 */
static int s2mpg12_meter_snapshot(struct s2mpg12_meter *m, u64 *acc, u32 *count,
				  ktime_t *latched, s64 *io_us)
{
	u8 buf[6 * S2MPG12_METER_CHANNELS];
	unsigned int val;
	ktime_t start;
	int i, ret;

	start = ktime_get_boottime();
	ret = regmap_set_bits(m->regmap, S2MPG12_METER_CTRL2, S2MPG12_ASYNC_RD);
	if (ret)
		return ret;
	*latched = ktime_get_boottime();
	*io_us = ktime_us_delta(*latched, start);

	/* Up to one internal sample period (8 ms) on gs201 */
	ret = regmap_read_poll_timeout(m->regmap, S2MPG12_METER_CTRL2, val,
				       !(val & S2MPG12_ASYNC_RD), 500, 20000);
	if (ret)
		return ret;

	/* All twelve in one go: nine ACPM transfers rather than twelve */
	ret = regmap_bulk_read(m->regmap, S2MPG12_METER_ACC_DATA(0), buf,
			       sizeof(buf));
	if (ret)
		return ret;

	for (i = 0; i < S2MPG12_METER_CHANNELS; i++)
		acc[i] = ((u64)get_unaligned_le16(&buf[6 * i + 4]) << 32 |
			  get_unaligned_le32(&buf[6 * i])) &
			 GENMASK_ULL(S2MPG12_ACC_BITS - 1, 0);

	ret = regmap_bulk_read(m->regmap, S2MPG12_METER_ACC_COUNT, buf, 3);
	if (ret)
		return ret;
	*count = get_unaligned_le24(buf) & GENMASK(S2MPG12_COUNT_BITS - 1, 0);

	return 0;
}

/* The NTC engine's settings, which the meter reset must not lose */
struct s2mpg13_meter_ntc {
	unsigned int ctrl1;
	unsigned int ctrl3;
	u8 thr[S2MPG13_METER_NTC_THR_LEN];
};

static int s2mpg13_meter_ntc_read(struct s2mpg12_meter *m,
				  struct s2mpg13_meter_ntc *ntc)
{
	int ret;

	ret = regmap_read(m->regmap, S2MPG12_METER_CTRL1, &ntc->ctrl1);
	if (ret)
		return ret;
	ret = regmap_read(m->regmap, S2MPG13_METER_CTRL3, &ntc->ctrl3);
	if (ret)
		return ret;

	return regmap_bulk_read(m->regmap, S2MPG13_METER_NTC_THR, ntc->thr,
				sizeof(ntc->thr));
}

/*
 * Stock resets the meter with the NTC engine running and its thresholds
 * programmed, so they are expected to survive the reset. Should they not,
 * write back what was there before and say so.
 */
static int s2mpg13_meter_ntc_restore(struct s2mpg12_meter *m,
				     const struct s2mpg13_meter_ntc *old)
{
	struct s2mpg13_meter_ntc now;
	int ret;

	ret = s2mpg13_meter_ntc_read(m, &now);
	if (ret)
		return ret;

	if (memcmp(now.thr, old->thr, sizeof(now.thr))) {
		dev_warn(m->dev, "the reset changed the NTC thresholds (%*ph), restoring %*ph\n",
			 (int)sizeof(now.thr), now.thr,
			 (int)sizeof(old->thr), old->thr);
		ret = regmap_bulk_write(m->regmap, S2MPG13_METER_NTC_THR,
					old->thr, sizeof(old->thr));
		if (ret)
			return ret;
	}

	if ((now.ctrl1 ^ old->ctrl1) & S2MPG13_NTC_SAMP_RATE) {
		dev_warn(m->dev, "the reset changed the NTC rate (CTRL1 %#x), restoring %#x\n",
			 now.ctrl1, old->ctrl1);
		ret = regmap_update_bits(m->regmap, S2MPG12_METER_CTRL1,
					 S2MPG13_NTC_SAMP_RATE, old->ctrl1);
		if (ret)
			return ret;
	}

	/* Written right after a reset, as the NTC engine wants it */
	if (now.ctrl3 != old->ctrl3) {
		dev_warn(m->dev, "the reset changed the NTC channels (%#x), restoring %#x\n",
			 now.ctrl3, old->ctrl3);
		ret = regmap_write(m->regmap, S2MPG13_METER_CTRL3, old->ctrl3);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * The meter software reset: pulse the reset bit in MT_TRIM low, then turn
 * the meter back on. The configuration is written again afterwards. The
 * update goes through ACPM's read-modify-write, so the other bits of the
 * MT_TRIM register keep their factory values.
 */
static int s2mpg12_meter_reset(struct s2mpg12_meter *m)
{
	struct s2mpg13_meter_ntc ntc;
	int ret;

	if (m->ntc) {
		ret = s2mpg13_meter_ntc_read(m, &ntc);
		if (ret)
			return ret;
	}

	ret = regmap_clear_bits(m->mt_trim, m->mt_trim_reg,
				S2MPG12_MT_TRIM_METER_RST);
	if (ret)
		return ret;
	ret = regmap_set_bits(m->mt_trim, m->mt_trim_reg,
			      S2MPG12_MT_TRIM_METER_RST);
	if (ret)
		return ret;

	fsleep(S2MPG12_METER_RST_DELAY_US);

	m->last_reset = ktime_get_boottime();
	m->reset_done = true;
	m->stats.resets++;

	if (m->ntc) {
		ret = s2mpg13_meter_ntc_restore(m, &ntc);
		if (ret)
			return ret;
	}

	return regmap_set_bits(m->regmap, S2MPG12_METER_CTRL1, S2MPG12_METER_EN);
}

static int s2mpg12_meter_configure(struct s2mpg12_meter *m)
{
	struct regmap *regmap = m->regmap;
	unsigned int meter_en = S2MPG12_METER_EN;
	u8 buf[2];
	int i, ret;

	ret = regmap_update_bits(regmap, S2MPG12_METER_CTRL1,
				 S2MPG12_INT_SAMP_RATE,
				 FIELD_PREP(S2MPG12_INT_SAMP_RATE,
					    S2MPG12_INT_125HZ));
	if (ret)
		return ret;

	for (i = 0; i < S2MPG12_METER_CHANNELS; i++) {
		if (!m->ch[i].used)
			continue;
		ret = regmap_update_bits(regmap, S2MPG12_METER_MUXSEL(i),
					 S2MPG12_MUXSEL, m->ch[i].mux);
		if (ret)
			return ret;
	}

	if (m->ext)
		meter_en |= S2MPG12_EXT_METER_EN;

	put_unaligned_le16(m->bucken, buf);
	ret = regmap_bulk_write(regmap, S2MPG12_METER_BUCKEN1, buf, sizeof(buf));
	if (ret)
		return ret;

	/* Accumulate power, not current, on every channel */
	ret = regmap_write(regmap, S2MPG12_METER_CTRL4, 0);
	if (ret)
		return ret;
	ret = regmap_clear_bits(regmap, S2MPG12_METER_CTRL5,
				S2MPG12_ACC_MODE_HI);
	if (ret)
		return ret;

	/*
	 * The external channel enables only change with the ext meter off.
	 * All three are on, and the external rate is stock's, as Google's
	 * driver sets them.
	 */
	if (meter_en & S2MPG12_EXT_METER_EN) {
		ret = regmap_clear_bits(regmap, S2MPG12_METER_CTRL1,
					S2MPG12_EXT_METER_EN);
		if (ret)
			return ret;
		ret = regmap_update_bits(regmap, S2MPG12_METER_CTRL2,
					 S2MPG12_EXT_CHANNEL_EN |
					 S2MPG12_EXT_SAMP_RATE,
					 S2MPG12_EXT_CHANNEL_EN |
					 FIELD_PREP(S2MPG12_EXT_SAMP_RATE,
						    S2MPG12_EXT_31P25HZ));
		if (ret)
			return ret;
	}

	return regmap_set_bits(regmap, S2MPG12_METER_CTRL1, meter_en);
}

static const struct s2mpg12_meter_field *
s2mpg12_meter_check_config(struct s2mpg12_meter *m, u8 *val);

/*
 * Configure the meter and start a new latch window, dropping the current.
 * A field that does not read back as written right away is not checked
 * any more, so that it cannot have the meter configured on every latch;
 * CTRL1, with the enables, is always checked.
 */
static int s2mpg12_meter_start(struct s2mpg12_meter *m)
{
	u64 acc[S2MPG12_METER_CHANNELS];
	const struct s2mpg12_meter_field *f;
	s64 io_us;
	u32 count;
	u8 val;
	int ret;

	ret = s2mpg12_meter_configure(m);
	if (ret)
		return ret;

	while ((f = s2mpg12_meter_check_config(m, &val))) {
		if (IS_ERR(f))
			return PTR_ERR(f);
		if (f == &m->cfg[0])
			break;
		dev_warn(m->dev, "meter register %#x reads %#x after writing %#x (mask %#x): not checked\n",
			 f->reg, val, f->val, f->mask);
		m->cfg[f - m->cfg] = m->cfg[--m->n_cfg];
	}

	ret = s2mpg12_meter_snapshot(m, acc, &count, &m->last, &io_us);
	if (ret)
		return ret;

	m->prev_count = 0;

	return 0;
}

/* Reset and configure the meter, and start a new latch window */
static int s2mpg12_meter_restart(struct s2mpg12_meter *m)
{
	int ret;

	ret = s2mpg12_meter_reset(m);
	if (ret)
		return ret;

	return s2mpg12_meter_start(m);
}

/* The register fields s2mpg12_meter_configure() sets */
static void s2mpg12_meter_add_field(struct s2mpg12_meter *m, u8 reg, u8 mask,
				    u8 val)
{
	if (WARN_ON(m->n_cfg >= ARRAY_SIZE(m->cfg)))
		return;

	m->cfg[m->n_cfg++] = (struct s2mpg12_meter_field){ reg, mask, val };
}

static void s2mpg12_meter_init_fields(struct s2mpg12_meter *m)
{
	u8 ctrl1_mask = S2MPG12_METER_EN | S2MPG12_INT_SAMP_RATE;
	u8 ctrl1 = S2MPG12_METER_EN |
		   FIELD_PREP(S2MPG12_INT_SAMP_RATE, S2MPG12_INT_125HZ);
	int i;

	if (m->ext) {
		ctrl1_mask |= S2MPG12_EXT_METER_EN;
		ctrl1 |= S2MPG12_EXT_METER_EN;
	}
	s2mpg12_meter_add_field(m, S2MPG12_METER_CTRL1, ctrl1_mask, ctrl1);

	if (m->ext)
		s2mpg12_meter_add_field(m, S2MPG12_METER_CTRL2,
					S2MPG12_EXT_CHANNEL_EN |
					S2MPG12_EXT_SAMP_RATE,
					S2MPG12_EXT_CHANNEL_EN |
					FIELD_PREP(S2MPG12_EXT_SAMP_RATE,
						   S2MPG12_EXT_31P25HZ));

	s2mpg12_meter_add_field(m, S2MPG12_METER_CTRL4, 0xff, 0);
	s2mpg12_meter_add_field(m, S2MPG12_METER_CTRL5, S2MPG12_ACC_MODE_HI, 0);
	s2mpg12_meter_add_field(m, S2MPG12_METER_BUCKEN1, 0xff, m->bucken);
	s2mpg12_meter_add_field(m, S2MPG12_METER_BUCKEN1 + 1, 0xff,
				m->bucken >> 8);

	for (i = 0; i < S2MPG12_METER_CHANNELS; i++)
		if (m->ch[i].used)
			s2mpg12_meter_add_field(m, S2MPG12_METER_MUXSEL(i),
						S2MPG12_MUXSEL, m->ch[i].mux);
}

/*
 * Read the configuration back: s2mpg13-adc resets the meter and stops it
 * while it restarts the NTC engine, and anything else (a previous kernel,
 * the bootloader after a warm reset) may have changed it. Returns the first
 * field that differs, NULL if none, or an ERR_PTR.
 */
static const struct s2mpg12_meter_field *
s2mpg12_meter_check_config(struct s2mpg12_meter *m, u8 *val)
{
	u8 buf[S2MPG12_METER_CFG_LEN];
	unsigned int i;
	int ret;

	ret = regmap_bulk_read(m->regmap, S2MPG12_METER_CTRL1, buf, sizeof(buf));
	if (ret)
		return ERR_PTR(ret);

	for (i = 0; i < m->n_cfg; i++) {
		const struct s2mpg12_meter_field *f = &m->cfg[i];

		*val = buf[f->reg - S2MPG12_METER_CTRL1];
		if ((*val & f->mask) != f->val)
			return f;
	}

	return NULL;
}

/*
 * A stuck meter shows a saturated count, more samples than the time since
 * the last latch allows (the datasheet gives the internal clock a 12.5%
 * tolerance, and two more samples, 16 ms, cover a slow latch), or exactly
 * the values of the previous latch.
 */
static bool s2mpg12_meter_stuck(struct s2mpg12_meter *m, const u64 *acc,
				u32 count, s64 elapsed_us)
{
	bool moving = false;
	int i;

	if (count == S2MPG12_COUNT_MAX)
		return true;

	if (count > div_s64(elapsed_us * S2MPG12_RATE_HZ * 9,
			    8 * USEC_PER_SEC) + 2)
		return true;

	if (!count || count != m->prev_count)
		return false;

	for (i = 0; i < S2MPG12_METER_CHANNELS; i++) {
		if (!m->ch[i].used)
			continue;
		if (acc[i] != m->prev_acc[i])
			return false;
		if (acc[i])
			moving = true;
	}

	return moving;
}

/*
 * At most one reset per S2MPG12_RESET_HOLDOFF_MS: on S2MPG13 each one also
 * restarts the NTC engine, whose readings are missing for a round.
 */
static bool s2mpg12_meter_may_reset(struct s2mpg12_meter *m)
{
	return !m->reset_done ||
	       ktime_ms_delta(ktime_get_boottime(), m->last_reset) >=
	       S2MPG12_RESET_HOLDOFF_MS;
}

/* Fewer samples than the time allows: stopped or reset during the window */
static bool s2mpg12_meter_short(u32 count, s64 elapsed_us)
{
	s64 expected = div_s64(elapsed_us * S2MPG12_RATE_HZ, USEC_PER_SEC);

	return expected >= S2MPG12_RATE_MIN_COUNT &&
	       (s64)count + 2 < div_s64(expected * 7, 8);
}

/* Latch the accumulators and add them up; recover a lost or stuck meter */
static int s2mpg12_meter_latch(struct s2mpg12_meter *m)
{
	u64 acc[S2MPG12_METER_CHANNELS];
	const struct s2mpg12_meter_field *f;
	s64 elapsed_us, io_us;
	bool rate_ok;
	ktime_t now;
	u32 count;
	u8 val;
	int i, ret;

	lockdep_assert_held(&m->lock);

	ret = s2mpg12_meter_snapshot(m, acc, &count, &now, &io_us);
	if (ret == -ETIMEDOUT && s2mpg12_meter_may_reset(m)) {
		dev_warn(m->dev, "meter does not latch, resetting it\n");
		m->stats.dropped++;
		return s2mpg12_meter_restart(m);
	}
	if (ret)
		return ret;

	elapsed_us = ktime_us_delta(now, m->last);
	m->stats.latches++;
	m->stats.last_count = count;
	m->stats.last_elapsed_us = elapsed_us;

	f = s2mpg12_meter_check_config(m, &val);
	if (IS_ERR(f))
		return PTR_ERR(f);
	if (f) {
		dev_warn_ratelimited(m->dev,
				     "meter register %#x is %#x, not %#x (mask %#x): configuring it again\n",
				     f->reg, val, f->val, f->mask);
		m->stats.reconfigs++;
		m->stats.dropped++;
		return s2mpg12_meter_start(m);
	}

	/* A long sleep without a latch: nothing wrong, but nothing to count */
	if (count == S2MPG12_COUNT_MAX && elapsed_us >= S2MPG12_SATURATE_US) {
		dev_info(m->dev, "no latch for %lld s, sample count saturated: window dropped\n",
			 div_s64(elapsed_us, USEC_PER_SEC));
		m->stats.dropped++;
		goto next;
	}

	if (s2mpg12_meter_stuck(m, acc, count, elapsed_us)) {
		m->stats.dropped++;
		if (!s2mpg12_meter_may_reset(m)) {
			dev_warn_ratelimited(m->dev,
					     "meter stuck (%u samples in %lld ms) again since its reset, window dropped\n",
					     count, div_s64(elapsed_us, USEC_PER_MSEC));
			m->last = now;
			m->prev_count = count;
			memcpy(m->prev_acc, acc, sizeof(m->prev_acc));
			return -ENODATA;
		}
		dev_warn(m->dev, "meter stuck (%u samples in %lld ms), resetting it\n",
			 count, div_s64(elapsed_us, USEC_PER_MSEC));
		return s2mpg12_meter_restart(m);
	}

	if (s2mpg12_meter_short(count, elapsed_us)) {
		dev_dbg(m->dev, "%u samples in %lld ms: the meter was stopped or reset\n",
			count, div_s64(elapsed_us, USEC_PER_MSEC));
		m->stats.short_windows++;
	}

	rate_ok = s2mpg12_meter_rate_ok(count, elapsed_us, io_us);
	if (!rate_ok)
		m->stats.nominal_rate++;

	for (i = 0; i < S2MPG12_METER_CHANNELS; i++)
		if (m->ch[i].used)
			s2mpg12_meter_account(&m->ch[i], acc[i], count,
					      elapsed_us, rate_ok);

next:
	m->last = now;
	m->prev_count = count;
	memcpy(m->prev_acc, acc, sizeof(m->prev_acc));

	return 0;
}

static int s2mpg12_meter_refresh(struct s2mpg12_meter *m)
{
	lockdep_assert_held(&m->lock);

	if (ktime_ms_delta(ktime_get_boottime(), m->last) < m->interval_ms)
		return 0;

	return s2mpg12_meter_latch(m);
}

/* ACC_COUNT saturates after 139 minutes: latch well before that */
static void s2mpg12_meter_flush(struct work_struct *work)
{
	struct s2mpg12_meter *m = container_of(to_delayed_work(work),
					       struct s2mpg12_meter, flush);
	int ret;

	mutex_lock(&m->lock);
	ret = s2mpg12_meter_latch(m);
	mutex_unlock(&m->lock);
	if (ret)
		dev_warn(m->dev, "latching the accumulators failed: %d\n", ret);

	queue_delayed_work(system_power_efficient_wq, &m->flush,
			   S2MPG12_FLUSH_PERIOD);
}

static int s2mpg12_meter_read(struct device *dev, enum hwmon_sensor_types type,
			      u32 attr, int channel, long *val)
{
	struct s2mpg12_meter *m = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&m->lock);

	switch (type) {
	case hwmon_chip:
		if (attr != hwmon_chip_update_interval)
			return -EOPNOTSUPP;
		*val = m->interval_ms;
		return 0;
	case hwmon_power:
		if (attr != hwmon_power_average)
			return -EOPNOTSUPP;
		ret = s2mpg12_meter_refresh(m);
		if (ret)
			return ret;
		*val = min_t(u64, m->ch[channel].power_uw, LONG_MAX);
		return 0;
	case hwmon_energy64:
		if (attr != hwmon_energy_input)
			return -EOPNOTSUPP;
		ret = s2mpg12_meter_refresh(m);
		if (ret)
			return ret;
		*(s64 *)val = min_t(u64, m->ch[channel].energy_uj, S64_MAX);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int s2mpg12_meter_read_string(struct device *dev,
				     enum hwmon_sensor_types type, u32 attr,
				     int channel, const char **str)
{
	struct s2mpg12_meter *m = dev_get_drvdata(dev);

	*str = m->ch[channel].label;

	return 0;
}

static int s2mpg12_meter_write(struct device *dev, enum hwmon_sensor_types type,
			       u32 attr, int channel, long val)
{
	struct s2mpg12_meter *m = dev_get_drvdata(dev);

	if (type != hwmon_chip || attr != hwmon_chip_update_interval)
		return -EOPNOTSUPP;

	guard(mutex)(&m->lock);
	m->interval_ms = clamp_val(val, S2MPG12_INTERVAL_MIN_MS,
				   S2MPG12_INTERVAL_MAX_MS);

	return 0;
}

static umode_t s2mpg12_meter_is_visible(const void *data,
					enum hwmon_sensor_types type,
					u32 attr, int channel)
{
	const struct s2mpg12_meter *m = data;

	if (type == hwmon_chip)
		return attr == hwmon_chip_update_interval ? 0644 : 0;

	if (channel >= S2MPG12_METER_CHANNELS || !m->ch[channel].used)
		return 0;

	return 0444;
}

#define S2MPG12_P	(HWMON_P_AVERAGE | HWMON_P_LABEL)
#define S2MPG12_E	(HWMON_E_INPUT | HWMON_E_LABEL)

static const struct hwmon_channel_info * const s2mpg12_meter_info[] = {
	HWMON_CHANNEL_INFO(chip, HWMON_C_UPDATE_INTERVAL),
	HWMON_CHANNEL_INFO(power,
			   S2MPG12_P, S2MPG12_P, S2MPG12_P, S2MPG12_P,
			   S2MPG12_P, S2MPG12_P, S2MPG12_P, S2MPG12_P,
			   S2MPG12_P, S2MPG12_P, S2MPG12_P, S2MPG12_P),
	HWMON_CHANNEL_INFO(energy64,
			   S2MPG12_E, S2MPG12_E, S2MPG12_E, S2MPG12_E,
			   S2MPG12_E, S2MPG12_E, S2MPG12_E, S2MPG12_E,
			   S2MPG12_E, S2MPG12_E, S2MPG12_E, S2MPG12_E),
	NULL
};

static const struct hwmon_ops s2mpg12_meter_ops = {
	.is_visible = s2mpg12_meter_is_visible,
	.read = s2mpg12_meter_read,
	.read_string = s2mpg12_meter_read_string,
	.write = s2mpg12_meter_write,
};

static const struct hwmon_chip_info s2mpg12_meter_chip_info = {
	.ops = &s2mpg12_meter_ops,
	.info = s2mpg12_meter_info,
};

static int s2mpg12_meter_stats_show(struct seq_file *sf, void *data)
{
	struct s2mpg12_meter *m = sf->private;
	const struct s2mpg12_meter_stats *st = &m->stats;
	u64 rate_mhz = 0;

	guard(mutex)(&m->lock);

	if (st->last_elapsed_us > 0)
		rate_mhz = div64_u64((u64)st->last_count * 1000 * USEC_PER_SEC,
				     st->last_elapsed_us);

	seq_printf(sf, "latches: %llu\n", st->latches);
	seq_printf(sf, "last_count: %u\n", st->last_count);
	seq_printf(sf, "last_elapsed_us: %lld\n", st->last_elapsed_us);
	seq_printf(sf, "last_rate_mhz: %llu\n", rate_mhz);
	seq_printf(sf, "nominal_rate_windows: %llu\n", st->nominal_rate);
	seq_printf(sf, "short_windows: %llu\n", st->short_windows);
	seq_printf(sf, "reconfigs: %llu\n", st->reconfigs);
	seq_printf(sf, "resets: %llu\n", st->resets);
	seq_printf(sf, "dropped_windows: %llu\n", st->dropped);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(s2mpg12_meter_stats);

static void s2mpg12_meter_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

static int s2mpg12_meter_parse(struct s2mpg12_meter *m,
			       const struct s2mpg12_meter_variant *variant)
{
	struct device *dev = m->dev;
	struct s2mpg12_meter_channel *ch;
	u32 reg, mux, shunt;
	int bit, ret;

	/* Boards that do not describe the meter leave it alone */
	if (!dev_fwnode(dev))
		return -ENODEV;

	device_for_each_child_node_scoped(dev, child) {
		ret = fwnode_property_read_u32(child, "reg", &reg);
		if (ret || reg >= S2MPG12_METER_CHANNELS)
			return dev_err_probe(dev, -EINVAL, "%pfw: bad reg\n",
					     child);
		ch = &m->ch[reg];
		if (ch->used)
			return dev_err_probe(dev, -EINVAL,
					     "channel %u described twice\n", reg);

		ret = fwnode_property_read_u32(child, "samsung,source", &mux);
		if (ret)
			return dev_err_probe(dev, ret, "%pfw: no samsung,source\n",
					     child);

		if (s2mpg12_meter_is_ext(mux)) {
			ret = fwnode_property_read_u32(child,
						       "shunt-resistor-micro-ohms",
						       &shunt);
			if (ret || shunt < EXT_SHUNT_MIN_UOHM)
				return dev_err_probe(dev, -EINVAL,
						     "%pfw: bad shunt resistor\n",
						     child);
			ch->res_pw = div_u64(EXT_PW_UOHM, shunt);
		} else if (mux < MUX_TABLE_SIZE && variant->res_pw[mux]) {
			ch->res_pw = variant->res_pw[mux];
		} else {
			return dev_err_probe(dev, -EINVAL,
					     "%pfw: unsupported source %#x\n",
					     child, mux);
		}

		if (fwnode_property_read_string(child, "label", &ch->label))
			ch->label = devm_kasprintf(dev, GFP_KERNEL, "%s_ch%u",
						   variant->name, reg);
		if (!ch->label)
			return -ENOMEM;

		ch->mux = mux;
		ch->used = true;

		bit = s2mpg12_meter_bucken_bit(mux);
		if (bit >= 0)
			m->bucken |= BIT(bit);
		if (s2mpg12_meter_is_ext(mux))
			m->ext = true;
	}

	for (reg = 0; reg < S2MPG12_METER_CHANNELS; reg++)
		if (m->ch[reg].used)
			return 0;

	return dev_err_probe(dev, -ENODEV, "no meter channels described\n");
}

static int s2mpg12_meter_probe(struct platform_device *pdev)
{
	const struct s2mpg12_meter_variant *variant;
	struct device *dev = &pdev->dev;
	struct s2mpg12_meter *m;
	struct device *hwmon;
	struct dentry *dir;
	int ret;

	/* matched by the cell's DT node (and so autoloaded), or by its name */
	variant = device_get_match_data(&pdev->dev);
	if (!variant)
		variant = (const void *)platform_get_device_id(pdev)->driver_data;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;

	m->dev = dev;
	platform_set_drvdata(pdev, m);
	m->interval_ms = S2MPG12_INTERVAL_DEF_MS;

	ret = devm_mutex_init(dev, &m->lock);
	if (ret)
		return ret;

	m->regmap = dev_get_regmap(dev->parent, "meter");
	if (!m->regmap)
		return dev_err_probe(dev, -ENODEV, "no meter regmap\n");

	m->mt_trim = dev_get_regmap(dev->parent, "mt_trim");
	if (!m->mt_trim)
		return dev_err_probe(dev, -ENODEV, "no mt_trim regmap\n");
	m->mt_trim_reg = variant->mt_trim_reg;

	m->ntc = variant->ntc;

	ret = s2mpg12_meter_parse(m, variant);
	if (ret)
		return ret;
	s2mpg12_meter_init_fields(m);

	/*
	 * Configure the meter and throw away whatever was accumulated before.
	 * A meter a previous boot left stuck shows at the first latch and is
	 * reset then, or here if it does not even latch; reset_at_probe resets
	 * it here in any case, as Google's driver does.
	 */
	mutex_lock(&m->lock);
	if (reset_at_probe) {
		ret = s2mpg12_meter_restart(m);
	} else {
		ret = s2mpg12_meter_start(m);
		if (ret == -ETIMEDOUT) {
			dev_warn(dev, "meter does not latch, resetting it\n");
			ret = s2mpg12_meter_restart(m);
		}
	}
	mutex_unlock(&m->lock);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the meter\n");

	ret = devm_delayed_work_autocancel(dev, &m->flush, s2mpg12_meter_flush);
	if (ret)
		return ret;
	queue_delayed_work(system_power_efficient_wq, &m->flush,
			   S2MPG12_FLUSH_PERIOD);

	hwmon = devm_hwmon_device_register_with_info(dev, variant->name, m,
						     &s2mpg12_meter_chip_info,
						     NULL);
	if (IS_ERR(hwmon))
		return PTR_ERR(hwmon);

	/* What the latches found, for bring-up: /sys/kernel/debug/<dev>/stats */
	dir = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("stats", 0444, dir, m, &s2mpg12_meter_stats_fops);

	return devm_add_action_or_reset(dev, s2mpg12_meter_debugfs_remove, dir);
}

/*
 * Latch around system sleep, so that the time up to the suspend is one
 * window and the sleep the next, counted at resume. The meter is expected
 * to keep sampling while the SoC sleeps; if it does not, the sleep window
 * is short of samples and counts only those. The driver does not wake the
 * system to latch: a sleep longer than the counter's range (about two
 * hours at 125 Hz) saturates it and is dropped.
 */
static int s2mpg12_meter_suspend(struct device *dev)
{
	struct s2mpg12_meter *m = dev_get_drvdata(dev);
	int ret;

	cancel_delayed_work_sync(&m->flush);

	mutex_lock(&m->lock);
	ret = s2mpg12_meter_latch(m);
	mutex_unlock(&m->lock);
	if (ret)
		dev_warn(dev, "latching before suspend failed: %d\n", ret);

	return 0;
}

static int s2mpg12_meter_resume(struct device *dev)
{
	struct s2mpg12_meter *m = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&m->lock);
	ret = s2mpg12_meter_latch(m);
	mutex_unlock(&m->lock);
	if (ret)
		dev_warn(dev, "latching after resume failed: %d\n", ret);

	queue_delayed_work(system_power_efficient_wq, &m->flush,
			   S2MPG12_FLUSH_PERIOD);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mpg12_meter_pm_ops, s2mpg12_meter_suspend,
				s2mpg12_meter_resume);

static const struct s2mpg12_meter_variant s2mpg12_variant = {
	.name = "s2mpg12",
	.res_pw = s2mpg12_res_pw,
	.mt_trim_reg = 0x29,
};

static const struct s2mpg12_meter_variant s2mpg13_variant = {
	.name = "s2mpg13",
	.res_pw = s2mpg13_res_pw,
	.mt_trim_reg = 0x34,
	.ntc = true,
};

static const struct platform_device_id s2mpg12_meter_id[] = {
	{ "s2mpg12-meter", (kernel_ulong_t)&s2mpg12_variant },
	{ "s2mpg13-meter", (kernel_ulong_t)&s2mpg13_variant },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpg12_meter_id);

/*
 * The mfd cells carry the meter's DT node, so the device's modalias is the OF
 * one: without this table the module isn't loaded by itself.
 */
static const struct of_device_id s2mpg12_meter_of_match[] = {
	{ .compatible = "samsung,s2mpg12-meter", .data = &s2mpg12_variant },
	{ .compatible = "samsung,s2mpg13-meter", .data = &s2mpg13_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpg12_meter_of_match);

static struct platform_driver s2mpg12_meter_driver = {
	.driver = {
		.name = "s2mpg12-meter",
		.of_match_table = s2mpg12_meter_of_match,
		.pm = pm_sleep_ptr(&s2mpg12_meter_pm_ops),
	},
	.probe = s2mpg12_meter_probe,
	.id_table = s2mpg12_meter_id,
};
module_platform_driver(s2mpg12_meter_driver);

MODULE_DESCRIPTION("Samsung S2MPG12/S2MPG13 power meter driver");
MODULE_LICENSE("GPL");
