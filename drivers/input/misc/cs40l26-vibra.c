// SPDX-License-Identifier: GPL-2.0
/*
 * Cirrus Logic CS40L26 boosted haptic driver, minimal force-feedback support
 *
 * The CS40L26 is a Halo Core DSP with a boosted class-D amplifier for linear
 * resonant actuators. Its ROM firmware boots out of reset; this driver kills
 * the core, loads the RAM firmware (cs40l26.wmfw), the wavetable (cs40l26.bin)
 * and its tuning files through cs_dsp, applies the board's boost limits and then
 * plays force-feedback effects: FF_RUMBLE and FF_SINE through the firmware's
 * buzz generator, FF_CUSTOM as a waveform of the wavetable or of the ROM. The
 * firmware ends an effect by itself. The device plays one at a time: a new
 * effect takes the place of the one that is playing.
 *
 * FF_CUSTOM takes two words of custom data, the bank (0: wavetable, 1: ROM)
 * and the index of the waveform, as the CS40L50 driver and Cirrus Logic's own
 * driver for this part do. The magnitude scales the waveform, with 0 as full
 * scale too, because those drivers ignore it. A length of 0 plays the
 * waveform to its end; to repeat it, it needs a length.
 *
 * The sequence and register layout follow Cirrus Logic's GPL driver for this
 * part as shipped in Google's Pixel kernels (google-modules/amplifiers/cs40l26).
 * Not supported yet: hibernation (the DSP is kept out of hibernate while the
 * driver is bound), the IRQ (mailbox writes are polled; amplifier errors are
 * not released), OWT waveforms, VBST brownout prevention and calibration.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/cirrus/cs_dsp.h>
#include <linux/firmware/cirrus/wmfw.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/int_log.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

/* Control port registers */
#define CS40L26_DEVID			0x0000
#define CS40L26_REVID			0x0004
#define CS40L26_TEST_KEY_CTRL		0x0040
#define CS40L26_GLOBAL_ENABLES		0x2014
#define CS40L26_BLOCK_ENABLES2		0x201c
#define CS40L26_ERROR_RELEASE		0x2034
#define CS40L26_PWRMGT_CTL		0x2900
#define CS40L26_REFCLK_INPUT		0x2c04
#define CS40L26_PLL_REFCLK_DETECT_0	0x2c28
#define CS40L26_VBST_CTL_1		0x3800
#define CS40L26_VBST_CTL_2		0x3804
#define CS40L26_BST_IPK_CTL		0x3808
#define CS40L26_TEST_LBST		0x391c
#define CS40L26_TST_DAC_MSM_CONFIG	0x7404
#define CS40L26_VPBR_CONFIG		0x6404
#define CS40L26_VIRTUAL1_MBOX_1		0x13020

/* DSP memory and core */
#define CS40L26_XMEM_PACKED_0		0x2000000
#define CS40L26_SYS_INFO_ID		0x25e0000
#define CS40L26_XMEM_UNPACKED24_0	0x2800000
#define CS40L26_CORE_BASE		0x2b80000
#define CS40L26_CCM_CORE_CONTROL	0x2bc1000
#define CS40L26_YMEM_PACKED_0		0x2c00000
#define CS40L26_YMEM_UNPACKED24_0	0x3400000
#define CS40L26_PMEM_0			0x3800000
#define CS40L26_LASTREG			0x3c7dfe8

#define CS40L26_CCM_CORE_KILL		0x00000080
#define CS40L26_CCM_CORE_RESET		0x00000281

/* ROM firmware locations, revisions A1, B0 and B1 */
#define CS40L26_ROM_PM_CUR_STATE	0x2800370
#define CS40L26_ROM_HALO_STATE		0x2800fa8
#define CS40L26_ROM_EVENT_MAP		0x2806fc4

/* IDs */
#define CS40L26_DEVID_MASK		GENMASK(23, 0)
#define CS40L26_REVID_MASK		GENMASK(7, 0)
#define CS40L26_DEVID_A			0x40a260
#define CS40L26_DEVID_L27_A		0x40a270
#define CS40L26_REVID_A1		0xa1
#define CS40L26_REVID_B0		0xb0
#define CS40L26_REVID_B1		0xb1

/* Bits and values */
#define CS40L26_GLOBAL_EN		BIT(0)
#define CS40L26_BST_SHORT_ERR		BIT(2)
#define CS40L26_MEM_RDY			BIT(1)
#define CS40L26_PLL_REFCLK_OPEN_LOOP	BIT(11)
#define CS40L26_SPK_DEFAULT_HIZ		BIT(28)
#define CS40L26_SPK_DEFAULT_HIZ_H16	0x1133
#define CS40L26_BST_CTL_MASK		GENMASK(7, 0)
#define CS40L26_BST_CTL_SEL_MASK	GENMASK(1, 0)
#define CS40L26_BST_CTL_LIM_EN		BIT(2)
#define CS40L26_EVENT_MAP_GPI_DISABLE	0x1ff
#define CS40L26_TEST_KEY_UNLOCK1	0x55
#define CS40L26_TEST_KEY_UNLOCK2	0xaa
#define CS40L26_TEST_KEY_LOCK		0x00
#define CS40L26_DISABLE_EXPL_MODE	0x0100c080

#define CS40L26_BST_IPK_UA_MIN		800000
#define CS40L26_BST_IPK_UA_MAX		4800000
#define CS40L26_BST_IPK_UA_STEP		50000
#define CS40L26_BST_UV_MIN		2500000
#define CS40L26_BST_UV_MAX		11000000
#define CS40L26_BST_UV_STEP		50000

/* VP input brownout prevention: Cirrus GPL reset-policy defaults. */
#define CS40L26_VPBR_ENABLE		BIT(12)
#define CS40L26_VPBR_DEFAULT_MASK	GENMASK(31, 24)
#define CS40L26_VPBR_THRESHOLD_MIN_UV	2497000
#define CS40L26_VPBR_THRESHOLD_MAX_UV	3874000
#define CS40L26_VPBR_THRESHOLD_STEP_UV	47000
#define CS40L26_VPBR_THRESHOLD_OFFSET	51
#define CS40L26_VPBR_POLICY		((9 << 8) | (1 << 12) | (2 << 16) | \
					 (1 << 19) | (5 << 21))

/* Mailbox */
#define CS40L26_MBOX_PREVENT_HIBER	0x02000003
#define CS40L26_MBOX_STOP_PLAYBACK	0x05000000
#define CS40L26_BUZZGEN_INDEX		0x01800081	/* BUZZ_EFFECTS2 */
#define CS40L26_RAM_INDEX		0x01000000	/* first waveform of the bank */
#define CS40L26_ROM_INDEX		0x01800000
#define CS40L26_NUM_ROM_WAVES		39

/* Firmware algorithms (ROM IDs; RAM builds differ above bit 15) */
#define CS40L26_ALGO_ID_MASK		GENMASK(15, 0)
#define CS40L26_BUZZGEN_ALGO		0x1f202
#define CS40L26_PM_ALGO			0x1f206
#define CS40L26_VIBEGEN_ALGO		0x100bd
#define CS40L26_EXT_ALGO		0x4013c

#define CS40L26_DSP_STATE_SHUTDOWN	1
#define CS40L26_DSP_STATE_STANDBY	2
#define CS40L26_DSP_STATE_ACTIVE	3
#define CS40L26_HALO_STATE_RUN		2

/* Timing */
#define CS40L26_RESET_PULSE_US		1500
#define CS40L26_CP_READY_US		6000
#define CS40L26_BST_SETTLE_US		10000
#define CS40L26_POLL_US			1000
#define CS40L26_MBOX_TRIES		10
#define CS40L26_MBOX_ACK_POLL_US	200
#define CS40L26_STATE_TIMEOUT_US	1000000

/* Buzz generator */
#define CS40L26_BUZZ_FREQ_MIN		100
#define CS40L26_BUZZ_FREQ_MAX		250
#define CS40L26_BUZZ_LEVEL_MAX		0xff
#define CS40L26_BUZZ_DURATION_UNIT_MS	4

/* SOURCE_ATTENUATION, in steps of 0.25 dB */
#define CS40L26_ATTEN_PER_DECADE	80
#define CS40L26_ATTEN_MUTE		400

/* Playback */
#define CS40L26_MAX_EFFECTS		32
#define CS40L26_ENVELOPE_STEP_MS	20
#define CS40L26_PLAY_MARGIN_MS		100
#define CS40L26_CTL_UNKNOWN		U32_MAX		/* controls have 24 bits */

#define CS40L26_FW_NAME			"cs40l26.wmfw"
#define CS40L26_WT_NAME			"cs40l26.bin"
#define CS40L26_SVC_NAME		"cs40l26-svc.bin"
#define CS40L26_DVL_NAME		"cs40l26-dvl.bin"

/* Optional: the wavetable, and the tuning of the closed loop and of the voltage limiter */
static const char * const cs40l26_coeff_names[] = {
	CS40L26_WT_NAME, CS40L26_SVC_NAME, CS40L26_DVL_NAME,
};

static unsigned int max_buzz_ms = 10000;
module_param(max_buzz_ms, uint, 0644);
MODULE_PARM_DESC(max_buzz_ms, "Upper limit for one effect, in ms; the firmware stops it there");

enum cs40l26_bank {
	CS40L26_BANK_RAM,
	CS40L26_BANK_ROM,
};

enum cs40l26_wseqs {
	CS40L26_PSEQ,
	CS40L26_NUM_WSEQS,
};

enum cs40l26_play_ctl {
	CS40L26_CTL_BUZZ_DURATION,
	CS40L26_CTL_TIMEOUT,
	CS40L26_CTL_ATTENUATION,
	CS40L26_NUM_PLAY_CTLS,
};

static const struct {
	const char *name;
	unsigned int alg;
} cs40l26_play_ctls[CS40L26_NUM_PLAY_CTLS] = {
	[CS40L26_CTL_BUZZ_DURATION] = { "BUZZ_EFFECTS2_BUZZ_DURATION", CS40L26_BUZZGEN_ALGO },
	[CS40L26_CTL_TIMEOUT] = { "TIMEOUT_MS", CS40L26_VIBEGEN_ALGO },
	[CS40L26_CTL_ATTENUATION] = { "SOURCE_ATTENUATION", CS40L26_EXT_ALGO },
};

struct cs40l26_ctl {
	u32 reg;
	u32 val;			/* what the firmware has */
};

struct cs40l26_effect {
	u32 trigger;			/* mailbox command, 0 if the slot is free */
	u16 magnitude;			/* 0xffff is full scale */
	u16 length;			/* ms, 0: until stopped, or the whole waveform */
	u16 delay;			/* ms */
	struct ff_envelope envelope;
};

struct cs40l26 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	struct input_dev *input;
	struct cs_dsp dsp;
	struct cs_dsp_wseq wseqs[CS40L26_NUM_WSEQS];
	struct delayed_work play_work;

	struct mutex lock;		/* the DSP and the fields below */
	struct cs40l26_effect effects[CS40L26_MAX_EFFECTS];
	struct cs40l26_ctl ctls[CS40L26_NUM_PLAY_CTLS];
	ktime_t started;		/* the effect that is playing */
	ktime_t busy_until;		/* the firmware has ended it by then */
	u32 playing;			/* its trigger */
	bool stop_needed;

	spinlock_t play_lock;		/* requests: the fields below */
	int play_id;			/* effect to play, -1 to stop */
	unsigned int play_count;	/* rounds left, with this one */
	bool play_start;		/* from its beginning */
	bool suspended;
	bool dead;

	u16 gain;			/* 0xffff is full scale */
	u32 devid;
	u32 revid;
	u32 bst_ipk_ua;
	u32 bst_uv;
	u32 f0_hz;
	u32 redc_uohm;
	u32 vpbr_uv;
	u32 num_waves;			/* in the wavetable */
};

static const struct regmap_config cs40l26_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = CS40L26_LASTREG,
	.cache_type = REGCACHE_NONE,
};

static const struct cs_dsp_region cs40l26_dsp_regions[] = {
	{ .type = WMFW_HALO_PM_PACKED, .base = CS40L26_PMEM_0 },
	{ .type = WMFW_HALO_XM_PACKED, .base = CS40L26_XMEM_PACKED_0 },
	{ .type = WMFW_HALO_YM_PACKED, .base = CS40L26_YMEM_PACKED_0 },
	{ .type = WMFW_ADSP2_XM, .base = CS40L26_XMEM_UNPACKED24_0 },
	{ .type = WMFW_ADSP2_YM, .base = CS40L26_YMEM_UNPACKED24_0 },
};

/* Revision A1/B0/B1 errata, applied by the firmware's power-on sequence */
static const struct reg_sequence cs40l26_a1_errata[] = {
	{ CS40L26_PLL_REFCLK_DETECT_0, 0x00000000 },
	{ CS40L26_TEST_KEY_CTRL, CS40L26_TEST_KEY_UNLOCK1 },
	{ CS40L26_TEST_KEY_CTRL, CS40L26_TEST_KEY_UNLOCK2 },
	{ CS40L26_TEST_LBST, CS40L26_DISABLE_EXPL_MODE },
	{ CS40L26_TEST_KEY_CTRL, CS40L26_TEST_KEY_LOCK },
};

/*
 * Write a mailbox command and wait until the firmware clears it. The part
 * NAKs the first access while it wakes, so the write itself is retried.
 */
static int cs40l26_mbox_write(struct cs40l26 *cs40l26, u32 cmd)
{
	unsigned int val;
	int i, ret;

	for (i = 0; i < CS40L26_MBOX_TRIES; i++) {
		ret = regmap_write(cs40l26->regmap, CS40L26_VIRTUAL1_MBOX_1, cmd);
		if (!ret)
			break;
		usleep_range(CS40L26_POLL_US, CS40L26_POLL_US + 100);
	}
	if (ret) {
		dev_err(cs40l26->dev, "Mailbox write %#010x failed: %d\n", cmd, ret);
		return ret;
	}

	ret = regmap_read_poll_timeout(cs40l26->regmap, CS40L26_VIRTUAL1_MBOX_1,
				       val, !val, CS40L26_MBOX_ACK_POLL_US,
				       CS40L26_POLL_US * CS40L26_MBOX_TRIES);
	if (ret)
		dev_err(cs40l26->dev, "Mailbox %#010x not acknowledged (%#x)\n",
			cmd, val);

	return ret;
}

/*
 * Find an XM control by its exact name. RAM firmware builds relocate an
 * algorithm by changing the upper bits of its ID (BUZZGEN is 0x1f202 in ROM
 * and 0x4f202 in cs40l26.wmfw), so like Cirrus' own driver this matches on
 * the low 16 bits only. Caller holds dsp.pwr_lock.
 */
static struct cs_dsp_coeff_ctl *
cs40l26_find_ctl(struct cs40l26 *cs40l26, const char *name, unsigned int alg)
{
	struct cs_dsp_coeff_ctl *ctl;
	size_t len = strlen(name);

	lockdep_assert_held(&cs40l26->dsp.pwr_lock);

	list_for_each_entry(ctl, &cs40l26->dsp.ctl_list, list) {
		if (ctl->alg_region.type != WMFW_ADSP2_XM ||
		    (ctl->alg_region.alg & CS40L26_ALGO_ID_MASK) !=
		    (alg & CS40L26_ALGO_ID_MASK))
			continue;
		if (ctl->subname && ctl->subname_len == len &&
		    !memcmp(ctl->subname, name, len))
			return ctl;
	}

	return NULL;
}

/* Address of an XM firmware control; caller holds dsp.pwr_lock */
static int cs40l26_ctl_reg(struct cs40l26 *cs40l26, const char *name,
			   unsigned int alg, u32 *reg)
{
	struct cs_dsp_coeff_ctl *ctl;

	ctl = cs40l26_find_ctl(cs40l26, name, alg);
	if (!ctl) {
		dev_err(cs40l26->dev, "Firmware control %s (%#x) not found\n",
			name, alg);
		return -ENOENT;
	}

	*reg = CS40L26_XMEM_UNPACKED24_0 +
	       (ctl->alg_region.base + ctl->offset) * sizeof(u32);

	return 0;
}

static int cs40l26_ctl_write(struct cs40l26 *cs40l26, const char *name,
			     unsigned int alg, u32 val)
{
	u32 reg;
	int ret;

	ret = cs40l26_ctl_reg(cs40l26, name, alg, &reg);
	if (ret)
		return ret;

	return regmap_write(cs40l26->regmap, reg, val);
}

static int cs40l26_ctl_read(struct cs40l26 *cs40l26, const char *name,
			    unsigned int alg, u32 *val)
{
	u32 reg;
	int ret;

	ret = cs40l26_ctl_reg(cs40l26, name, alg, &reg);
	if (ret)
		return ret;

	return regmap_read(cs40l26->regmap, reg, val);
}

static int cs40l26_wait_dsp_state(struct cs40l26 *cs40l26, u32 reg,
				  unsigned int a, unsigned int b)
{
	unsigned int state;
	int ret;

	ret = regmap_read_poll_timeout(cs40l26->regmap, reg, state,
				       state == a || state == b,
				       20 * USEC_PER_MSEC,
				       CS40L26_STATE_TIMEOUT_US);
	if (ret)
		dev_err(cs40l26->dev, "DSP state %u, expected %u or %u\n",
			state, a, b);

	return ret;
}

/* Probe-time checks and quiescing while the ROM firmware runs */
static int cs40l26_rom_prepare(struct cs40l26 *cs40l26)
{
	struct regmap *regmap = cs40l26->regmap;
	unsigned int val;
	int ret, i;

	/* Open-loop PLL, so a stray trigger can't lock up the DSP while loading */
	ret = regmap_set_bits(regmap, CS40L26_REFCLK_INPUT,
			      CS40L26_PLL_REFCLK_OPEN_LOOP);
	if (ret)
		return ret;

	/* No ROM effect on the GPI press/release events */
	for (i = 0; i < 2; i++) {
		ret = regmap_write(regmap, CS40L26_ROM_EVENT_MAP + i * sizeof(u32),
				   CS40L26_EVENT_MAP_GPI_DISABLE);
		if (ret)
			return ret;
	}

	/* Output stays high impedance while the amplifier is off */
	ret = regmap_set_bits(regmap, CS40L26_TST_DAC_MSM_CONFIG,
			      CS40L26_SPK_DEFAULT_HIZ);
	if (ret)
		return ret;

	ret = cs40l26_mbox_write(cs40l26, CS40L26_MBOX_PREVENT_HIBER);
	if (ret)
		return ret;

	ret = regmap_read(regmap, CS40L26_ROM_HALO_STATE, &val);
	if (ret)
		return ret;
	if (val != CS40L26_HALO_STATE_RUN) {
		dev_err(cs40l26->dev, "ROM firmware not running (%#x)\n", val);
		return -ENODEV;
	}

	/* Only kill the core once the ROM firmware is idle */
	ret = cs40l26_wait_dsp_state(cs40l26, CS40L26_ROM_PM_CUR_STATE,
				     CS40L26_DSP_STATE_STANDBY,
				     CS40L26_DSP_STATE_SHUTDOWN);
	if (ret)
		return ret;

	return regmap_write(regmap, CS40L26_CCM_CORE_CONTROL,
			    CS40L26_CCM_CORE_KILL);
}

/*
 * Boost-short test (revision A1 with the boost "explosion mode" disabled):
 * enable the amplifier at VBST = VP with the DSP off and check that the
 * boost converter didn't latch a short.
 */
static int cs40l26_lbst_short_test(struct cs40l26 *cs40l26)
{
	struct regmap *regmap = cs40l26->regmap;
	unsigned int vbst_ctl_1, vbst_ctl_2, err;
	int ret;

	ret = regmap_read(regmap, CS40L26_VBST_CTL_1, &vbst_ctl_1);
	if (ret)
		return ret;
	ret = regmap_read(regmap, CS40L26_VBST_CTL_2, &vbst_ctl_2);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, CS40L26_VBST_CTL_1, CS40L26_BST_CTL_MASK, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(regmap, CS40L26_VBST_CTL_2, CS40L26_BST_CTL_SEL_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_set_bits(regmap, CS40L26_GLOBAL_ENABLES, CS40L26_GLOBAL_EN);
	if (ret)
		return ret;

	usleep_range(CS40L26_BST_SETTLE_US, CS40L26_BST_SETTLE_US + 100);

	ret = regmap_read(regmap, CS40L26_ERROR_RELEASE, &err);
	if (ret)
		return ret;
	if (err & CS40L26_BST_SHORT_ERR) {
		regmap_clear_bits(regmap, CS40L26_GLOBAL_ENABLES, CS40L26_GLOBAL_EN);
		dev_crit(cs40l26->dev, "Boost converter shorted at startup\n");
		return -ENOTRECOVERABLE;
	}

	ret = regmap_clear_bits(regmap, CS40L26_GLOBAL_ENABLES, CS40L26_GLOBAL_EN);
	if (ret)
		return ret;
	ret = regmap_write(regmap, CS40L26_VBST_CTL_1, vbst_ctl_1);
	if (ret)
		return ret;

	return regmap_write(regmap, CS40L26_VBST_CTL_2, vbst_ctl_2);
}

/* Write a register now and keep it in the power-on sequence */
static int cs40l26_write_and_seq(struct cs40l26 *cs40l26, u32 reg, u32 val, u8 op)
{
	int ret;

	ret = regmap_write(cs40l26->regmap, reg, val);
	if (ret)
		return ret;

	return cs_dsp_wseq_write(&cs40l26->dsp, &cs40l26->wseqs[CS40L26_PSEQ],
				 reg, val, op, true);
}

static int cs40l26_boost_config(struct cs40l26 *cs40l26)
{
	u32 ipk, ctl, ctl2;
	int ret;

	ipk = clamp(cs40l26->bst_ipk_ua, CS40L26_BST_IPK_UA_MIN, CS40L26_BST_IPK_UA_MAX);
	ipk = ipk / CS40L26_BST_IPK_UA_STEP - 16;
	ret = cs40l26_write_and_seq(cs40l26, CS40L26_BST_IPK_CTL, ipk, CS_DSP_WSEQ_L16);
	if (ret)
		return ret;

	ctl = clamp(cs40l26->bst_uv, CS40L26_BST_UV_MIN, CS40L26_BST_UV_MAX);
	ctl = (ctl - CS40L26_BST_UV_MIN) / CS40L26_BST_UV_STEP;
	ret = cs40l26_write_and_seq(cs40l26, CS40L26_VBST_CTL_1, ctl, CS_DSP_WSEQ_L16);
	if (ret)
		return ret;

	ret = regmap_read(cs40l26->regmap, CS40L26_VBST_CTL_2, &ctl2);
	if (ret)
		return ret;

	return cs40l26_write_and_seq(cs40l26, CS40L26_VBST_CTL_2,
				     ctl2 | CS40L26_BST_CTL_LIM_EN, CS_DSP_WSEQ_FULL);
}

/* Interrupt notifications remain masked: attenuation is hardware-controlled. */
static int cs40l26_vpbr_config(struct cs40l26 *cs40l26)
{
	struct regmap *regmap = cs40l26->regmap;
	u32 config, enables, value;
	int ret;

	if (!cs40l26->vpbr_uv)
		return 0;

	ret = regmap_read(regmap, CS40L26_VPBR_CONFIG, &value);
	if (ret)
		return ret;
	config = (value & CS40L26_VPBR_DEFAULT_MASK) | CS40L26_VPBR_POLICY |
		 (cs40l26->vpbr_uv / CS40L26_VPBR_THRESHOLD_STEP_UV -
		  CS40L26_VPBR_THRESHOLD_OFFSET);
	ret = cs40l26_write_and_seq(cs40l26, CS40L26_VPBR_CONFIG, config,
				    CS_DSP_WSEQ_FULL);
	if (ret)
		return ret;

	ret = regmap_read(regmap, CS40L26_BLOCK_ENABLES2, &enables);
	if (ret)
		return ret;
	enables |= CS40L26_VPBR_ENABLE;
	ret = cs40l26_write_and_seq(cs40l26, CS40L26_BLOCK_ENABLES2, enables,
				    CS_DSP_WSEQ_FULL);
	if (ret)
		return ret;

	ret = regmap_read(regmap, CS40L26_VPBR_CONFIG, &value);
	if (ret)
		return ret;
	if (value != config)
		return -EIO;
	ret = regmap_read(regmap, CS40L26_BLOCK_ENABLES2, &value);
	if (ret)
		return ret;
	return value == enables ? 0 : -EIO;
}

/* Runs under dsp.pwr_lock once cs_dsp has loaded the RAM firmware */
static int cs40l26_dsp_post_run(struct cs_dsp *dsp)
{
	struct cs40l26 *cs40l26 = container_of(dsp, struct cs40l26, dsp);
	struct regmap *regmap = cs40l26->regmap;
	u32 reg, val;
	int i, ret;

	ret = regmap_set_bits(regmap, CS40L26_PWRMGT_CTL, CS40L26_MEM_RDY);
	if (ret)
		return ret;

	ret = cs40l26_ctl_write(cs40l26, "CALL_RAM_INIT", dsp->fw_id, 1);
	if (ret)
		return ret;

	cs40l26->wseqs[CS40L26_PSEQ].ctl = cs40l26_find_ctl(cs40l26, "POWER_ON_SEQUENCE",
							    CS40L26_PM_ALGO);
	if (!cs40l26->wseqs[CS40L26_PSEQ].ctl) {
		dev_err(cs40l26->dev, "No power-on sequence in the firmware\n");
		return -ENOENT;
	}

	ret = cs_dsp_wseq_init(dsp, cs40l26->wseqs, ARRAY_SIZE(cs40l26->wseqs));
	if (ret)
		return ret;

	ret = cs_dsp_wseq_write(dsp, &cs40l26->wseqs[CS40L26_PSEQ],
				CS40L26_TST_DAC_MSM_CONFIG,
				CS40L26_SPK_DEFAULT_HIZ_H16, CS_DSP_WSEQ_H16, true);
	if (ret)
		return ret;

	ret = cs40l26_lbst_short_test(cs40l26);
	if (ret)
		return ret;

	ret = cs_dsp_wseq_multi_write(dsp, &cs40l26->wseqs[CS40L26_PSEQ],
				      cs40l26_a1_errata,
				      ARRAY_SIZE(cs40l26_a1_errata),
				      CS_DSP_WSEQ_FULL, false);
	if (ret)
		return ret;

	/* Start the RAM firmware */
	ret = regmap_write(regmap, CS40L26_CCM_CORE_CONTROL, CS40L26_CCM_CORE_RESET);
	if (ret)
		return ret;

	ret = cs40l26_ctl_reg(cs40l26, "PM_CUR_STATE", CS40L26_PM_ALGO, &reg);
	if (ret)
		return ret;

	ret = cs40l26_wait_dsp_state(cs40l26, reg, CS40L26_DSP_STATE_ACTIVE,
				     CS40L26_DSP_STATE_STANDBY);
	if (ret)
		return ret;

	ret = cs40l26_mbox_write(cs40l26, CS40L26_MBOX_PREVENT_HIBER);
	if (ret)
		return ret;

	ret = cs40l26_ctl_read(cs40l26, "HALO_STATE", dsp->fw_id, &val);
	if (ret)
		return ret;
	if (val != CS40L26_HALO_STATE_RUN) {
		dev_err(cs40l26->dev, "RAM firmware not running (%#x)\n", val);
		return -EIO;
	}

	ret = cs40l26_vpbr_config(cs40l26);
	if (ret)
		return ret;

	ret = cs40l26_boost_config(cs40l26);
	if (ret)
		return ret;

	/*
	 * The actuator only moves near its resonance, so the buzz has a fixed
	 * frequency. Its level is fixed too: the firmware reads it only at the
	 * start, while SOURCE_ATTENUATION works at any time and for waveforms.
	 */
	val = clamp(cs40l26->f0_hz ?: 145, CS40L26_BUZZ_FREQ_MIN, CS40L26_BUZZ_FREQ_MAX);
	ret = cs40l26_ctl_write(cs40l26, "BUZZ_EFFECTS2_BUZZ_FREQ", CS40L26_BUZZGEN_ALGO, val);
	if (ret)
		return ret;
	ret = cs40l26_ctl_write(cs40l26, "BUZZ_EFFECTS2_BUZZ_LEVEL", CS40L26_BUZZGEN_ALGO,
				CS40L26_BUZZ_LEVEL_MAX);
	if (ret)
		return ret;

	for (i = 0; i < CS40L26_NUM_PLAY_CTLS; i++) {
		ret = cs40l26_ctl_reg(cs40l26, cs40l26_play_ctls[i].name,
				      cs40l26_play_ctls[i].alg, &cs40l26->ctls[i].reg);
		if (ret)
			return ret;
		cs40l26->ctls[i].val = CS40L26_CTL_UNKNOWN;
	}

	/* The board's LRA: resonance (Q10.14 Hz) and DC resistance (Q?.15 ohm) */
	if (cs40l26->f0_hz) {
		ret = cs40l26_ctl_write(cs40l26, "F0_OTP_STORED", CS40L26_VIBEGEN_ALGO,
					cs40l26->f0_hz << 14);
		if (ret)
			return ret;
	}

	if (cs40l26->redc_uohm) {
		ret = cs40l26_ctl_write(cs40l26, "REDC_OTP_STORED", CS40L26_VIBEGEN_ALGO,
					div_u64((u64)cs40l26->redc_uohm << 15, 1000000));
		if (ret)
			return ret;
	}

	return cs40l26_ctl_read(cs40l26, "NUM_OF_WAVES", CS40L26_VIBEGEN_ALGO,
				&cs40l26->num_waves);
}

static const struct cs_dsp_client_ops cs40l26_client_ops = {
	.post_run = cs40l26_dsp_post_run,
};

static int cs40l26_dsp_load(struct cs40l26 *cs40l26)
{
	struct cs_dsp_coeff_desc coeffs[ARRAY_SIZE(cs40l26_coeff_names)] = {};
	struct cs_dsp *dsp = &cs40l26->dsp;
	const struct firmware *wmfw;
	int i, ret;

	ret = request_firmware(&wmfw, CS40L26_FW_NAME, cs40l26->dev);
	if (ret)
		return dev_err_probe(cs40l26->dev, ret, "No %s\n", CS40L26_FW_NAME);

	for (i = 0; i < ARRAY_SIZE(coeffs); i++) {
		coeffs[i].coeff_filename = cs40l26_coeff_names[i];
		/* cs_dsp skips an entry without a file */
		if (firmware_request_nowarn(&coeffs[i].coeff_firmware,
					    coeffs[i].coeff_filename, cs40l26->dev))
			dev_info(cs40l26->dev, "No %s, continuing without it\n",
				 coeffs[i].coeff_filename);
	}

	ret = cs40l26_rom_prepare(cs40l26);
	if (ret)
		goto out;

	ret = cs_dsp_power_up_multiple(dsp, wmfw, CS40L26_FW_NAME, coeffs, ARRAY_SIZE(coeffs),
				       "cs40l26");
	if (ret) {
		dev_err(cs40l26->dev, "Failed to load firmware: %d\n", ret);
		goto out;
	}

	ret = cs_dsp_run(dsp);
	if (ret) {
		dev_err(cs40l26->dev, "Failed to start firmware: %d\n", ret);
		cs_dsp_power_down(dsp);
		goto out;
	}

	dev_info(cs40l26->dev, "Firmware %#x rev %u.%u.%u running, %u waveforms\n", dsp->fw_id,
		 (dsp->fw_id_version >> 16) & 0xff, (dsp->fw_id_version >> 8) & 0xff,
		 dsp->fw_id_version & 0xff, cs40l26->num_waves);
out:
	for (i = 0; i < ARRAY_SIZE(coeffs); i++)
		release_firmware(coeffs[i].coeff_firmware);
	release_firmware(wmfw);

	return ret;
}

/* Write a control unless the firmware already has the value */
static int cs40l26_play_ctl_write(struct cs40l26 *cs40l26, enum cs40l26_play_ctl id, u32 val)
{
	struct cs40l26_ctl *ctl = &cs40l26->ctls[id];
	int ret;

	if (ctl->val == val)
		return 0;

	ret = regmap_write(cs40l26->regmap, ctl->reg, val);
	ctl->val = ret ? CS40L26_CTL_UNKNOWN : val;

	return ret;
}

/* How long one round of the effect lasts, in ms */
static unsigned int cs40l26_play_length(const struct cs40l26_effect *effect)
{
	unsigned int max_ms = max(READ_ONCE(max_buzz_ms), 1U);

	return effect->length ? min(effect->length, max_ms) : max_ms;
}

/* Everything is below 1 << 16, so the sum fits */
static u32 cs40l26_ramp(u32 from, u32 to, u32 pos, u32 len)
{
	return (from * (len - pos) + to * pos) / len;
}

/* Envelope levels go up to 0x7fff */
static u32 cs40l26_envelope(const struct cs40l26_effect *effect, unsigned int elapsed,
			    unsigned int left)
{
	const struct ff_envelope *env = &effect->envelope;

	if (elapsed < env->attack_length)
		return cs40l26_ramp(min(env->attack_level, 0x7fff) * 2, effect->magnitude,
				    elapsed, env->attack_length);
	if (left < env->fade_length)
		return cs40l26_ramp(min(env->fade_level, 0x7fff) * 2, effect->magnitude,
				    left, env->fade_length);

	return effect->magnitude;
}

static int cs40l26_stop_locked(struct cs40l26 *cs40l26)
{
	int ret;

	if (!cs40l26->stop_needed)
		return 0;

	if (ktime_before(ktime_get(), cs40l26->busy_until)) {
		ret = cs40l26_mbox_write(cs40l26, CS40L26_MBOX_STOP_PLAYBACK);
		if (ret)
			return ret;
	}
	cs40l26->stop_needed = false;

	return 0;
}

/* The level of the effect with the device's gain, as an attenuation */
static int cs40l26_set_level(struct cs40l26 *cs40l26, u32 magnitude)
{
	u32 level = magnitude * READ_ONCE(cs40l26->gain) / U16_MAX;
	u32 atten = CS40L26_ATTEN_MUTE;

	if (level)
		atten = ((u64)(intlog10(U16_MAX) - intlog10(level)) *
			 CS40L26_ATTEN_PER_DECADE) >> 24;

	return cs40l26_play_ctl_write(cs40l26, CS40L26_CTL_ATTENUATION, atten);
}

static int cs40l26_start(struct cs40l26 *cs40l26, const struct cs40l26_effect *effect,
			 unsigned int length)
{
	bool buzz = effect->trigger == CS40L26_BUZZGEN_INDEX;
	u32 magnitude = cs40l26_envelope(effect, 0, length);
	int ret;

	/*
	 * The buzz generator starts over by itself. Everything else would be
	 * mixed, or go on after the new effect.
	 */
	if (!buzz || cs40l26->playing != CS40L26_BUZZGEN_INDEX) {
		ret = cs40l26_stop_locked(cs40l26);
		if (ret)
			return ret;
	}

	ret = cs40l26_set_level(cs40l26, magnitude);
	if (!ret && buzz)
		ret = cs40l26_play_ctl_write(cs40l26, CS40L26_CTL_BUZZ_DURATION,
					     DIV_ROUND_UP(length, CS40L26_BUZZ_DURATION_UNIT_MS));
	/* The limit for every source: a waveform can be endless */
	if (!ret)
		ret = cs40l26_play_ctl_write(cs40l26, CS40L26_CTL_TIMEOUT, length);
	if (ret)
		return ret;

	/* A timeout can mean that playback started but its ACK was lost. */
	cs40l26->stop_needed = true;
	cs40l26->playing = effect->trigger;
	cs40l26->busy_until = ktime_add_ms(ktime_get(), length + CS40L26_PLAY_MARGIN_MS);

	return cs40l26_mbox_write(cs40l26, effect->trigger);
}

/* Time until the envelope changes the level again in ms, 0 if it does not */
static unsigned int cs40l26_next_step(const struct cs40l26_effect *effect, unsigned int elapsed,
				      unsigned int left)
{
	const struct ff_envelope *env = &effect->envelope;

	if (elapsed < env->attack_length || left <= env->fade_length)
		return CS40L26_ENVELOPE_STEP_MS;

	return env->fade_length ? left - env->fade_length : 0;
}

static void cs40l26_play_work(struct work_struct *work)
{
	struct cs40l26 *cs40l26 = container_of(to_delayed_work(work), struct cs40l26, play_work);
	unsigned int count, elapsed, length, next;
	struct cs40l26_effect *effect;
	bool start;
	int id, ret;

	guard(mutex)(&cs40l26->lock);

	spin_lock_irq(&cs40l26->play_lock);
	id = cs40l26->play_id;
	count = cs40l26->play_count;
	start = cs40l26->play_start;
	cs40l26->play_start = false;
	spin_unlock_irq(&cs40l26->play_lock);

	if (id < 0) {
		if (cs40l26_stop_locked(cs40l26))
			dev_warn_ratelimited(cs40l26->dev, "failed to stop playback\n");
		return;
	}

	effect = &cs40l26->effects[id];
	if (!effect->trigger)
		return;

	if (start)
		cs40l26->started = ktime_get();
	elapsed = start ? 0 : ktime_ms_delta(ktime_get(), cs40l26->started);
	length = cs40l26_play_length(effect);

	if (elapsed >= length) {
		if (count < 2)
			return;

		spin_lock_irq(&cs40l26->play_lock);
		if (cs40l26->play_id == id && !cs40l26->play_start) {
			cs40l26->play_count--;
			cs40l26->play_start = true;
		}
		spin_unlock_irq(&cs40l26->play_lock);
		next = effect->delay;
	} else {
		if (start)
			ret = cs40l26_start(cs40l26, effect, length);
		else
			ret = cs40l26_set_level(cs40l26, cs40l26_envelope(effect, elapsed,
									  length - elapsed));
		if (ret) {
			dev_warn_ratelimited(cs40l26->dev, "failed to play an effect\n");
			return;
		}

		next = cs40l26_next_step(effect, elapsed, length - elapsed);
		if (!next && count < 2)
			return;
		if (!next || next > length - elapsed)
			next = length - elapsed;
	}

	/* Does nothing if a new request has queued the work in the meantime */
	queue_delayed_work(system_highpri_wq, &cs40l26->play_work, msecs_to_jiffies(next));
}

/* Atomic context, under the input device's event_lock */
static int cs40l26_playback(struct input_dev *input, int id, int count)
{
	struct cs40l26 *cs40l26 = input_get_drvdata(input);
	unsigned int delay = 0;

	guard(spinlock_irqsave)(&cs40l26->play_lock);

	if (cs40l26->dead)
		return -ENODEV;
	if (cs40l26->suspended)
		return -EBUSY;

	if (count > 0) {
		cs40l26->play_id = id;
		cs40l26->play_count = count;
		cs40l26->play_start = true;
		delay = input->ff->effects[id].replay.delay;
	} else if (cs40l26->play_id == id) {
		cs40l26->play_id = -1;
	} else {
		/* Another effect has taken its place */
		return 0;
	}
	mod_delayed_work(system_highpri_wq, &cs40l26->play_work, msecs_to_jiffies(delay));

	return 0;
}

static int cs40l26_upload_custom(struct cs40l26 *cs40l26, const struct ff_periodic_effect *wave,
				 struct cs40l26_effect *new)
{
	u32 num, index;
	s16 data[2];

	if (wave->custom_len != ARRAY_SIZE(data))
		return -EINVAL;
	if (copy_from_user(data, wave->custom_data, sizeof(data)))
		return -EFAULT;

	index = (u16)data[1];
	switch (data[0]) {
	case CS40L26_BANK_RAM:
		num = cs40l26->num_waves;
		new->trigger = CS40L26_RAM_INDEX + index;
		break;
	case CS40L26_BANK_ROM:
		num = CS40L26_NUM_ROM_WAVES;
		new->trigger = CS40L26_ROM_INDEX + index;
		break;
	default:
		return -EINVAL;
	}
	if (index >= num)
		return -EINVAL;

	if (!new->magnitude)
		new->magnitude = U16_MAX;

	return 0;
}

static int cs40l26_upload(struct input_dev *input, struct ff_effect *effect,
			  struct ff_effect *old)
{
	struct cs40l26 *cs40l26 = input_get_drvdata(input);
	struct cs40l26_effect new = {
		.trigger = CS40L26_BUZZGEN_INDEX,
		.length = effect->replay.length,
		.delay = effect->replay.delay,
	};
	int ret;

	switch (effect->type) {
	case FF_RUMBLE:
		new.magnitude = max(effect->u.rumble.strong_magnitude,
				    effect->u.rumble.weak_magnitude);
		break;
	case FF_PERIODIC:
		new.magnitude = min(abs(effect->u.periodic.magnitude), 0x7fff) * 2;
		new.envelope = effect->u.periodic.envelope;
		if (effect->u.periodic.waveform == FF_CUSTOM) {
			ret = cs40l26_upload_custom(cs40l26, &effect->u.periodic, &new);
			if (ret)
				return ret;
		} else if (effect->u.periodic.waveform != FF_SINE) {
			return -EINVAL;
		}
		break;
	default:
		return -EINVAL;
	}

	guard(mutex)(&cs40l26->lock);
	cs40l26->effects[effect->id] = new;

	return 0;
}

/* The core has stopped the effect */
static int cs40l26_erase(struct input_dev *input, int id)
{
	struct cs40l26 *cs40l26 = input_get_drvdata(input);

	guard(mutex)(&cs40l26->lock);
	cs40l26->effects[id].trigger = 0;

	return 0;
}

static void cs40l26_set_gain(struct input_dev *input, u16 gain)
{
	struct cs40l26 *cs40l26 = input_get_drvdata(input);

	WRITE_ONCE(cs40l26->gain, gain);
}

static int cs40l26_quiesce(struct cs40l26 *cs40l26)
{
	int ret;

	cancel_delayed_work_sync(&cs40l26->play_work);
	mutex_lock(&cs40l26->lock);
	ret = cs40l26_stop_locked(cs40l26);
	mutex_unlock(&cs40l26->lock);

	return ret;
}

static void cs40l26_close(struct input_dev *input)
{
	struct cs40l26 *cs40l26 = input_get_drvdata(input);

	if (cs40l26_quiesce(cs40l26))
		dev_warn_ratelimited(cs40l26->dev, "failed to stop on close\n");
}

static int cs40l26_resume(struct device *dev)
{
	struct cs40l26 *cs40l26 = dev_get_drvdata(dev);

	spin_lock_irq(&cs40l26->play_lock);
	cs40l26->suspended = false;
	spin_unlock_irq(&cs40l26->play_lock);

	return 0;
}

static int cs40l26_suspend(struct device *dev)
{
	struct cs40l26 *cs40l26 = dev_get_drvdata(dev);
	int ret;

	/* Close the submission window before draining work on the I2C bus. */
	spin_lock_irq(&cs40l26->play_lock);
	cs40l26->suspended = true;
	cs40l26->play_id = -1;
	spin_unlock_irq(&cs40l26->play_lock);

	ret = cs40l26_quiesce(cs40l26);
	if (ret) {
		/*
		 * The DSP did not take STOP, so it may still be driving the
		 * motor. Refusing suspend would leave it buzzing and fail every
		 * later suspend after a full mailbox poll. Hold the part in
		 * reset instead, which turns the amplifier off, and stop taking
		 * requests until the driver is bound again.
		 */
		mutex_lock(&cs40l26->lock);
		gpiod_set_value_cansleep(cs40l26->reset_gpio, 1);
		cs40l26->stop_needed = false;
		mutex_unlock(&cs40l26->lock);

		spin_lock_irq(&cs40l26->play_lock);
		cs40l26->dead = true;
		spin_unlock_irq(&cs40l26->play_lock);

		dev_err(cs40l26->dev,
			"playback could not be stopped (%d), holding the part in reset until rebind\n",
			ret);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cs40l26_pm_ops, cs40l26_suspend, cs40l26_resume);

static int cs40l26_input_init(struct cs40l26 *cs40l26)
{
	struct input_dev *input;
	int ret;

	input = devm_input_allocate_device(cs40l26->dev);
	if (!input)
		return -ENOMEM;

	input->name = "cs40l26_vibra";
	input->id.bustype = BUS_I2C;
	input->id.product = cs40l26->devid & 0xffff;
	input->id.version = cs40l26->revid;
	input->close = cs40l26_close;
	input_set_drvdata(input, cs40l26);
	input_set_capability(input, EV_FF, FF_RUMBLE);
	input_set_capability(input, EV_FF, FF_PERIODIC);
	input_set_capability(input, EV_FF, FF_SINE);
	input_set_capability(input, EV_FF, FF_CUSTOM);
	input_set_capability(input, EV_FF, FF_GAIN);

	ret = input_ff_create(input, CS40L26_MAX_EFFECTS);
	if (ret)
		return ret;

	input->ff->upload = cs40l26_upload;
	input->ff->erase = cs40l26_erase;
	input->ff->playback = cs40l26_playback;
	input->ff->set_gain = cs40l26_set_gain;

	cs40l26->input = input;

	return input_register_device(input);
}

static void cs40l26_teardown(void *data)
{
	struct cs40l26 *cs40l26 = data;

	cancel_delayed_work_sync(&cs40l26->play_work);
	/* A part held in reset after a failed STOP has no core to stop */
	if (cs40l26->dsp.running && !cs40l26->dead)
		cs_dsp_stop(&cs40l26->dsp);
	if (cs40l26->dsp.booted)
		cs_dsp_power_down(&cs40l26->dsp);
	cs_dsp_remove(&cs40l26->dsp);
	/* Back into reset: amplifier off, ROM firmware on the next probe */
	gpiod_set_value_cansleep(cs40l26->reset_gpio, 1);
}

static int cs40l26_get_model(struct cs40l26 *cs40l26)
{
	int ret;

	ret = regmap_read(cs40l26->regmap, CS40L26_DEVID, &cs40l26->devid);
	if (ret)
		return dev_err_probe(cs40l26->dev, ret, "No answer at %#x\n",
				     to_i2c_client(cs40l26->dev)->addr);
	ret = regmap_read(cs40l26->regmap, CS40L26_REVID, &cs40l26->revid);
	if (ret)
		return ret;

	cs40l26->devid &= CS40L26_DEVID_MASK;
	cs40l26->revid &= CS40L26_REVID_MASK;

	switch (cs40l26->devid) {
	case CS40L26_DEVID_A:
	case CS40L26_DEVID_L27_A:
		break;
	default:
		return dev_err_probe(cs40l26->dev, -ENODEV,
				     "Unsupported device %#x\n", cs40l26->devid);
	}

	/* The ROM addresses above are those of revisions A1, B0 and B1 */
	switch (cs40l26->revid) {
	case CS40L26_REVID_A1:
	case CS40L26_REVID_B0:
	case CS40L26_REVID_B1:
		break;
	default:
		return dev_err_probe(cs40l26->dev, -ENODEV,
				     "Unsupported revision %#x\n", cs40l26->revid);
	}

	dev_info(cs40l26->dev, "Cirrus Logic CS40L2%c ID %#x, revision %#x\n",
		 cs40l26->devid == CS40L26_DEVID_A ? '6' : '7',
		 cs40l26->devid, cs40l26->revid);

	return 0;
}

static int cs40l26_probe(struct i2c_client *client)
{
	static const char * const supplies[] = { "vdd-a", "vdd-p" };
	struct device *dev = &client->dev;
	struct cs40l26 *cs40l26;
	int ret;

	cs40l26 = devm_kzalloc(dev, sizeof(*cs40l26), GFP_KERNEL);
	if (!cs40l26)
		return -ENOMEM;

	cs40l26->dev = dev;
	mutex_init(&cs40l26->lock);
	spin_lock_init(&cs40l26->play_lock);
	INIT_DELAYED_WORK(&cs40l26->play_work, cs40l26_play_work);
	cs40l26->play_id = -1;
	cs40l26->gain = U16_MAX;
	i2c_set_clientdata(client, cs40l26);

	cs40l26->regmap = devm_regmap_init_i2c(client, &cs40l26_regmap);
	if (IS_ERR(cs40l26->regmap))
		return dev_err_probe(dev, PTR_ERR(cs40l26->regmap), "regmap\n");

	cs40l26->bst_ipk_ua = 4500000;
	cs40l26->bst_uv = CS40L26_BST_UV_MAX;
	device_property_read_u32(dev, "cirrus,boost-peak-microamp", &cs40l26->bst_ipk_ua);
	device_property_read_u32(dev, "cirrus,boost-ctl-microvolt", &cs40l26->bst_uv);
	device_property_read_u32(dev, "cirrus,lra-f0-hz", &cs40l26->f0_hz);
	device_property_read_u32(dev, "cirrus,lra-redc-micro-ohms", &cs40l26->redc_uohm);

	if (device_property_present(dev, "cirrus,vpbr-threshold-microvolt")) {
		ret = device_property_read_u32(dev, "cirrus,vpbr-threshold-microvolt",
					       &cs40l26->vpbr_uv);
		if (ret)
			return dev_err_probe(dev, ret, "Invalid VP brownout threshold\n");
		if (cs40l26->vpbr_uv < CS40L26_VPBR_THRESHOLD_MIN_UV ||
		    cs40l26->vpbr_uv > CS40L26_VPBR_THRESHOLD_MAX_UV ||
		    cs40l26->vpbr_uv % CS40L26_VPBR_THRESHOLD_STEP_UV)
			return dev_err_probe(dev, -EINVAL, "Invalid VP brownout threshold\n");
	}

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(supplies), supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable supplies\n");

	/* Hold the part in reset, then release it into its ROM firmware */
	cs40l26->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cs40l26->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(cs40l26->reset_gpio), "reset GPIO\n");

	usleep_range(CS40L26_RESET_PULSE_US, CS40L26_RESET_PULSE_US + 100);
	gpiod_set_value_cansleep(cs40l26->reset_gpio, 0);
	usleep_range(CS40L26_CP_READY_US, CS40L26_CP_READY_US + 100);

	cs40l26->dsp.num = 1;
	cs40l26->dsp.type = WMFW_HALO;
	cs40l26->dsp.dev = dev;
	cs40l26->dsp.regmap = cs40l26->regmap;
	cs40l26->dsp.base = CS40L26_CORE_BASE;
	cs40l26->dsp.base_sysinfo = CS40L26_SYS_INFO_ID;
	cs40l26->dsp.mem = cs40l26_dsp_regions;
	cs40l26->dsp.num_mems = ARRAY_SIZE(cs40l26_dsp_regions);
	cs40l26->dsp.no_core_startstop = true;
	cs40l26->dsp.client_ops = &cs40l26_client_ops;

	ret = cs_dsp_halo_init(&cs40l26->dsp);
	if (ret) {
		gpiod_set_value_cansleep(cs40l26->reset_gpio, 1);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, cs40l26_teardown, cs40l26);
	if (ret)
		return ret;

	ret = cs40l26_get_model(cs40l26);
	if (ret)
		return ret;

	ret = cs40l26_dsp_load(cs40l26);
	if (ret)
		return ret;

	return cs40l26_input_init(cs40l26);
}

static const struct of_device_id cs40l26_of_match[] = {
	{ .compatible = "cirrus,cs40l26a" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs40l26_of_match);

static const struct i2c_device_id cs40l26_id[] = {
	{ "cs40l26a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs40l26_id);

static struct i2c_driver cs40l26_driver = {
	.driver = {
		.name = "cs40l26-vibra",
		.of_match_table = cs40l26_of_match,
		.pm = pm_sleep_ptr(&cs40l26_pm_ops),
	},
	.probe = cs40l26_probe,
	.id_table = cs40l26_id,
};
module_i2c_driver(cs40l26_driver);

MODULE_DESCRIPTION("Cirrus Logic CS40L26 haptic driver (force feedback)");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("FW_CS_DSP");
MODULE_FIRMWARE(CS40L26_FW_NAME);
MODULE_FIRMWARE(CS40L26_WT_NAME);
MODULE_FIRMWARE(CS40L26_SVC_NAME);
MODULE_FIRMWARE(CS40L26_DVL_NAME);
