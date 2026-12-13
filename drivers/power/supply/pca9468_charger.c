// SPDX-License-Identifier: GPL-2.0
/*
 * NXP PCA9468 2:1 switched-capacitor direct charger, wired USB PD PPS only
 *
 * The PCA9468 halves the input voltage and doubles the current straight into
 * the battery. It does not regulate: the USB PD source does, as a programmable
 * supply (PPS) this driver steers in 20 mV and 50 mA steps so that the
 * converter's input current stays at half the battery's charge current. The
 * chip only limits (input current, float voltage) and protects.
 *
 * There is no public datasheet. The register map, the start-up sequence, the
 * step sizes and windows of the regulation below and the order of the
 * hand-over follow Google's driver for the Pixel 6 and 7 series
 * (pca9468_charger.c, pca9468_regs.h and google_cpm.c in
 * kernel/google-modules/bms), which is derived from NXP's. Left out: wireless
 * (4:1) input, Google's voting and statistics, and its constant-power
 * compensation (the TCPM picks the APDO).
 *
 * Three supplies are involved, found through device tree references:
 *  - the USB PD source (the TCPM's supply): ONLINE = 2 selects PPS, VOLTAGE_NOW
 *    and CURRENT_NOW send a request. A PPS contract lapses unless it is renewed
 *    within 10 s, so the last request is repeated when nothing else was sent.
 *  - the main charger (MAX77759): CONSTANT_CHARGE_CURRENT and _VOLTAGE are what
 *    the battery may take now (its temperature and voltage steps, and the
 *    skin temperature's limit for this converter), followed while charging;
 *    a CHARGE_CONTROL_LIMIT above 0 says the current is a thermal limit;
 *    CHARGE_BEHAVIOUR = force-discharge turns its buck off while this
 *    converter has the input.
 *  - this one, for status.
 *
 * Copyright 2018-2020 NXP
 * Copyright 2020-2022 Google LLC
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define PCA9468_REG_DEVICE_INFO		0x00
#define PCA9468_DEVICE_ID		0x18
#define PCA9468_REG_INT1		0x01
#define PCA9468_REG_INT1_MSK		0x02
#define PCA9468_REG_INT1_STS		0x03
#define   PCA9468_INT1_V_OK		BIT(7)
#define   PCA9468_INT1_NTC_TEMP		BIT(6)
#define   PCA9468_INT1_CTRL_LIMIT	BIT(3)
#define   PCA9468_INT1_TEMP_REG		BIT(2)
#define   PCA9468_INT1_TIMER		BIT(0)
#define PCA9468_REG_STS_A		0x04
#define   PCA9468_STS_A_IIN_LOOP	BIT(7)
#define   PCA9468_STS_A_VFLT_LOOP	BIT(5)
#define   PCA9468_STS_A_CFLY_SHORT	BIT(4)
#define   PCA9468_STS_A_VOUT_UV		BIT(3)
#define   PCA9468_STS_A_VBAT_OV		BIT(2)
#define   PCA9468_STS_A_VIN_OV		BIT(1)
#define   PCA9468_STS_A_VIN_UV		BIT(0)
#define PCA9468_REG_STS_B		0x05
#define   PCA9468_STS_B_OCP_FAST	BIT(6)
#define   PCA9468_STS_B_OCP_AVG		BIT(5)
#define   PCA9468_STS_B_ACTIVE		BIT(4)
#define   PCA9468_STS_B_SHUTDOWN	BIT(3)
#define   PCA9468_STS_B_STANDBY		BIT(2)
#define PCA9468_REG_STS_ADC_1		0x08	/* nine registers, 10-bit fields */
#define PCA9468_REG_IIN_CTRL		0x21
#define   PCA9468_IIN_CTRL_LIMIT_INC_EN	BIT(7)
#define   PCA9468_IIN_CTRL_IIN_CFG	GENMASK(5, 0)	/* 100 mA */
#define PCA9468_REG_START_CTRL		0x22
#define   PCA9468_START_CTRL_EN_CFG	BIT(6)
#define   PCA9468_START_CTRL_STANDBY_EN	BIT(5)
#define   PCA9468_START_CTRL_REV_IIN_DET BIT(4)
#define   PCA9468_START_CTRL_FSW_CFG	GENMASK(3, 0)
#define PCA9468_REG_ADC_CTRL		0x23
#define PCA9468_REG_ADC_CFG		0x24
#define   PCA9468_ADC_CFG_DEFAULT	0x6e	/* VOUT, VIN, VBAT, IIN, die */
#define PCA9468_REG_TEMP_CTRL		0x25
#define   PCA9468_TEMP_CTRL_NTC_PROT_EN	BIT(2)
#define PCA9468_REG_V_FLOAT		0x27	/* 3725 mV + 5 mV * code */
#define PCA9468_REG_SAFETY_CTRL		0x28
#define   PCA9468_SAFETY_CTRL_OV_DELTA	GENMASK(1, 0)
#define   PCA9468_OV_DELTA_40P		3
#define PCA9468_REG_NTC_TH_1		0x29
#define PCA9468_REG_NTC_TH_2		0x2a
#define PCA9468_REG_ADC_ACCESS		0x30
#define   PCA9468_ADC_ACCESS_KEY	0x5b
#define PCA9468_REG_ADC_ADJUST		0x31
#define PCA9468_REG_ADC_IMPROVE		0x3d
#define   PCA9468_ADC_IMPROVE_IIN	BIT(3)
#define PCA9468_REG_ADC_MODE		0x3f
#define   PCA9468_ADC_MODE_VALUE	0x10
#define PCA9468_REG_MAX			0x4f

#define PCA9468_FSW_980KHZ		3

/* ADC steps */
#define PCA9468_VOUT_STEP_UV		5000
#define PCA9468_VIN_STEP_UV		16000
#define PCA9468_VBAT_STEP_UV		5000
#define PCA9468_IIN_STEP_UA		4890
#define PCA9468_IIN_GAIN_OFFSET_UA	900000

/* The regulation, as Google's driver for a wired PPS source */
#define PCA9468_PPS_VOL_STEP_UV		20000
#define PCA9468_PPS_CUR_STEP_UA		50000
#define PCA9468_RAMP_VOL_STEP_UV	40000
#define PCA9468_TA_MIN_CUR_UA		1000000
#define PCA9468_TA_MIN_VOL_UV		8000000
#define PCA9468_TA_MAX_VOL_UV		9800000
#define PCA9468_TA_VOL_HEADROOM_UV	500000	/* over twice the battery */
#define PCA9468_IIN_RAMP_OFFSET_UA	20000
#define PCA9468_IIN_PPS_TOL_UA		100000
#define PCA9468_IIN_COMP_OFFSET_UA	25000
#define PCA9468_TA_CUR_OVER_IIN_UA	200000
#define PCA9468_IIN_CFG_MAX_UA		5000000
#define PCA9468_VBAT_MIN_UV		3400000	/* while running */
#define PCA9468_VBAT_START_MAX_UV	4250000
#define PCA9468_VFLOAT_MIN_UV		3725000
#define PCA9468_VFLOAT_MAX_UV		4450000
#define PCA9468_VFLOAT_EOC_OFFSET_UV	25000
#define PCA9468_ENABLE_RETRIES		3
#define PCA9468_START_TRIES		3
/*
 * A source that has just attached is still busy (cable discovery): a PPS
 * request then can go unanswered, which ends in a hard reset.
 */
#define PCA9468_SRC_SETTLE_MS		3000
/* Gone for longer than a hard reset takes (VBUS off ~1 s): unplugged */
#define PCA9468_SRC_GONE_MS		2500
#define PCA9468_VIN_UV_RETRIES		5

#define PCA9468_PDMSG_WAIT_MS		250
#define PCA9468_ENABLE_WAIT_MS		150
#define PCA9468_REVI_DET_WAIT_MS	200
#define PCA9468_VIN_UV_WAIT_MS		1000
#define PCA9468_IDLE_POLL_MS		5000
#define PCA9468_CC_POLL_MS		4000
#define PCA9468_CV_POLL_MS		4000
/* Renew the PPS contract when the last request is this old (limit: 10 s) */
#define PCA9468_PPS_KEEPALIVE_MS	6000

/* The TCPM's ONLINE values */
#define PCA9468_SRC_ONLINE_FIXED	1
#define PCA9468_SRC_ONLINE_PPS		2

static bool direct = true;
module_param(direct, bool, 0644);
MODULE_PARM_DESC(direct, "Charge directly when a PPS source and the battery allow it (default: Y)");

static unsigned int max_input_ua;
module_param(max_input_ua, uint, 0644);
MODULE_PARM_DESC(max_input_ua, "Lower the input current target to this (0: the device tree's limit)");

static bool trace;
module_param(trace, bool, 0644);
MODULE_PARM_DESC(trace, "Log every regulation step");

enum pca9468_state {
	PCA9468_IDLE,
	PCA9468_PRESET,		/* first request sent: configure and enable */
	PCA9468_CHECK_ACTIVE,
	PCA9468_RAMP,		/* raise the source until the input current is there */
	PCA9468_CC,
	PCA9468_PRE_CV,		/* float voltage reached: back off quickly */
	PCA9468_CV,
};

static const char * const pca9468_state_names[] = {
	"idle", "preset", "check-active", "ramp", "cc", "pre-cv", "cv",
};

enum pca9468_loop {
	PCA9468_LOOP_NONE,
	PCA9468_LOOP_VIN_UV,
	PCA9468_LOOP_IIN,
	PCA9468_LOOP_VFLT,
};

struct pca9468_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *src;	/* USB PD source (TCPM) */
	struct power_supply *main;	/* main charger */
	struct notifier_block nb;
	struct delayed_work work;
	struct work_struct src_work;	/* a running converter's source changed */
	struct mutex lock;		/* the state below */

	/* From the device tree */
	u32 iin_max_ua;
	u32 iin_topoff_ua;
	int adc_gain;			/* IIN ADC gain trim, percent */
	bool en_active_low;		/* the EN pin is held low */

	enum pca9468_state state;
	bool failed;			/* no retry until the source is replugged */
	bool finished;			/* charged as far as this goes */
	bool main_off;			/* the main charger is in force-discharge */

	u32 cc_ua;			/* battery charge current allowed */
	u32 fv_uv;			/* battery float voltage */
	u32 fv_final_uv;		/* the float at the end of the charge */
	u32 iin_cc_ua;			/* input current target */

	u32 ta_vol_uv, ta_cur_ua;	/* requested from the source */
	u32 ta_max_vol_uv, ta_max_cur_ua;
	unsigned long last_request;	/* jiffies */

	int prev_iin_ua;
	bool prev_inc_cur;		/* the last ramp step raised the current */
	bool cc_vol_tried;		/* cc: the last step raised the voltage */
	bool cc_at_limit;		/* cc: nothing left to raise */
	unsigned int retries;
	unsigned int vin_uv_count;
	unsigned int start_tries;	/* starts since the source came or cc was reached */
	unsigned long src_since;	/* jiffies when the source appeared, or 0 */
	unsigned long src_gone;		/* jiffies when it went away, or 0 */
};

static const struct regmap_range pca9468_readable_ranges[] = {
	regmap_reg_range(0x00, 0x10),
	regmap_reg_range(0x21, 0x2a),
	regmap_reg_range(0x30, 0x31),
	regmap_reg_range(0x3d, 0x3d),
	regmap_reg_range(0x3f, 0x4f),
};

static const struct regmap_access_table pca9468_readable_table = {
	.yes_ranges = pca9468_readable_ranges,
	.n_yes_ranges = ARRAY_SIZE(pca9468_readable_ranges),
};

static const struct regmap_config pca9468_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = PCA9468_REG_MAX,
	.rd_table = &pca9468_readable_table,
};

/* ADC: nine registers of packed 10-bit results, free running in standby too */

static int pca9468_read_adc(struct pca9468_charger *pca, u8 adc[9])
{
	return regmap_bulk_read(pca->regmap, PCA9468_REG_STS_ADC_1, adc, 9);
}

static int pca9468_adc_iin_ua(struct pca9468_charger *pca, const u8 *adc)
{
	int iin = (((adc[1] & 0x03) << 8) | adc[0]) * PCA9468_IIN_STEP_UA;

	iin += (iin - PCA9468_IIN_GAIN_OFFSET_UA) * pca->adc_gain / 100;

	return max(iin, 0);
}

static int pca9468_adc_vin_uv(const u8 *adc)
{
	return (((adc[3] & 0x3f) << 4) | (adc[2] >> 4)) * PCA9468_VIN_STEP_UV;
}

static int pca9468_adc_vout_uv(const u8 *adc)
{
	return ((adc[4] << 2) | (adc[3] >> 6)) * PCA9468_VOUT_STEP_UV;
}

static int pca9468_adc_vbat_uv(const u8 *adc)
{
	return (((adc[6] & 0x03) << 8) | adc[5]) * PCA9468_VBAT_STEP_UV;
}

/* 0.1 degrees C */
static int pca9468_adc_die_temp(const u8 *adc)
{
	int raw = ((adc[7] & 0x0f) << 6) | (adc[6] >> 2);

	return clamp((935 - raw) * 435 / 100, -250, 1600);
}

/* The other supplies */

static int pca9468_psy_get(struct power_supply *psy,
			   enum power_supply_property psp, int *val)
{
	union power_supply_propval pval;
	int ret;

	ret = power_supply_get_property(psy, psp, &pval);
	if (ret)
		return ret;
	*val = pval.intval;

	return 0;
}

static int pca9468_psy_set(struct power_supply *psy,
			   enum power_supply_property psp, int val)
{
	union power_supply_propval pval = { .intval = val };

	return power_supply_set_property(psy, psp, &pval);
}

/* Both are registered by other drivers: looked up when first needed */
static bool pca9468_get_supplies(struct pca9468_charger *pca)
{
	struct power_supply *psy;

	if (!pca->src) {
		psy = power_supply_get_by_reference(dev_fwnode(pca->dev),
						    "nxp,usb-pd-source");
		if (!IS_ERR_OR_NULL(psy))
			pca->src = psy;
	}
	if (!pca->main) {
		psy = power_supply_get_by_reference(dev_fwnode(pca->dev),
						    "nxp,main-charger");
		if (!IS_ERR_OR_NULL(psy))
			pca->main = psy;
	}

	return pca->src && pca->main;
}

static int pca9468_src_online(struct pca9468_charger *pca)
{
	int online, ret;

	ret = pca9468_psy_get(pca->src, POWER_SUPPLY_PROP_ONLINE, &online);

	return ret ? ret : online;
}

/*
 * Send the request to the source: current, then voltage. Each is one
 * negotiation that ends with the source ready (or an error).
 */
static int pca9468_send_request(struct pca9468_charger *pca)
{
	int ret;

	ret = pca9468_psy_set(pca->src, POWER_SUPPLY_PROP_CURRENT_NOW,
			      pca->ta_cur_ua);
	if (!ret)
		ret = pca9468_psy_set(pca->src, POWER_SUPPLY_PROP_VOLTAGE_NOW,
				      pca->ta_vol_uv);
	if (ret)
		dev_err(pca->dev, "PPS request %u mV %u mA failed: %d\n",
			pca->ta_vol_uv / 1000, pca->ta_cur_ua / 1000, ret);
	else if (trace)
		dev_info(pca->dev, "PPS request %u mV %u mA\n",
			 pca->ta_vol_uv / 1000, pca->ta_cur_ua / 1000);
	pca->last_request = jiffies;

	return ret;
}

static int pca9468_keepalive(struct pca9468_charger *pca)
{
	if (time_before(jiffies, pca->last_request +
			msecs_to_jiffies(PCA9468_PPS_KEEPALIVE_MS)))
		return 0;

	return pca9468_send_request(pca);
}

/* What the battery may take now, from the main charger's guard */
static int pca9468_read_limits(struct pca9468_charger *pca)
{
	int cc, fv, ret;

	ret = pca9468_psy_get(pca->main,
			      POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, &cc);
	if (!ret)
		ret = pca9468_psy_get(pca->main,
				      POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
				      &fv);
	if (ret)
		return ret;

	pca->cc_ua = max(cc, 0);
	pca->fv_uv = clamp(fv, PCA9468_VFLOAT_MIN_UV, PCA9468_VFLOAT_MAX_UV);
	/* A step-charging tier below the last ends in a higher float, not here */
	if (pca9468_psy_get(pca->main, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
			    &fv) || fv < (int)pca->fv_uv)
		fv = pca->fv_uv;
	pca->fv_final_uv = fv;

	return 0;
}

/*
 * The main charger holds the current back for now, not for the rest of the
 * charge: its thermal limit is on (any level), or it holds charging
 * (inhibit-charge: a charge limit or userspace). Either lifts again.
 */
static bool pca9468_throttled(struct pca9468_charger *pca)
{
	int level, behaviour;

	if (!pca9468_psy_get(pca->main, POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
			     &level) && level > 0)
		return true;

	return !pca9468_psy_get(pca->main, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
				&behaviour) &&
	       behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
}

/* Half the battery current, within the board's and the source's limits */
static u32 pca9468_iin_target(struct pca9468_charger *pca)
{
	u32 iin = min3(pca->iin_max_ua, pca->cc_ua / 2, pca->ta_max_cur_ua);

	if (max_input_ua)
		iin = clamp(max_input_ua, PCA9468_TA_MIN_CUR_UA, iin);

	return iin;
}

static int pca9468_main_bypass(struct pca9468_charger *pca, bool off)
{
	int ret;

	if (pca->main_off == off)
		return 0;

	ret = pca9468_psy_set(pca->main, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
			      off ? POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE :
				    POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);
	if (ret)
		dev_err(pca->dev, "main charger %s failed: %d\n",
			off ? "off" : "on", ret);
	else
		pca->main_off = off;

	return ret;
}

/* The chip */

/* The limit sits one step above the target, so that the source regulates */
static int pca9468_set_iin_cfg(struct pca9468_charger *pca, u32 iin_ua)
{
	u32 code = (min(iin_ua, PCA9468_IIN_CFG_MAX_UA) + 50000) / 100000 + 1;

	return regmap_update_bits(pca->regmap, PCA9468_REG_IIN_CTRL,
				  PCA9468_IIN_CTRL_IIN_CFG,
				  min(code, PCA9468_IIN_CFG_MAX_UA / 100000));
}

static int pca9468_set_vfloat(struct pca9468_charger *pca, u32 fv_uv)
{
	fv_uv = clamp(fv_uv, PCA9468_VFLOAT_MIN_UV, PCA9468_VFLOAT_MAX_UV);

	return regmap_write(pca->regmap, PCA9468_REG_V_FLOAT,
			    (fv_uv - PCA9468_VFLOAT_MIN_UV) / 5000);
}

/*
 * Start or stop switching. The sequences, the writes to undocumented
 * registers ("for fixing input current error") and the waits included, are
 * Google's pca9468_set_charging().
 */
static int pca9468_set_switching(struct pca9468_charger *pca, bool on)
{
	struct regmap *map = pca->regmap;
	int ret;

	if (!on) {
		ret = regmap_update_bits(map, PCA9468_REG_TEMP_CTRL,
					 PCA9468_TEMP_CTRL_NTC_PROT_EN, 0);
		if (!ret)
			ret = regmap_set_bits(map, PCA9468_REG_START_CTRL,
					      PCA9468_START_CTRL_STANDBY_EN);
		usleep_range(5000, 6000);
		return ret;
	}

	ret = regmap_write(map, PCA9468_REG_ADC_ACCESS, PCA9468_ADC_ACCESS_KEY);
	if (ret)
		return ret;
	ret = regmap_clear_bits(map, PCA9468_REG_ADC_IMPROVE,
				PCA9468_ADC_IMPROVE_IIN);
	if (!ret)
		ret = regmap_write(map, 0x41, 0x00);
	if (!ret)
		ret = regmap_write(map, 0x43, 0x01);
	if (!ret)
		ret = regmap_write(map, 0x4b, 0x00);
	if (!ret)
		ret = regmap_clear_bits(map, PCA9468_REG_START_CTRL,
					PCA9468_START_CTRL_STANDBY_EN);
	if (ret)
		goto lock;

	msleep(200);

	ret = regmap_set_bits(map, PCA9468_REG_ADC_IMPROVE,
			      PCA9468_ADC_IMPROVE_IIN);
lock:
	regmap_write(map, PCA9468_REG_ADC_ACCESS, 0);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_TEMP_CTRL,
					 PCA9468_TEMP_CTRL_NTC_PROT_EN, 0);

	return ret;
}

/* Google's hw_init, with the values of the Pixel 7 Pro */
static int pca9468_hw_init(struct pca9468_charger *pca)
{
	struct regmap *map = pca->regmap;
	unsigned int val;
	int ret;

	ret = regmap_read(map, PCA9468_REG_DEVICE_INFO, &val);
	if (ret)
		return ret;
	if (val != PCA9468_DEVICE_ID)
		return dev_err_probe(pca->dev, -ENODEV,
				     "unknown device info %#x\n", val);

	/* Whatever ran before: no switching until this driver starts it */
	ret = regmap_set_bits(map, PCA9468_REG_START_CTRL,
			      PCA9468_START_CTRL_STANDBY_EN);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, PCA9468_REG_SAFETY_CTRL,
				 PCA9468_SAFETY_CTRL_OV_DELTA,
				 PCA9468_OV_DELTA_40P);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_START_CTRL,
					 PCA9468_START_CTRL_FSW_CFG |
					 PCA9468_START_CTRL_EN_CFG |
					 PCA9468_START_CTRL_REV_IIN_DET,
					 PCA9468_FSW_980KHZ |
					 (pca->en_active_low ?
					  PCA9468_START_CTRL_EN_CFG : 0) |
					 PCA9468_START_CTRL_REV_IIN_DET);
	if (!ret)
		ret = regmap_clear_bits(map, PCA9468_REG_IIN_CTRL,
					PCA9468_IIN_CTRL_LIMIT_INC_EN);
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_ADC_CFG,
				   PCA9468_ADC_CFG_DEFAULT);
	if (ret)
		return ret;

	/* "ADC mode change" */
	ret = regmap_write(map, PCA9468_REG_ADC_ACCESS, PCA9468_ADC_ACCESS_KEY);
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_ADC_MODE,
				   PCA9468_ADC_MODE_VALUE);
	regmap_write(map, PCA9468_REG_ADC_ACCESS, 0);
	if (ret)
		return ret;

	/* Gain trim of the input current ADC: -8..7 percent in the top nibble */
	ret = regmap_read(map, PCA9468_REG_ADC_ADJUST, &val);
	if (ret)
		return ret;
	pca->adc_gain = sign_extend32(val >> 4, 3);

	ret = pca9468_set_iin_cfg(pca, pca->iin_max_ua);
	if (!ret)
		ret = pca9468_set_vfloat(pca, PCA9468_VFLOAT_MAX_UV);
	/* All interrupts masked: everything is polled, as in Google's driver */
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_INT1_MSK, 0xff);

	return ret;
}

static void pca9468_log_fault(struct pca9468_charger *pca, const char *what)
{
	u8 r[7] = {};

	regmap_bulk_read(pca->regmap, PCA9468_REG_INT1, r, sizeof(r));
	dev_err(pca->dev,
		"%s: INT1 %#x MSK %#x STS %#x STS_A %#x STS_B %#x STS_C %#x STS_D %#x%s%s%s%s%s%s%s%s%s\n",
		what, r[0], r[1], r[2], r[3], r[4], r[5], r[6],
		r[2] & PCA9468_INT1_V_OK ? "" : ", input not valid",
		r[3] & PCA9468_STS_A_CFLY_SHORT ? ", flying capacitor short" : "",
		r[3] & PCA9468_STS_A_VOUT_UV ? ", output undervoltage" : "",
		r[3] & PCA9468_STS_A_VBAT_OV ? ", battery overvoltage" : "",
		r[3] & PCA9468_STS_A_VIN_OV ? ", input overvoltage" : "",
		r[3] & PCA9468_STS_A_VIN_UV ? ", input undervoltage" : "",
		r[4] & (PCA9468_STS_B_OCP_FAST | PCA9468_STS_B_OCP_AVG) ?
			", input overcurrent" : "",
		r[2] & PCA9468_INT1_TEMP_REG ? ", die temperature" : "",
		r[2] & PCA9468_INT1_TIMER ? ", timer" : "");
}

/* The state machine */

static void pca9468_set_state(struct pca9468_charger *pca,
			      enum pca9468_state state)
{
	if (pca->state == state)
		return;

	dev_info(pca->dev, "%s -> %s (source %u mV %u mA, input target %u mA)\n",
		 pca9468_state_names[pca->state], pca9468_state_names[state],
		 pca->ta_vol_uv / 1000, pca->ta_cur_ua / 1000,
		 pca->iin_cc_ua / 1000);
	pca->state = state;
	if (state == PCA9468_CC)
		pca->start_tries = 0;	/* a start that worked */
	power_supply_changed(pca->psy);
}

/* Back to the main charger. Safe to call in any state. */
static void pca9468_stop(struct pca9468_charger *pca, const char *why)
{
	bool was_running = pca->state != PCA9468_IDLE;

	pca9468_set_switching(pca, false);
	if (was_running || pca->main_off) {
		/* The fixed contract again, if the source is still there */
		if (pca->src &&
		    pca9468_src_online(pca) == PCA9468_SRC_ONLINE_PPS)
			pca9468_psy_set(pca->src, POWER_SUPPLY_PROP_ONLINE,
					PCA9468_SRC_ONLINE_FIXED);
		if (pca->main)
			pca9468_main_bypass(pca, false);
		dev_info(pca->dev, "direct charging stopped: %s\n", why);
	}
	pca9468_set_state(pca, PCA9468_IDLE);
}

static int pca9468_fail(struct pca9468_charger *pca, const char *why)
{
	pca9468_log_fault(pca, why);
	pca->failed = true;
	pca9468_stop(pca, why);

	return -EIO;
}

static u32 pca9468_round_down(u32 val, u32 step)
{
	return val - val % step;
}

/* The first request: twice the battery plus headroom, at the input target */
static void pca9468_preset_request(struct pca9468_charger *pca, int vbat_uv)
{
	pca->iin_cc_ua = pca9468_iin_target(pca);
	pca->ta_cur_ua = pca9468_round_down(pca->iin_cc_ua,
					    PCA9468_PPS_CUR_STEP_UA);
	pca->ta_vol_uv = max(PCA9468_TA_MIN_VOL_UV,
			     2 * vbat_uv + PCA9468_TA_VOL_HEADROOM_UV);
	pca->ta_vol_uv = min(pca9468_round_down(pca->ta_vol_uv,
						PCA9468_PPS_VOL_STEP_UV),
			     pca->ta_max_vol_uv);
	pca->prev_iin_ua = 0;
	pca->prev_inc_cur = false;
	pca->cc_vol_tried = false;
	pca->cc_at_limit = false;
}

/* Idle: start when a PPS source is there and the battery wants the current */
static int pca9468_try_start(struct pca9468_charger *pca)
{
	int online, usb_type, vmax, imax, vbat, ret;
	u8 adc[9];

	if (!direct || pca->failed || pca->finished)
		return -EAGAIN;

	online = pca9468_src_online(pca);
	if (online < PCA9468_SRC_ONLINE_FIXED)
		return -EAGAIN;
	if (time_before(jiffies, pca->src_since +
			msecs_to_jiffies(PCA9468_SRC_SETTLE_MS)))
		return -EAGAIN;
	ret = pca9468_psy_get(pca->src, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
	if (ret || (usb_type != POWER_SUPPLY_USB_TYPE_PD_PPS &&
		    usb_type != POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS))
		return -EAGAIN;

	ret = pca9468_read_limits(pca);
	if (ret || pca->cc_ua < 2 * PCA9468_TA_MIN_CUR_UA)
		return -EAGAIN;

	ret = pca9468_read_adc(pca, adc);
	if (ret)
		return ret;
	vbat = pca9468_adc_vbat_uv(adc);
	if (vbat < PCA9468_VBAT_MIN_UV || vbat > PCA9468_VBAT_START_MAX_UV ||
	    vbat >= pca->fv_uv)
		return -EAGAIN;

	/* Every start counts until one reaches cc: no endless restarts */
	if (pca->start_tries >= PCA9468_START_TRIES) {
		dev_info(pca->dev, "%u starts did not get to cc: giving up\n",
			 pca->start_tries);
		pca->failed = true;
		return -EAGAIN;
	}
	pca->start_tries++;
	pca->src_since = jiffies;	/* the next try waits again */

	dev_info(pca->dev,
		 "starting (try %u): battery %d mV, allowed %u mA up to %u mV\n",
		 pca->start_tries, vbat / 1000, pca->cc_ua / 1000,
		 pca->fv_uv / 1000);

	/* PPS at the present voltage and current first */
	ret = pca9468_psy_set(pca->src, POWER_SUPPLY_PROP_ONLINE,
			      PCA9468_SRC_ONLINE_PPS);
	if (ret || pca9468_src_online(pca) != PCA9468_SRC_ONLINE_PPS) {
		/* Not ready, or the request ended in a reset */
		dev_info(pca->dev, "the source did not enter PPS (%d)\n", ret);
		return -EAGAIN;
	}
	pca->last_request = jiffies;

	/* The range of the PPS supply the port policy chose */
	ret = pca9468_psy_get(pca->src, POWER_SUPPLY_PROP_VOLTAGE_MAX, &vmax);
	if (!ret)
		ret = pca9468_psy_get(pca->src, POWER_SUPPLY_PROP_CURRENT_MAX,
				      &imax);
	if (ret || vmax < 2 * pca->fv_uv + PCA9468_TA_VOL_HEADROOM_UV / 2 ||
	    imax < PCA9468_TA_MIN_CUR_UA) {
		dev_info(pca->dev,
			 "PPS range up to %d mV %d mA is not enough (%d)\n",
			 vmax / 1000, imax / 1000, ret);
		pca->failed = true;
		pca9468_stop(pca, "source range");
		return -EAGAIN;
	}
	pca->ta_max_vol_uv = min(vmax, PCA9468_TA_MAX_VOL_UV);
	pca->ta_max_cur_ua = imax;

	ret = pca9468_main_bypass(pca, true);
	if (ret) {
		pca9468_stop(pca, "main charger");
		return ret;
	}

	pca9468_preset_request(pca, vbat);
	pca->retries = 0;
	pca->vin_uv_count = 0;
	ret = pca9468_send_request(pca);
	if (ret) {
		pca9468_stop(pca, "first request");
		return ret;
	}
	pca9468_set_state(pca, PCA9468_PRESET);

	return PCA9468_PDMSG_WAIT_MS;
}

static int pca9468_preset(struct pca9468_charger *pca)
{
	int ret;

	ret = regmap_update_bits(pca->regmap, PCA9468_REG_SAFETY_CTRL,
				 PCA9468_SAFETY_CTRL_OV_DELTA,
				 PCA9468_OV_DELTA_40P);
	if (!ret)
		ret = pca9468_set_iin_cfg(pca, pca->iin_cc_ua);
	if (!ret)
		ret = pca9468_set_vfloat(pca, pca->fv_uv);
	if (!ret)
		ret = pca9468_set_switching(pca, true);
	if (ret)
		return ret;
	pca9468_set_state(pca, PCA9468_CHECK_ACTIVE);

	return PCA9468_ENABLE_WAIT_MS;
}

static int pca9468_check_active(struct pca9468_charger *pca)
{
	unsigned int sts_b, int1_sts, sts_a;
	u8 adc[9];
	int ret;

	ret = regmap_read(pca->regmap, PCA9468_REG_STS_B, &sts_b);
	if (ret)
		return ret;
	if (sts_b & PCA9468_STS_B_ACTIVE) {
		pca9468_set_state(pca, PCA9468_RAMP);
		return PCA9468_PDMSG_WAIT_MS;
	}

	ret = regmap_read(pca->regmap, PCA9468_REG_INT1_STS, &int1_sts);
	if (!ret)
		ret = regmap_read(pca->regmap, PCA9468_REG_STS_A, &sts_a);
	if (ret)
		return ret;
	if (!(int1_sts & PCA9468_INT1_V_OK) ||
	    (int1_sts & (PCA9468_INT1_NTC_TEMP | PCA9468_INT1_CTRL_LIMIT |
			 PCA9468_INT1_TEMP_REG | PCA9468_INT1_TIMER)) ||
	    (sts_a & PCA9468_STS_A_CFLY_SHORT))
		return pca9468_fail(pca, "not active after enable");

	/* No fault: reverse current detection may have put it in standby */
	msleep(PCA9468_REVI_DET_WAIT_MS);
	ret = regmap_read(pca->regmap, PCA9468_REG_STS_B, &sts_b);
	if (ret)
		return ret;
	if (sts_b & PCA9468_STS_B_SHUTDOWN ||
	    !(sts_b & (PCA9468_STS_B_ACTIVE | PCA9468_STS_B_STANDBY)) ||
	    ++pca->retries > PCA9468_ENABLE_RETRIES)
		return pca9468_fail(pca, "did not start");

	dev_info(pca->dev, "not active (STS_B %#x), retry %u\n", sts_b,
		 pca->retries);
	pca9468_set_switching(pca, false);
	ret = pca9468_read_adc(pca, adc);
	if (ret)
		return ret;
	pca9468_preset_request(pca, pca9468_adc_vbat_uv(adc));
	ret = pca9468_send_request(pca);
	if (ret)
		return ret;
	pca9468_set_state(pca, PCA9468_PRESET);

	return PCA9468_PDMSG_WAIT_MS;
}

/* One step of the source's current down, or of its voltage at the floor */
static void pca9468_step_down(struct pca9468_charger *pca)
{
	if (pca->ta_cur_ua > PCA9468_TA_MIN_CUR_UA)
		pca->ta_cur_ua -= PCA9468_PPS_CUR_STEP_UA;
	else
		pca->ta_vol_uv -= PCA9468_PPS_VOL_STEP_UV;
}

static bool pca9468_can_inc_ta_cur(struct pca9468_charger *pca)
{
	return pca->ta_cur_ua + PCA9468_PPS_CUR_STEP_UA <=
	       min(pca->ta_max_cur_ua,
		   pca->iin_cc_ua + PCA9468_TA_CUR_OVER_IIN_UA);
}

/*
 * While running: faults, the limits the battery has now and the loop the
 * chip is in. Returns < 0 when charging was stopped.
 */
static int pca9468_running_check(struct pca9468_charger *pca,
				 enum pca9468_loop *loop, int *iin, int *vbat)
{
	unsigned int sts_a, sts_b, int1_sts;
	u32 iin_cc, old_fv;
	u8 adc[9];
	int ret;

	ret = regmap_read(pca->regmap, PCA9468_REG_STS_B, &sts_b);
	if (!ret)
		ret = regmap_read(pca->regmap, PCA9468_REG_STS_A, &sts_a);
	if (!ret)
		ret = regmap_read(pca->regmap, PCA9468_REG_INT1_STS, &int1_sts);
	if (!ret)
		ret = pca9468_read_adc(pca, adc);
	if (ret) {
		pca9468_stop(pca, "register access");
		return ret;
	}
	*iin = pca9468_adc_iin_ua(pca, adc);
	*vbat = pca9468_adc_vbat_uv(adc);

	/* First: an unplug stops the chip too, and is no fault */
	if (pca9468_src_online(pca) != PCA9468_SRC_ONLINE_PPS) {
		pca9468_stop(pca, "the source left PPS");
		return -ENODEV;
	}
	if (!(sts_b & PCA9468_STS_B_ACTIVE))
		return pca9468_fail(pca, "stopped switching");
	if (int1_sts & PCA9468_INT1_TEMP_REG)
		return pca9468_fail(pca, "die temperature regulation");
	if (*vbat <= PCA9468_VBAT_MIN_UV)
		return pca9468_fail(pca, "battery voltage low");

	if (!direct) {
		pca9468_stop(pca, "disabled");
		return -ECANCELED;
	}

	/*
	 * The battery's limits move with its voltage and temperature, and
	 * with the main charger's thermal limit. Under this converter's
	 * minimum the main charger takes over; a thermal limit lifts again,
	 * so that is no end of the charge.
	 */
	old_fv = pca->fv_uv;
	ret = pca9468_read_limits(pca);
	if (ret || pca->cc_ua < 2 * PCA9468_TA_MIN_CUR_UA) {
		bool throttled = !ret && pca9468_throttled(pca);

		pca->finished = !ret && !throttled;
		pca9468_stop(pca, ret ? "no limits from the main charger" :
			     throttled ? "held back (thermal limit or charge hold)" :
			     "the battery takes too little now");
		return -ECANCELED;
	}
	iin_cc = pca9468_iin_target(pca);
	if (iin_cc != pca->iin_cc_ua) {
		dev_info(pca->dev, "input target %u -> %u mA (battery %u mA)\n",
			 pca->iin_cc_ua / 1000, iin_cc / 1000,
			 pca->cc_ua / 1000);
		/* The limit first when it rises, the source first when it falls */
		if (iin_cc < pca->iin_cc_ua &&
		    pca->ta_cur_ua > iin_cc) {
			pca->ta_cur_ua = max(pca9468_round_down(iin_cc,
						PCA9468_PPS_CUR_STEP_UA),
					     PCA9468_TA_MIN_CUR_UA);
			ret = pca9468_send_request(pca);
			if (ret) {
				pca9468_stop(pca, "request");
				return ret;
			}
		}
		pca->iin_cc_ua = iin_cc;
		pca->cc_vol_tried = false;
		pca->cc_at_limit = false;
		pca9468_set_iin_cfg(pca, iin_cc);
		pca9468_set_vfloat(pca, pca->fv_uv);
	} else if (pca->fv_uv != old_fv) {
		pca9468_set_vfloat(pca, pca->fv_uv);
	}
	/* A higher float (the next step-charging tier): current again */
	if (pca->fv_uv > old_fv && pca->state >= PCA9468_PRE_CV) {
		dev_info(pca->dev, "float voltage %u -> %u mV: back to cc\n",
			 old_fv / 1000, pca->fv_uv / 1000);
		pca->cc_vol_tried = false;
		pca->cc_at_limit = false;
		pca9468_set_state(pca, PCA9468_CC);
	}

	if (sts_a & PCA9468_STS_A_VIN_UV)
		*loop = PCA9468_LOOP_VIN_UV;
	else if (sts_a & PCA9468_STS_A_IIN_LOOP)
		*loop = PCA9468_LOOP_IIN;
	else if (sts_a & PCA9468_STS_A_VFLT_LOOP)
		*loop = PCA9468_LOOP_VFLT;
	else
		*loop = PCA9468_LOOP_NONE;

	if (trace)
		dev_info(pca->dev,
			 "%s: input %d mV %d mA, battery %d mV, die %d C, STS_A %#x\n",
			 pca9468_state_names[pca->state],
			 pca9468_adc_vin_uv(adc) / 1000, *iin / 1000,
			 *vbat / 1000, pca9468_adc_die_temp(adc) / 10, sts_a);

	if (*loop == PCA9468_LOOP_VIN_UV) {
		if (++pca->vin_uv_count > PCA9468_VIN_UV_RETRIES)
			return pca9468_fail(pca, "input undervoltage");
	} else {
		pca->vin_uv_count = 0;
	}

	return 0;
}

/* Send the changed request and look again when the source has settled */
static int pca9468_request_and_wait(struct pca9468_charger *pca)
{
	int ret = pca9468_send_request(pca);

	if (ret) {
		pca9468_stop(pca, "request");
		return ret;
	}

	return PCA9468_PDMSG_WAIT_MS;
}

/* Raise the source until the input current reaches the target */
static int pca9468_ramp(struct pca9468_charger *pca)
{
	enum pca9468_loop loop;
	int iin, vbat, ret;

	ret = pca9468_running_check(pca, &loop, &iin, &vbat);
	if (ret)
		return ret;

	switch (loop) {
	case PCA9468_LOOP_VIN_UV:
		return PCA9468_VIN_UV_WAIT_MS;
	case PCA9468_LOOP_IIN:
		pca9468_step_down(pca);
		pca9468_set_state(pca, PCA9468_CC);
		return pca9468_request_and_wait(pca);
	case PCA9468_LOOP_VFLT:
		pca9468_set_state(pca, PCA9468_PRE_CV);
		return 0;
	case PCA9468_LOOP_NONE:
		break;
	}

	if (iin > (int)pca->iin_cc_ua - PCA9468_IIN_RAMP_OFFSET_UA ||
	    pca->ta_vol_uv >= pca->ta_max_vol_uv) {
		pca9468_set_state(pca, PCA9468_CC);
		return 0;
	}

	if (iin < (int)pca->iin_cc_ua - PCA9468_IIN_PPS_TOL_UA ||
	    iin > pca->prev_iin_ua + PCA9468_IIN_RAMP_OFFSET_UA ||
	    pca->prev_inc_cur) {
		/* Far below, still rising, or a current step did nothing */
		pca->ta_vol_uv = min(pca->ta_vol_uv + PCA9468_RAMP_VOL_STEP_UV,
				     pca->ta_max_vol_uv);
		pca->prev_inc_cur = false;
	} else if (pca9468_can_inc_ta_cur(pca)) {
		/* The source is limiting its current */
		pca->ta_cur_ua += PCA9468_PPS_CUR_STEP_UA;
		pca->prev_inc_cur = true;
	} else {
		pca9468_set_state(pca, PCA9468_CC);
		return 0;
	}
	pca->prev_iin_ua = iin;

	return pca9468_request_and_wait(pca);
}

/* Hold the input current within the window around the target */
static int pca9468_cc(struct pca9468_charger *pca)
{
	enum pca9468_loop loop;
	int iin, vbat, ret;

	ret = pca9468_running_check(pca, &loop, &iin, &vbat);
	if (ret)
		return ret;

	switch (loop) {
	case PCA9468_LOOP_VIN_UV:
		return PCA9468_VIN_UV_WAIT_MS;
	case PCA9468_LOOP_IIN:
		pca9468_step_down(pca);
		return pca9468_request_and_wait(pca);
	case PCA9468_LOOP_VFLT:
		pca9468_set_state(pca, PCA9468_PRE_CV);
		return 0;
	case PCA9468_LOOP_NONE:
		break;
	}

	if (iin > (int)pca->iin_cc_ua + PCA9468_IIN_COMP_OFFSET_UA) {
		pca->cc_vol_tried = false;
		pca->cc_at_limit = false;
		/*
		 * A current limit above the target is not what holds the
		 * current: bring it down to the target first.
		 */
		if (pca->ta_cur_ua > pca->iin_cc_ua &&
		    pca->ta_cur_ua > PCA9468_TA_MIN_CUR_UA)
			pca->ta_cur_ua -= PCA9468_PPS_CUR_STEP_UA;
		else if (pca->ta_vol_uv > PCA9468_TA_MIN_VOL_UV)
			pca->ta_vol_uv -= PCA9468_PPS_VOL_STEP_UV;
		else
			pca9468_step_down(pca);
		return pca9468_request_and_wait(pca);
	}

	if (iin < (int)pca->iin_cc_ua - PCA9468_IIN_COMP_OFFSET_UA &&
	    !pca->cc_at_limit) {
		/*
		 * A voltage step that did not raise the current: the source is
		 * limiting its current, and its voltage setting would only
		 * climb to the maximum for nothing. Take the step back and
		 * raise the current limit instead.
		 */
		if (pca->cc_vol_tried &&
		    iin <= pca->prev_iin_ua + PCA9468_IIN_RAMP_OFFSET_UA / 2) {
			pca->cc_vol_tried = false;
			pca->ta_vol_uv -= PCA9468_PPS_VOL_STEP_UV;
			if (pca9468_can_inc_ta_cur(pca))
				pca->ta_cur_ua += PCA9468_PPS_CUR_STEP_UA;
			else
				pca->cc_at_limit = true;
			return pca9468_request_and_wait(pca);
		}
		pca->prev_iin_ua = iin;
		if (pca->ta_vol_uv < pca->ta_max_vol_uv) {
			pca->ta_vol_uv += PCA9468_PPS_VOL_STEP_UV;
			pca->cc_vol_tried = true;
			return pca9468_request_and_wait(pca);
		}
		if (pca9468_can_inc_ta_cur(pca)) {
			pca->ta_cur_ua += PCA9468_PPS_CUR_STEP_UA;
			return pca9468_request_and_wait(pca);
		}
		pca->cc_at_limit = true;
	} else if (iin >= (int)pca->iin_cc_ua - PCA9468_IIN_COMP_OFFSET_UA) {
		pca->cc_at_limit = false;
	}
	pca->cc_vol_tried = false;

	ret = pca9468_keepalive(pca);
	if (ret) {
		pca9468_stop(pca, "keep-alive");
		return ret;
	}

	return PCA9468_CC_POLL_MS;
}

/* The float voltage loop took over: lower the source until it lets go */
static int pca9468_pre_cv(struct pca9468_charger *pca)
{
	enum pca9468_loop loop;
	int iin, vbat, ret;

	ret = pca9468_running_check(pca, &loop, &iin, &vbat);
	if (ret)
		return ret;

	switch (loop) {
	case PCA9468_LOOP_VIN_UV:
		return PCA9468_VIN_UV_WAIT_MS;
	case PCA9468_LOOP_IIN:
		pca9468_step_down(pca);
		return pca9468_request_and_wait(pca);
	case PCA9468_LOOP_VFLT:
		if (pca->ta_vol_uv <= PCA9468_TA_MIN_VOL_UV) {
			pca->finished = true;
			pca9468_stop(pca, "float voltage at the lowest source voltage");
			return -ECANCELED;
		}
		pca->ta_vol_uv -= PCA9468_PPS_VOL_STEP_UV;
		return pca9468_request_and_wait(pca);
	case PCA9468_LOOP_NONE:
		break;
	}
	pca9468_set_state(pca, PCA9468_CV);

	return PCA9468_CV_POLL_MS;
}

static int pca9468_cv(struct pca9468_charger *pca)
{
	enum pca9468_loop loop;
	int iin, vbat, ret;

	ret = pca9468_running_check(pca, &loop, &iin, &vbat);
	if (ret)
		return ret;

	switch (loop) {
	case PCA9468_LOOP_VIN_UV:
		return PCA9468_VIN_UV_WAIT_MS;
	case PCA9468_LOOP_IIN:
		pca9468_step_down(pca);
		return pca9468_request_and_wait(pca);
	case PCA9468_LOOP_VFLT:
		if (pca->ta_vol_uv <= PCA9468_TA_MIN_VOL_UV) {
			pca->finished = true;
			pca9468_stop(pca, "float voltage at the lowest source voltage");
			return -ECANCELED;
		}
		pca->ta_vol_uv -= PCA9468_PPS_VOL_STEP_UV;
		return pca9468_request_and_wait(pca);
	case PCA9468_LOOP_NONE:
		break;
	}

	/*
	 * The rest is the main charger's: its taper and its termination. At
	 * an earlier tier's float, hold on: the next tier raises it.
	 */
	if (iin < (int)pca->iin_topoff_ua && pca->fv_uv >= pca->fv_final_uv &&
	    vbat >= (int)pca->fv_uv - PCA9468_VFLOAT_EOC_OFFSET_UV) {
		pca->finished = true;
		pca9468_stop(pca, "input current below the top-off level");
		return -ECANCELED;
	}

	ret = pca9468_keepalive(pca);
	if (ret) {
		pca9468_stop(pca, "keep-alive");
		return ret;
	}

	return PCA9468_CV_POLL_MS;
}

static void pca9468_work(struct work_struct *work)
{
	struct pca9468_charger *pca =
		container_of(work, struct pca9468_charger, work.work);
	int ret;

	guard(mutex)(&pca->lock);

	if (!pca9468_get_supplies(pca)) {
		queue_delayed_work(system_freezable_wq, &pca->work,
				   msecs_to_jiffies(PCA9468_IDLE_POLL_MS));
		return;
	}

	switch (pca->state) {
	case PCA9468_IDLE:
		if (pca9468_src_online(pca) < PCA9468_SRC_ONLINE_FIXED) {
			if (!pca->src_gone)
				pca->src_gone = jiffies ?: 1;
			pca->src_since = 0;
			if (pca->main_off)
				pca9468_stop(pca, "the source is gone");
			return;
		}
		/*
		 * A new source gets new tries; one back from a hard reset
		 * (gone for a moment) keeps its count.
		 */
		if (pca->src_gone &&
		    time_after(jiffies, pca->src_gone +
			       msecs_to_jiffies(PCA9468_SRC_GONE_MS))) {
			pca->failed = false;
			pca->finished = false;
			pca->start_tries = 0;
		}
		pca->src_gone = 0;
		if (!pca->src_since)
			pca->src_since = jiffies ?: 1;
		ret = pca9468_try_start(pca);
		if (ret < 0)
			ret = time_before(jiffies, pca->src_since +
				msecs_to_jiffies(PCA9468_SRC_SETTLE_MS)) ?
				PCA9468_SRC_SETTLE_MS : PCA9468_IDLE_POLL_MS;
		break;
	case PCA9468_PRESET:
		ret = pca9468_preset(pca);
		break;
	case PCA9468_CHECK_ACTIVE:
		ret = pca9468_check_active(pca);
		break;
	case PCA9468_RAMP:
		ret = pca9468_ramp(pca);
		break;
	case PCA9468_CC:
		ret = pca9468_cc(pca);
		break;
	case PCA9468_PRE_CV:
		ret = pca9468_pre_cv(pca);
		break;
	case PCA9468_CV:
		ret = pca9468_cv(pca);
		break;
	default:
		ret = -EINVAL;
	}

	if (ret < 0) {
		/* Whatever failed: nothing stays half on */
		if (pca->state != PCA9468_IDLE)
			pca9468_stop(pca, "error");
		ret = PCA9468_IDLE_POLL_MS;
	}
	queue_delayed_work(system_freezable_wq, &pca->work, msecs_to_jiffies(ret));
}

static void pca9468_src_work(struct work_struct *work)
{
	struct pca9468_charger *pca =
		container_of(work, struct pca9468_charger, src_work);

	if (READ_ONCE(pca->state) != PCA9468_IDLE &&
	    pca9468_src_online(pca) < PCA9468_SRC_ONLINE_FIXED)
		mod_delayed_work(system_freezable_wq, &pca->work, 0);
}

static int pca9468_psy_notify(struct notifier_block *nb, unsigned long evt,
			      void *data)
{
	struct pca9468_charger *pca =
		container_of(nb, struct pca9468_charger, nb);
	struct power_supply *psy = data;

	if (evt != PSY_EVENT_PROP_CHANGED || psy == pca->psy)
		return NOTIFY_OK;

	/*
	 * An idle converter is hurried along (a source arrived or left). A
	 * running one polls, and its own requests end up here as well, so it
	 * is only woken when the source is gone (looked at outside this
	 * atomic chain).
	 */
	if (READ_ONCE(pca->state) == PCA9468_IDLE &&
	    (!pca->src || psy == pca->src))
		mod_delayed_work(system_freezable_wq, &pca->work, msecs_to_jiffies(500));
	else if (psy == pca->src)
		queue_work(system_freezable_wq, &pca->src_work);

	return NOTIFY_OK;
}

/* This supply: what the converter does */

static enum power_supply_property pca9468_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_TEMP,
};

static int pca9468_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct pca9468_charger *pca = power_supply_get_drvdata(psy);
	enum pca9468_state state = READ_ONCE(pca->state);
	unsigned int reg;
	u8 adc[9];
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = state >= PCA9468_RAMP;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = state >= PCA9468_RAMP ?
			POWER_SUPPLY_STATUS_CHARGING :
			POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		if (state < PCA9468_RAMP)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
		else if (state >= PCA9468_PRE_CV)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_ADAPTIVE;
		else
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(pca->regmap, PCA9468_REG_IIN_CTRL, &reg);
		val->intval = FIELD_GET(PCA9468_IIN_CTRL_IIN_CFG, reg) * 100000;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(pca->regmap, PCA9468_REG_V_FLOAT, &reg);
		val->intval = PCA9468_VFLOAT_MIN_UV + reg * 5000;
		return ret;
	default:
		break;
	}

	ret = pca9468_read_adc(pca, adc);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:	/* the input */
		val->intval = pca9468_adc_vin_uv(adc);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = state >= PCA9468_RAMP ?
			pca9468_adc_iin_ua(pca, adc) : 0;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = pca9468_adc_die_temp(adc);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct power_supply_desc pca9468_psy_desc = {
	.name = "pca9468-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = pca9468_props,
	.num_properties = ARRAY_SIZE(pca9468_props),
	.get_property = pca9468_get_property,
};

static void pca9468_shutdown_action(void *data)
{
	struct pca9468_charger *pca = data;

	power_supply_unreg_notifier(&pca->nb);
	cancel_work_sync(&pca->src_work);
	cancel_delayed_work_sync(&pca->work);
	scoped_guard(mutex, &pca->lock)
		pca9468_stop(pca, "driver removed");
	if (pca->src)
		power_supply_put(pca->src);
	if (pca->main)
		power_supply_put(pca->main);
}

static int pca9468_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct pca9468_charger *pca;
	int ret;

	pca = devm_kzalloc(dev, sizeof(*pca), GFP_KERNEL);
	if (!pca)
		return -ENOMEM;
	pca->dev = dev;
	i2c_set_clientdata(client, pca);

	ret = devm_mutex_init(dev, &pca->lock);
	if (ret)
		return ret;

	pca->regmap = devm_regmap_init_i2c(client, &pca9468_regmap_config);
	if (IS_ERR(pca->regmap))
		return dev_err_probe(dev, PTR_ERR(pca->regmap), "regmap\n");

	pca->iin_max_ua = 2500000;
	device_property_read_u32(dev, "nxp,input-current-limit-microamp",
				 &pca->iin_max_ua);
	pca->iin_max_ua = min(pca->iin_max_ua, PCA9468_IIN_CFG_MAX_UA);
	pca->iin_topoff_ua = 500000;
	device_property_read_u32(dev, "nxp,input-topoff-microamp",
				 &pca->iin_topoff_ua);

	pca->en_active_low = device_property_read_bool(dev,
						       "nxp,enable-active-low");

	ret = pca9468_hw_init(pca);
	if (ret)
		return dev_err_probe(dev, ret, "initialisation\n");

	psy_cfg.drv_data = pca;
	psy_cfg.fwnode = dev_fwnode(dev);
	pca->psy = devm_power_supply_register(dev, &pca9468_psy_desc, &psy_cfg);
	if (IS_ERR(pca->psy))
		return dev_err_probe(dev, PTR_ERR(pca->psy), "power supply\n");

	INIT_DELAYED_WORK(&pca->work, pca9468_work);
	INIT_WORK(&pca->src_work, pca9468_src_work);
	pca->nb.notifier_call = pca9468_psy_notify;
	ret = power_supply_reg_notifier(&pca->nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, pca9468_shutdown_action, pca);
	if (ret)
		return ret;

	dev_info(dev, "input limit %u mA, top-off %u mA, ADC gain %d %%\n",
		 pca->iin_max_ua / 1000, pca->iin_topoff_ua / 1000,
		 pca->adc_gain);
	queue_delayed_work(system_freezable_wq, &pca->work, msecs_to_jiffies(2000));

	return 0;
}

static int pca9468_suspend(struct device *dev)
{
	struct pca9468_charger *pca = dev_get_drvdata(dev);

	/* Never suspend an active PPS control loop, even on a direct PM request. */
	guard(mutex)(&pca->lock);
	if (pca->state != PCA9468_IDLE || pca->main_off)
		return -EBUSY;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pca9468_pm, pca9468_suspend, NULL);

static void pca9468_i2c_shutdown(struct i2c_client *client)
{
	struct pca9468_charger *pca = i2c_get_clientdata(client);

	cancel_work_sync(&pca->src_work);
	cancel_delayed_work_sync(&pca->work);
	scoped_guard(mutex, &pca->lock)
		pca9468_stop(pca, "shutdown");
}

static const struct of_device_id pca9468_of_match[] = {
	{ .compatible = "nxp,pca9468" },
	{ }
};
MODULE_DEVICE_TABLE(of, pca9468_of_match);

static struct i2c_driver pca9468_driver = {
	.driver = {
		.name = "pca9468-charger",
		.of_match_table = pca9468_of_match,
		.pm = pm_sleep_ptr(&pca9468_pm),
	},
	.probe = pca9468_probe,
	.shutdown = pca9468_i2c_shutdown,
};
module_i2c_driver(pca9468_driver);

MODULE_DESCRIPTION("NXP PCA9468 direct charger driver (USB PD PPS)");
MODULE_LICENSE("GPL");
