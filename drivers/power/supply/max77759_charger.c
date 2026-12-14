// SPDX-License-Identifier: GPL-2.0-only
/*
 * max77759_charger.c - Battery charger driver for MAX77759 charger device.
 *
 * Copyright 2025 Google LLC.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/cpufreq.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/linear_range.h>
#include <linux/math64.h>
#include <linux/mfd/max77759.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/power/max17042_battery.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/string_choices.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* Default values for Fast Charge Current & Float Voltage */
#define CHG_CC_DEFAULT_UA			2266770
#define CHG_FV_DEFAULT_MV			4300

#define MAX_NUM_RETRIES				3
#define PSY_WORK_RETRY_DELAY_MS			10

/* USB 3.x default power, the most a port must supply without a Type-C advertisement */
#define CHG_DEFAULT_ILIM_MAX_UA			900000

static unsigned int default_ilim_ua;
module_param(default_ilim_ua, uint, 0444);
MODULE_PARM_DESC(default_ilim_ua,
		 "Input current limit in uA for a source that advertises no current: used from probe until a tcpm-source reports, and for Type-C default power. 0 (default) keeps charging off in both cases. At most 900000.");

/*
 * The OTG boost's output current limit (CHG_CNFG_05 OTG_ILIM, 500 to 1500 mA
 * in 100 mA steps). The port advertises 900 mA as a source (its PDO; Type-C
 * default current on CC); 1000 mA leaves a margin over that for a sink's
 * inrush, and is the chip's reset value (0x36: OTG_ILIM 6), which stock
 * never changes for its OTG through the external boost (it writes 1500 mA
 * only around fast role swap and wireless TX). Written at each boost enable,
 * so whatever another OS or the bootloader left there does not count.
 */
#define CHG_CNFG_05_OTG_ILIM			GENMASK(3, 0)
#define CHG_OTG_ILIM_MIN_UA			500000
#define CHG_OTG_ILIM_MAX_UA			1500000

static unsigned int otg_ilim_ua = 1000000;
module_param(otg_ilim_ua, uint, 0644);
MODULE_PARM_DESC(otg_ilim_ua,
		 "OTG boost current limit in uA, 500000-1500000 in 100000 steps (rounded down), written at each boost enable; 0 keeps the chip's setting. Default 1000000.");

/*
 * Battery temperature guard: the step-charging policy of the stock phone
 * (Google's google,battery node on gs201 phones: chg-temp-limits,
 * chg-cv-limits, chg-cc-limits; the tier switching of msc_logic() in
 * google_battery.c). Off by default.
 *
 * Tier j charges at its current up to guard_cv_mv[j] as the float voltage,
 * so the charger tapers there; the next tier (higher float, lower current)
 * comes once the voltage is at the tier's and the battery current has been
 * under the next tier's for GUARD_SWITCH_CNT readings. Not charging (no
 * source, or the load above it), the tier follows the voltage again.
 */
/*
 * Charge limit from boot: a udev rule writing the thresholds on the
 * power supply's add uevent loses to the registration, which accepts
 * writes only once it has sent that uevent (-ENODEV before).
 */
static unsigned int charge_start_threshold;
module_param(charge_start_threshold, uint, 0444);
MODULE_PARM_DESC(charge_start_threshold,
		 "CHARGE_CONTROL_START_THRESHOLD at probe, in percent (default 0: 5 under the end)");

static unsigned int charge_end_threshold = 100;
module_param(charge_end_threshold, uint, 0444);
MODULE_PARM_DESC(charge_end_threshold,
		 "CHARGE_CONTROL_END_THRESHOLD at probe, in percent (default 100: no limit)");

static bool temp_guard;
module_param(temp_guard, bool, 0644);
MODULE_PARM_DESC(temp_guard,
		 "Step charging and battery temperature limits as the stock phone does: float voltage and current per voltage tier (4.2/4.3/4.45 V) and temperature band, no charge below 0 or from 55 C. Reads the battery power supply named by guard_psy every 30 s (10 s while tapering). Default off.");

static char guard_psy[32] = "max170xx_battery";
module_param_string(guard_psy, guard_psy, sizeof(guard_psy), 0444);
MODULE_PARM_DESC(guard_psy, "Battery power supply whose temp and voltage_now the guard reads");

static char guard_dc_psy[32] = "pca9468-charger";
module_param_string(guard_dc_psy, guard_dc_psy, sizeof(guard_dc_psy), 0444);
MODULE_PARM_DESC(guard_dc_psy, "Direct charger whose charge_type tells the guard it tapers (adaptive: at its float voltage)");

#define GUARD_PERIOD_MS			30000
#define GUARD_TAPER_MS			10000	/* at a tier's voltage, charging */
#define GUARD_RETRY_MS			2000	/* while there is no reading */
#define GUARD_SWITCH_CNT		3	/* stock: cv-tier-switch-cnt */
#define GUARD_CV_RANGE_UV		100000	/* at the tier: the gauge reads
						 * below the chargers' sense */
#define GUARD_CHARGING_UA		50000	/* less is not charging */
/* IR-drop compensation (guard_comp()), stock's msc_logic_irdrop() values */
#define GUARD_COMP_MS			3000	/* poll while compensating */
#define GUARD_COMP_STEP_MV		20
#define GUARD_COMP_UTV_UV		12500	/* raise when this far under */
#define GUARD_COMP_DEBOUNCE		2	/* readings under before a raise */
#define GUARD_COMP_HOLD			7	/* readings without a raise after
						 * the gauge went over */
#define GUARD_COMP_DPCT			1020	/* at most 2 % over the tier */
#define GUARD_COMP_HW_MAX_MV		4500	/* CHG_CV_PRM's top */
#define GUARD_HYST_DECIC		20	/* 2.0 C into a band before relaxing */
#define GUARD_NBANDS			6
#define GUARD_NTIERS			3

/* Band i is [guard_temp_decic[i], guard_temp_decic[i + 1]), in 0.1 C */
static const int guard_temp_decic[GUARD_NBANDS + 1] = {
	0, 100, 200, 420, 460, 480, 550
};

/* Tier j charges with guard_cv_mv[j] as the float voltage */
static const u32 guard_cv_mv[GUARD_NTIERS] = { 4200, 4300, 4450 };

/* Charge current per band and tier, in percent of the design capacity */
static const u8 guard_cc_pct[GUARD_NBANDS][GUARD_NTIERS] = {
	{  30, 10,  0 },	/*  0-10 C */
	{  50, 30, 30 },	/* 10-20 C */
	{ 100, 70, 50 },	/* 20-42 C */
	{  80, 50, 50 },	/* 42-46 C */
	{  50, 50,  0 },	/* 46-48 C */
	{  30,  0,  0 },	/* 48-55 C */
};

/*
 * Thermal limit on charging, for the skin temperature: the levels of the
 * stock phone's charging cooling device (chg_mdis in Google's google_cpm.c,
 * with the mdis tables of the Pixel 7 Pro's google,cpm node). Level 0 sets
 * no limit, levels 1-25 cap the battery current, and level 26 stops
 * charging. The cap is 4000 mA less 140 mA a level for this charger (3860
 * to 500 mA), and 5000 mA less 160 mA a level for a direct charger beside
 * it (4840 to 1000 mA), which reads it from CONSTANT_CHARGE_CURRENT.
 *
 * The level is the higher of two requests: the thermal framework's, as a
 * cooling device of the PMIC's device tree node, and userspace's, through
 * CHARGE_CONTROL_LIMIT. The battery temperature guard's limits still apply
 * and the lower current wins.
 */
#define THERM_LEVELS			26
#define THERM_MAIN_UA(level)		(4000000 - 140000 * (level))
#define THERM_DIRECT_UA(level)		(5000000 - 160000 * (level))

#define FOREACH_IRQ(S)			\
	S(AICL),			\
	S(CHGIN),			\
	S(WCIN),			\
	S(CHG),				\
	S(INLIM),			\
	S(SYS_UVLO1),			\
	S(SYS_UVLO2),			\
	S(BAT_OILO),			\
	S(CHG_STA_CC),			\
	S(CHG_STA_CV),			\
	S(CHG_STA_TO),			\
	S(CHG_STA_DONE)

#define GENERATE_ENUM(e)		e
#define GENERATE_STRING(s)		#s

enum {
	FOREACH_IRQ(GENERATE_ENUM)
};

static const char *const chgr_irqs_str[] = {
	FOREACH_IRQ(GENERATE_STRING)
};

#define NUM_IRQS			ARRAY_SIZE(chgr_irqs_str)

/* Fast charge current limits (in uA) */
static const struct linear_range chgcc_limit_ranges[] = {
	LINEAR_RANGE(133330, 0x0, 0x2, 0),
	LINEAR_RANGE(200000, 0x3, 0x3C, 66670),
};

/* Charge Termination Voltage Limits (in mV) */
static const struct linear_range chg_cv_prm_ranges[] = {
	LINEAR_RANGE(3800, 0x38, 0x39, 100),
	LINEAR_RANGE(4000, 0x0, 0x32, 10),
};

/* OTG boost output current limits (in uA); selector 0 is "no limit" */
static const struct linear_range otg_ilim_ranges[] = {
	LINEAR_RANGE(CHG_OTG_ILIM_MIN_UA, 0x1, 0xB, 100000),
};

/* USB input current limits (in uA) */
static const struct linear_range chgin_ilim_ranges[] = {
	LINEAR_RANGE(100000, 0x3, 0x7F, 25000),
};

struct max77759_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct regulator_dev *chgin_otg_rdev;
	struct notifier_block nb;
	struct power_supply *tcpm_psy;
	struct delayed_work psy_work;
	struct mutex retry_lock; /* Protects psy_work_retry_cnt */
	u32 psy_work_retry_cnt;
	int irqs[NUM_IRQS];
	bool awake;		/* holding the system awake: an input is there */
	struct mutex lock; /* protects the state below */
	enum max77759_chgr_mode mode;
	bool inhibit;	/* charge suspended: guard_inhibit, the thermal limit or a hold */
	bool guard_inhibit;	/* charge suspended by the temperature guard */
	/*
	 * Charge thresholds (CHARGE_CONTROL_START/END_THRESHOLD, percent): at
	 * the end threshold charging holds, the system running from the input,
	 * until the battery is down to the start threshold. End 100: off.
	 */
	u8 limit_start;
	u8 limit_end;
	bool limit_hold;	/* held at the end threshold */
	bool user_hold;		/* CHARGE_BEHAVIOUR inhibit-charge from userspace */
	bool bypass;	/* another charger feeds the battery: buck and charger off */
	bool otg_stopped;	/* unbind or shutdown: no OTG boost any more */
	bool wcin_busy;
	bool wcin_selected;
	bool wcin_charging;
	unsigned int saved_wcin_ilim;
	struct delayed_work wcin_work;
	struct wakeup_source *wcin_ws;
	bool wcin_auto;
	bool wcin_blocked;
	bool wcin_irq_wake;
	unsigned int wcin_samples;
	unsigned int wcin_absent;
	unsigned int wcin_skin_level;
	unsigned int wcin_ilim;
	unsigned int wcin_step, wcin_ticks, wcin_cc;
	unsigned int wcin_pi_level;
	unsigned long wcin_pi_next;
	int wcin_integral;
	bool wcin_pi_active;
	unsigned int wcin_previous_cc;
	unsigned long wcin_settle_until, wcin_resume_after;
	bool wcin_cooling;
	unsigned int wcin_droops;
	unsigned int wcin_lost_steps;
	u32 base_cc_ua;	/* this charger's current before the thermal limit */

	/* Thermal limit, THERM_LEVELS = charging off */
	unsigned int therm_cdev_level;	/* the thermal framework's request */
	unsigned int therm_user_level;	/* userspace's request */
	unsigned int therm_level;	/* the higher of the two, in force */

	/* Temperature guard */
	struct delayed_work guard_work;
	bool guard_active;
	int guard_band;		/* -1: charging inhibited */
	bool guard_no_reading;	/* inhibited for want of a reading */
	int guard_tier;
	int guard_switch_cnt;	/* readings under the next tier's current */
	u32 guard_comp_mv;	/* float over the tier's, for the IR drop */
	int guard_comp_cnt;	/* > 0: readings under; < 0: hold after over */
	u32 fv_max_mv;		/* limits from the battery description */
	u32 cc_max_ua;	/* board limit without step charging */
	bool cheetah_profile;
	u32 design_uah;
	/* What the guard lets the battery take now, for a direct charger */
	u32 guard_cc_ua;	/* 0: nothing (inhibited, or no guard) */
	u32 guard_fv_mv;
	u32 guard_programmed_fv_mv;	/* verified CV including compensation */
	u32 guard_fv_top_mv;	/* the last tier's, 0: no guard */

	/* Battery droop: the CPUs lose their boost frequencies for a while */
	struct freq_qos_request *droop_reqs;	/* one per possible CPU */
	struct delayed_work droop_work;
	struct mutex droop_lock;	/* droop_reqs */
};

static inline int unlock_prot_regs(struct max77759_charger *chg, bool unlock)
{
	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_06,
				  MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT, unlock
				  ? MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT : 0);
}

static int charger_input_valid(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_INT_OK, &val);
	if (ret)
		return ret;

	/*
	 * CHGIN alone says whether the input is there. CHG_OK clears when a
	 * charge is done (and on charger faults), which the status property
	 * already reports.
	 */
	return !!(val & MAX77759_CHGR_REG_CHG_INT_CHGIN);
}

static int get_online(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = charger_input_valid(chg);
	if (ret <= 0)
		return ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_02, &val);
	if (ret)
		return ret;

	guard(mutex)(&chg->lock);

	return (val & MAX77759_CHGR_REG_CHG_DETAILS_02_CHGIN_STS) &&
		(chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON) && !chg->bypass;
}

static int get_status(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_STATUS_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_DONE:
		return POWER_SUPPLY_STATUS_FULL;
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_OFF:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	default:
		break;
	}

	return POWER_SUPPLY_STATUS_UNKNOWN;
}

static int get_charge_type(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
		return POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
		return POWER_SUPPLY_CHARGE_TYPE_FAST;
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_CHARGE_TYPE_STANDARD;
	case MAX77759_CHGR_CHG_DTLS_DONE:
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
	case MAX77759_CHGR_CHG_DTLS_OFF:
		return POWER_SUPPLY_CHARGE_TYPE_NONE;
	default:
		break;
	}

	return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
}

static int get_chg_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_CHGIN_DTLS, val)) {
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE:
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_MARGINAL_VOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID:
		return POWER_SUPPLY_HEALTH_GOOD;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_batt_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_BAT_DTLS, val)) {
	case MAX77759_CHGR_BAT_DTLS_NO_BATT_CHG_SUSP:
		return POWER_SUPPLY_HEALTH_NO_BATTERY;
	case MAX77759_CHGR_BAT_DTLS_DEAD_BATTERY:
		return POWER_SUPPLY_HEALTH_DEAD;
	case MAX77759_CHGR_BAT_DTLS_BAT_CHG_TIMER_FAULT:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OKAY:
	case MAX77759_CHGR_BAT_DTLS_BAT_ONLY_MODE:
		return POWER_SUPPLY_HEALTH_GOOD;
	case MAX77759_CHGR_BAT_DTLS_BAT_UNDERVOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERCURRENT:
		return POWER_SUPPLY_HEALTH_OVERCURRENT;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_health(struct max77759_charger *chg)
{
	int ret;

	ret = get_online(chg);
	if (ret < 0)
		return ret;

	if (ret) {
		ret = get_chg_health(chg);
		if (ret < 0 || ret != POWER_SUPPLY_HEALTH_GOOD)
			return ret;
	}

	return get_batt_health(chg);
}

static int get_fast_charge_current(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
	ret = linear_range_get_value_array(chgcc_limit_ranges,
					   ARRAY_SIZE(chgcc_limit_ranges),
					   regval, &val);
	return ret ? ret : val;
}

static int set_fast_charge_current_limit(struct max77759_charger *chg,
					 u32 cc_max_ua)
{
	bool found;
	u32 regval;

	linear_range_get_selector_high_array(chgcc_limit_ranges,
					     ARRAY_SIZE(chgcc_limit_ranges),
					     cc_max_ua, &regval, &found);
	if (!found)
		return -EINVAL;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02,
				  MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
}

/* For profile-controlled charging, check the PMIC rather than trusting
 * the MFD cache. A failed transfer must not silently retain a higher tier.
 */
static int charger_set_checked(struct max77759_charger *chg, u32 reg, u32 mask, u32 val)
{
	u32 actual;
	int ret;

	ret = regmap_update_bits(chg->regmap, reg, mask, val);
	if (ret || !chg->cheetah_profile)
		return ret;
	ret = regmap_read_bypassed(chg->regmap, reg, &actual);
	if (ret || (actual & mask) == val)
		return ret;

	ret = regmap_write_bits(chg->regmap, reg, mask, val);
	if (ret)
		return ret;
	ret = regmap_read_bypassed(chg->regmap, reg, &actual);
	if (ret)
		return ret;
	return (actual & mask) == val ? 0 : -EIO;
}

/* The highest setting at or under cc_ua (the call above rounds up) */
static int set_fast_charge_current_cap(struct max77759_charger *chg, u32 cc_ua)
{
	bool found;
	u32 regval;
	int ret;

	ret = linear_range_get_selector_low_array(chgcc_limit_ranges,
						  ARRAY_SIZE(chgcc_limit_ranges),
						  cc_ua, &regval, &found);
	if (ret)
		return ret;

	return charger_set_checked(chg, MAX77759_CHGR_REG_CHG_CNFG_02,
				   MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
}

static int get_float_voltage(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM, regval);
	ret = linear_range_get_value_array(chg_cv_prm_ranges,
					   ARRAY_SIZE(chg_cv_prm_ranges),
					   regval, &val);

	return ret ? ret : val;
}

static int set_float_voltage_limit(struct max77759_charger *chg, u32 fv_mv)
{
	u32 regval;
	bool found;

	linear_range_get_selector_high_array(chg_cv_prm_ranges,
					     ARRAY_SIZE(chg_cv_prm_ranges),
					     fv_mv, &regval, &found);
	if (!found)
		return -EINVAL;

	return charger_set_checked(chg, MAX77759_CHGR_REG_CHG_CNFG_04,
				   MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM, regval);
}

static int get_input_current_limit(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM, regval);
	regval = umax(regval, chgin_ilim_ranges[0].min_sel);

	ret = linear_range_get_value_array(chgin_ilim_ranges,
					   ARRAY_SIZE(chgin_ilim_ranges),
					   regval, &val);

	return ret ? ret : val;
}

static int set_input_current_limit(struct max77759_charger *chg, int ilim_ua)
{
	u32 regval;

	if (ilim_ua < 0)
		return -EINVAL;

	linear_range_get_selector_within(chgin_ilim_ranges, ilim_ua, &regval);

	/* Pantah explicitly disables automatic IBUS selection when TCPM
	 * supplies the input limit. Preserve other boards' reset policy.
	 */
	if (chg->cheetah_profile)
		return charger_set_checked(chg, MAX77759_CHGR_REG_CHG_CNFG_09,
					   GENMASK(7, 0), BIT(7) | regval);
	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09,
				  MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM,
				  regval);
}

/* Google reads the MAX77759 M5 IIn ADC four times and uses a different
 * scale for each input. Neither the cell current nor TCPM's contract is
 * an input measurement. Never report the buck's ADC as PCA9468 current.
 */
static int max77759_input_sample(struct max77759_charger *chg, struct regmap *fg)
{
	unsigned int mode, route, ok, details, scale, raw, sum = 0;
	int ret, i;

	guard(mutex)(&chg->lock);
	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &mode);
	if (ret)
		return ret;
	if (FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode) !=
	    MAX77759_CHGR_MODE_CHG_BUCK_ON || chg->bypass)
		return -ENODATA;
	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_12, &route);
	if (ret)
		return ret;
	route &= MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL |
		 MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL;
	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_02, &details);
	if (ret)
		return ret;
	if (route == MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL &&
	    (ok & MAX77759_CHGR_REG_CHG_INT_CHGIN) &&
	    (details & MAX77759_CHGR_REG_CHG_DETAILS_02_CHGIN_STS))
		scale = 125;
	else if (route == MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL &&
		 (ok & MAX77759_CHGR_REG_CHG_INT_WCIN) && (details & BIT(4)))
		scale = 156;
	else
		return -ENODATA;

	for (i = 0; i < 4; i++) {
		ret = regmap_read(fg, MAX77759_IIn, &raw);
		if (ret)
			return ret;
		sum += raw;
	}
	return (sum / 4) * scale;
}

static int max77759_input_current(struct max77759_charger *chg)
{
	struct power_supply *gauge;
	struct device *dev;
	struct regmap *fg;
	int ret = -ENODATA;

	gauge = power_supply_get_by_name(guard_psy);
	if (!gauge)
		return -ENODATA;
	dev = gauge->dev.parent;
	if (dev && of_device_is_compatible(dev->of_node, "maxim,max77759-fg") &&
	    device_trylock(dev)) {
		fg = dev_get_regmap(dev, NULL);
		if (fg)
			ret = max77759_input_sample(chg, fg);
		device_unlock(dev);
	}
	power_supply_put(gauge);
	return ret;
}

static const enum power_supply_property max77759_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static u32 therm_direct_cap(unsigned int level)
{
	if (level >= THERM_LEVELS)
		return 0;
	return level ? THERM_DIRECT_UA(level) : U32_MAX;
}

static int max77759_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *pval)
{
	struct max77759_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = get_online(chg);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = charger_input_valid(chg);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = get_status(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = get_charge_type(chg);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = get_health(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = get_fast_charge_current(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		/*
		 * With the guard on, the float voltage of its last tier in this
		 * band: what the battery may be charged to in the end. A direct
		 * charger tells from it whether a taper is the end of the charge
		 * or the end of a tier.
		 */
		ret = READ_ONCE(chg->guard_fv_top_mv);
		ret = ret ? ret * 1000 : get_float_voltage(chg);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = max77759_input_current(chg);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = get_input_current_limit(chg);
		break;
	/*
	 * Not this charger's own settings (the _MAX properties): the current
	 * and float voltage the temperature guard allows the battery now,
	 * which a direct charger beside this one follows. 0 uA: none.
	 */
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		/* Nothing while a charge limit or userspace holds charging */
		if (READ_ONCE(chg->limit_hold) || READ_ONCE(chg->user_hold))
			ret = 0;
		else
			ret = min(READ_ONCE(chg->guard_cc_ua),
				  therm_direct_cap(READ_ONCE(chg->therm_level)));
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = READ_ONCE(chg->guard_fv_mv) * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* A hold first: a direct charger reads it as a pause */
		scoped_guard(mutex, &chg->lock) {
			if (chg->limit_hold || chg->user_hold)
				ret = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
			else if (chg->bypass)
				ret = POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
			else
				ret = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		}
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		ret = READ_ONCE(chg->limit_start);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		ret = READ_ONCE(chg->limit_end);
		break;
	/* The thermal limit in force, whoever asked for it */
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		ret = READ_ONCE(chg->therm_level);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX:
		ret = THERM_LEVELS;
		break;
	default:
		ret = -EINVAL;
	}

	pval->intval = ret;
	return ret < 0 ? ret : 0;
}

static int charger_write_mode(struct max77759_charger *chg,
			      enum max77759_chgr_mode mode);
static void therm_set_level(struct max77759_charger *chg, bool user,
			    unsigned int level);

/*
 * Force discharge: buck and charger off although the input is there, so the
 * system runs from the battery. A direct charger (the PCA9468 on the Pixel 7
 * Pro) asks for this while it feeds the battery from the same input, as
 * Google's charging policy does (mode 0x0, "USB_DC").
 */
static void charger_apply_limits(struct max77759_charger *chg);

static int max77759_charger_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct max77759_charger *chg = power_supply_get_drvdata(psy);
	bool bypass;
	int ret = 0;

	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT) {
		if (pval->intval < 0 || pval->intval > THERM_LEVELS)
			return -EINVAL;
		therm_set_level(chg, true, pval->intval);
		return 0;
	}

	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	    psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD) {
		if (pval->intval < 0 || pval->intval > 100)
			return -EINVAL;
		scoped_guard(mutex, &chg->lock) {
			if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD)
				chg->limit_end = pval->intval;
			else
				chg->limit_start = pval->intval;
		}
		/* The guard compares the battery with them now */
		mod_delayed_work(system_freezable_wq, &chg->guard_work, 0);
		return 0;
	}

	if (psp != POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		return -EINVAL;

	guard(mutex)(&chg->lock);

	/*
	 * force-discharge and auto come from a direct charger taking the input
	 * and giving it back; inhibit-charge holds charging (the system keeps
	 * running from the input) until auto.
	 */
	switch (pval->intval) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		if (!chg->bypass) {
			if (chg->user_hold) {
				chg->user_hold = false;
				charger_apply_limits(chg);
			}
			return 0;
		}
		bypass = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		if (chg->wcin_selected)
			return -EBUSY;
		bypass = true;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		if (!chg->user_hold) {
			chg->user_hold = true;
			charger_apply_limits(chg);
		}
		return 0;
	default:
		return -EINVAL;
	}

	if (chg->bypass == bypass)
		return 0;
	chg->bypass = bypass;
	if (chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON)
		ret = charger_write_mode(chg, chg->mode);
	dev_info(chg->dev, "buck and charger %s\n",
		 bypass ? "off for a direct charger" : "back on");

	return ret;
}

static int max77759_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static const struct power_supply_desc max77759_charger_desc = {
	.name = "max77759-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = max77759_charger_props,
	.num_properties = ARRAY_SIZE(max77759_charger_props),
	.get_property = max77759_charger_get_property,
	.set_property = max77759_charger_set_property,
	.property_is_writeable = max77759_charger_property_is_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
};

/*
 * The mode the hardware gets: buck only while the guard or the thermal limit
 * inhibits charging, nothing while a direct charger has the input
 */
static int charger_write_mode(struct max77759_charger *chg,
			      enum max77759_chgr_mode mode)
{
	if (mode == MAX77759_CHGR_MODE_CHG_BUCK_ON && chg->bypass)
		mode = MAX77759_CHGR_MODE_OFF;
	else if (mode == MAX77759_CHGR_MODE_CHG_BUCK_ON && chg->inhibit)
		mode = MAX77759_CHGR_MODE_BUCK_ON;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00,
				  MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode);
}

/* Under chg->lock */
static int __charger_set_mode(struct max77759_charger *chg,
			      enum max77759_chgr_mode mode)
{
	int ret;

	lockdep_assert_held(&chg->lock);

	if (chg->mode == mode)
		return 0;

	if ((mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
	     mode == MAX77759_CHGR_MODE_OTG_BOOST_ON) &&
	    chg->mode != MAX77759_CHGR_MODE_OFF) {
		dev_err(chg->dev, "Invalid mode transition from %d to %d\n",
			chg->mode, mode);
		return -EINVAL;
	}

	ret = charger_write_mode(chg, mode);
	if (ret)
		return ret;

	chg->mode = mode;
	return 0;
}

/*
 * Bounded WCIN bring-up on cheetah. Keep the receiver limit separate from
 * CHGIN. Google max77759_wcin_set_ilim_max_ua(): 125 mA at code 3,
 * 31.25 mA per step above that. Zero is not an input disconnect.
 */
#define WCIN_ILIM_MASK		GENMASK(5, 0)
#define WCIN_TRIAL_UA		250000
#define WCIN_TRIAL_CODE		(3 + (WCIN_TRIAL_UA - 125000) / 31250)
#define WCIN_TRIAL_CC_UA	200000
#define WCIN_TRIAL_CC_CODE	3
#define WCIN_EPP_STEPS		8
#define WCIN_EPP_UA		1000000
#define WCIN_EPP_CC_CODE	34 /* 2266770 uA */
#define WCIN_CC_UA(code)	(200000U + ((code) - 3) * 66670U)
#define WCIN_DTLS_MASK		GENMASK(4, 3)
#define WCIN_STS		BIT(4)
#define INPUT_WCIN		MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL
#define INPUT_CHGIN		MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL
#define INPUT_MASK		(INPUT_CHGIN | INPUT_WCIN)

/* The MFD caches CNFG registers. Verify on the wire, even on a retry. */
static int wcin_write(struct max77759_charger *chg, unsigned int reg,
		      unsigned int mask, unsigned int value)
{
	unsigned int actual;
	int ret;

	lockdep_assert_held(&chg->lock);
	ret = regmap_write_bits(chg->regmap, reg, mask, value);
	if (ret)
		return ret;
	ret = regmap_read_bypassed(chg->regmap, reg, &actual);
	if (ret)
		return ret;
	return (actual & mask) == value ? 0 : -EIO;
}

/* CP4A charging skin trips and release temperatures. Sample the
 * virtual sensor during each check rather than waiting for its 5-10 s poll.
 * The thermal core and userspace can always request a stricter ceiling.
 */
static unsigned int wcin_skin_level(unsigned int old, int mc)
{
	if (mc >= 47000 || (old >= 26 && mc >= 45100))
		return 26;
	if (mc >= 45000 || (old >= 19 && mc >= 43100))
		return 19;
	if (mc >= 41000 || (old >= 1 && mc >= 36100))
		return 1;
	return 0;
}

/* CP4A VIRTUAL-SKIN-CHARGE PI loop in milli-Celsius and microwatts.
 * The kernel thermal zones still apply independently. Unlike Android's
 * HAL we have no synchronized PARTIAL_SYSTEM_POWER vote here.
 */
static void wcin_update_budget(struct max77759_charger *chg, int mc)
{
	static const int power_mw[] = {
		3660, 3503, 3349, 3200, 3056, 2915, 2779, 2647, 2519,
		2396, 2277, 2162, 2051, 1945, 1843, 1745, 1651, 1562,
		1477, 1396, 1319, 1247, 1179, 1115, 1055, 1000,
	};
	int err, budget;
	unsigned int target;

	if (mc < 33100 || (!chg->wcin_pi_active && mc < 35000)) {
		chg->wcin_pi_active = false;
		chg->wcin_pi_level = 0;
		return;
	}
	if (!chg->wcin_pi_active) {
		chg->wcin_pi_active = true;
		chg->wcin_integral = 1383000;
	} else if (time_before(jiffies, chg->wcin_pi_next)) {
		return;
	}
	chg->wcin_pi_next = jiffies + msecs_to_jiffies(7000);
	err = 41000 - mc;
	if ((err < 0 && chg->wcin_pi_level < 25) ||
	    (err > 0 && err < 8000 && chg->wcin_pi_level))
		chg->wcin_integral = clamp(chg->wcin_integral + 27 * err, -1383000, 1383000);
	budget = (2383000 + 213 * err + chg->wcin_integral) / 1000;
	for (target = 0; target < 25 && budget < power_mw[target]; target++)
		;
	if (target > chg->wcin_pi_level)
		chg->wcin_pi_level++;
	else if (target < chg->wcin_pi_level)
		chg->wcin_pi_level--;
}

static unsigned int wcin_level(struct max77759_charger *chg)
{
	return max(chg->therm_level, max(chg->wcin_skin_level, chg->wcin_pi_level));
}

static unsigned int wcin_limit_code(struct max77759_charger *chg)
{
	unsigned int level = wcin_level(chg);
	unsigned int code = WCIN_TRIAL_CODE + 3 * chg->wcin_step;

	if (level >= THERM_LEVELS)
		return 0; /* disconnect, never write this as an input limit */
	/* CP4A google,mdis-out0-limits second half: 1100 to 400 mA.
	 * Quantize down to a MAX77759 selector as in Google's driver.
	 */
	if (level)
		code = min(code, 3U + (1100000U - 28000U * level - 125000U) / 31250U);
	return code;
}

static int wcin_set_limit(struct max77759_charger *chg)
{
	unsigned int code = wcin_limit_code(chg);
	int ret;

	if (!code)
		return -EBUSY;
	if (code == chg->wcin_ilim) {
		unsigned int actual;

		ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_10,
					   &actual);
		if (ret)
			return ret;
		return (actual & WCIN_ILIM_MASK) == code ? 0 : -EIO;
	}
	ret = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_10, WCIN_ILIM_MASK, code);
	if (!ret)
		chg->wcin_ilim = code;
	return ret;
}

static int wcin_route(struct max77759_charger *chg, bool enable)
{
	unsigned int prot = MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT;
	int ret, relock;

	ret = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_06, prot, prot);
	if (!ret && enable)
		ret = wcin_set_limit(chg);
	if (!ret)
		ret = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_12,
				 INPUT_MASK, enable ? INPUT_WCIN : INPUT_CHGIN);
	if (!ret && !enable)
		ret = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_10,
				 WCIN_ILIM_MASK, chg->saved_wcin_ilim);

	relock = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_06, prot, 0);
	return ret ?: relock;
}

static int wcin_mode(struct max77759_charger *chg, enum max77759_chgr_mode mode)
{
	int ret;

	ret = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_00,
			 MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode);
	if (!ret)
		chg->mode = mode;
	return ret;
}

/* Also called by the USB worker before it may select a wired mode. */
static int wcin_stop(struct max77759_charger *chg)
{
	int off, restore, i;

	lockdep_assert_held(&chg->lock);
	if (!chg->wcin_selected)
		return 0;

	for (i = 0; i < 3; i++) {
		off = wcin_mode(chg, MAX77759_CHGR_MODE_OFF);
		/* Do not transfer an EPP-only battery current to CHGIN. */
		if (!off && chg->wcin_charging) {
			restore = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_02,
					     MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC,
					     WCIN_TRIAL_CC_CODE);
			if (restore)
				continue;
		}
		restore = off ? off : wcin_route(chg, false);
		if (!off && !restore) {
			chg->wcin_selected = false;
			chg->wcin_ilim = 0;
			chg->wcin_step = 0;
			chg->wcin_ticks = 0;
			chg->wcin_droops = 0;
			chg->wcin_lost_steps = 0;
			chg->wcin_cc = 0;
			chg->wcin_previous_cc = 0;
			chg->wcin_cooling = false;
			if (chg->wcin_charging) {
				chg->wcin_charging = false;
				/* The guard may have changed tiers during the trial. */
				charger_apply_limits(chg);
			}
			return 0;
		}
	}
	dev_err(chg->dev, "WCIN shutdown unconfirmed: off=%d restore=%d\n", off, restore);
	return off ?: restore;
}

static int charger_set_mode(struct max77759_charger *chg,
			    enum max77759_chgr_mode mode)
{
	guard(mutex)(&chg->lock);

	return __charger_set_mode(chg, mode);
}

/*
 * The mode for what the Type-C port reports on its input side (a source
 * there or none): the OTG boost belongs to the chgin-otg regulator, and
 * only its consumer turns it off. A notification while we source VBUS (a
 * port reset, a current limit change) must not take VBUS away under it.
 */
static int charger_set_input_mode(struct max77759_charger *chg,
				  enum max77759_chgr_mode mode)
{
	int ret;

	guard(mutex)(&chg->lock);

	if (chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON)
		return 0;

	ret = wcin_stop(chg);
	if (ret)
		return ret;
	return __charger_set_mode(chg, mode);
}

/*
 * Under chg->lock: this charger's current, the lower of the guard's (or the
 * battery's when the guard is off) and the thermal cap, and its mode.
 */
static void charger_apply_limits(struct max77759_charger *chg)
{
	unsigned int level = chg->therm_level;
	bool inhibit = chg->guard_inhibit || level >= THERM_LEVELS ||
		       chg->limit_hold || chg->user_hold;

	/* Only the verified EPP worker may raise WCIN battery current.
	 * A tighter battery vote takes effect immediately, even between ticks.
	 */
	if (chg->wcin_charging) {
		if (inhibit || READ_ONCE(chg->guard_cc_ua) < WCIN_CC_UA(chg->wcin_cc) ||
		    (level && wcin_set_limit(chg))) {
			chg->inhibit = inhibit;
			if (wcin_stop(chg))
				chg->wcin_blocked = true;
		}
		return;
	}

	if (chg->cheetah_profile) {
		u32 cap = chg->base_cc_ua;

		if (inhibit || chg->otg_stopped || !READ_ONCE(temp_guard))
			cap = min(cap, chg->cc_max_ua);
		if (level && level < THERM_LEVELS)
			cap = min(cap, THERM_MAIN_UA(level));
		if (set_fast_charge_current_cap(chg, cap)) {
			dev_err_ratelimited(chg->dev, "cannot apply battery limit %u uA\n", cap);
			inhibit = true;
		}
	} else if (level && level < THERM_LEVELS &&
		   THERM_MAIN_UA(level) < chg->base_cc_ua) {
		set_fast_charge_current_cap(chg, THERM_MAIN_UA(level));
	} else {
		set_fast_charge_current_limit(chg, chg->base_cc_ua);
	}

	if (chg->inhibit == inhibit)
		return;
	chg->inhibit = inhibit;
	if (chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON)
		charger_write_mode(chg, chg->mode);
}

static void therm_set_level(struct max77759_charger *chg, bool user,
			    unsigned int level)
{
	unsigned int old, new;

	scoped_guard(mutex, &chg->lock) {
		if (user)
			chg->therm_user_level = level;
		else
			chg->therm_cdev_level = level;
		old = chg->therm_level;
		new = max(chg->therm_cdev_level, chg->therm_user_level);
		if (new == old)
			return;
		WRITE_ONCE(chg->therm_level, new);
		charger_apply_limits(chg);
	}

	if (new >= THERM_LEVELS)
		dev_info(chg->dev, "thermal limit %u: charging off\n", new);
	else if (new)
		dev_info(chg->dev,
			 "thermal limit %u: charge at most %u mA, direct %u mA\n",
			 new, THERM_MAIN_UA(new) / 1000,
			 THERM_DIRECT_UA(new) / 1000);
	else
		dev_info(chg->dev, "thermal limit off\n");

	/* A direct charger polls its limits; userspace hears it now */
	power_supply_changed(chg->psy);
}

static int therm_get_max_state(struct thermal_cooling_device *cdev,
			       unsigned long *state)
{
	*state = THERM_LEVELS;
	return 0;
}

static int therm_get_cur_state(struct thermal_cooling_device *cdev,
			       unsigned long *state)
{
	struct max77759_charger *chg = cdev->devdata;

	scoped_guard(mutex, &chg->lock)
		*state = chg->therm_cdev_level;
	return 0;
}

static int therm_set_cur_state(struct thermal_cooling_device *cdev,
			       unsigned long state)
{
	struct max77759_charger *chg = cdev->devdata;

	if (state > THERM_LEVELS)
		return -EINVAL;
	therm_set_level(chg, false, state);
	return 0;
}

static const struct thermal_cooling_device_ops therm_cdev_ops = {
	.get_max_state = therm_get_max_state,
	.get_cur_state = therm_get_cur_state,
	.set_cur_state = therm_set_cur_state,
};

static int chgin_otg_set_ilim(struct max77759_charger *chg)
{
	unsigned int ua = READ_ONCE(otg_ilim_ua);
	u32 regval;
	bool found;
	int ret;

	if (!ua)
		return 0;

	ua = clamp(ua, CHG_OTG_ILIM_MIN_UA, CHG_OTG_ILIM_MAX_UA);
	ret = linear_range_get_selector_low_array(otg_ilim_ranges,
						  ARRAY_SIZE(otg_ilim_ranges),
						  ua, &regval, &found);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_05,
				 CHG_CNFG_05_OTG_ILIM, regval);
	if (ret)
		return ret;

	linear_range_get_value_array(otg_ilim_ranges, ARRAY_SIZE(otg_ilim_ranges),
				     regval, &ua);
	dev_info(chg->dev, "OTG boost, current limit %u mA\n", ua / 1000);
	return 0;
}

/*
 * The boost only from a port with nothing on its input: the port controller
 * sources VBUS only once it has read vSafe0V, so an input here means that
 * something else feeds VBUS. With none, a charging mode is left over from
 * before (the probe's default_ilim_ua start, a source that went without a
 * notification): the charger goes off first, as the boost may only come from
 * off.
 */
static int enable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);
	int input, ret;

	guard(mutex)(&chg->lock);

	if (chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON)
		return 0;
	if (chg->wcin_selected)
		return -EBUSY;
	if (chg->otg_stopped)
		return -ESHUTDOWN;

	input = charger_input_valid(chg);
	if (input < 0)
		return input;
	if (input) {
		dev_err(chg->dev, "OTG boost refused: an input is on CHGIN (mode %#x)\n",
			chg->mode);
		return -EBUSY;
	}

	if (chg->mode != MAX77759_CHGR_MODE_OFF) {
		dev_info(chg->dev, "mode %#x with no input: off for the OTG boost\n",
			 chg->mode);
		ret = __charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
		if (ret)
			return ret;
	}

	ret = chgin_otg_set_ilim(chg);
	if (ret)
		return ret;

	return __charger_set_mode(chg, MAX77759_CHGR_MODE_OTG_BOOST_ON);
}

static int disable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	return charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
}

static int chgin_otg_status(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);

	return chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON;
}

static const struct regulator_ops chgin_otg_reg_ops = {
	.enable = enable_chgin_otg,
	.disable = disable_chgin_otg,
	.is_enabled = chgin_otg_status,
};

/*
 * The boost off for good when the driver goes (unbind, reboot, power off,
 * kexec): the charger keeps its mode across an AP reset, and nothing must
 * be left sourcing VBUS with no driver or kernel behind it. The port
 * controller may still hold the regulator; a later enable is refused.
 */
static void chgin_otg_stop(struct max77759_charger *chg, const char *why)
{
	guard(mutex)(&chg->lock);

	chg->otg_stopped = true;
	if (!wcin_stop(chg) && chg->cheetah_profile)
		charger_apply_limits(chg);
	if (chg->mode != MAX77759_CHGR_MODE_OTG_BOOST_ON)
		return;

	if (__charger_set_mode(chg, MAX77759_CHGR_MODE_OFF))
		dev_err(chg->dev, "%s: OTG boost could not be turned off\n", why);
	else
		dev_info(chg->dev, "%s: OTG boost off\n", why);
}

static void chgin_otg_release(void *data)
{
	chgin_otg_stop(data, "unbind");
}

static const struct regulator_desc chgin_otg_reg_desc = {
	.name = "chgin-otg",
	.of_match = of_match_ptr("chgin-otg-regulator"),
	.owner = THIS_MODULE,
	.ops = &chgin_otg_reg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

/*
 * No system sleep while an input is there: the direct charger beside this
 * one runs a software loop (a PPS contract lapses without its requests),
 * and the temperature guard reads the battery every few seconds. Sleep
 * comes back once the cable is out; plugging in wakes the system (CHGIN).
 */
static void charger_update_awake(struct max77759_charger *chg)
{
	int input = charger_input_valid(chg);

	if (input < 0)
		return;
	if (input && !chg->awake) {
		pm_stay_awake(chg->dev);
		chg->awake = true;
	} else if (!input && chg->awake) {
		pm_relax(chg->dev);
		chg->awake = false;
	}
}

static void charger_wake_release(void *data)
{
	struct max77759_charger *chg = data;

	disable_irq_wake(chg->irqs[CHGIN]);
	if (chg->awake)
		pm_relax(chg->dev);
	chg->awake = false;
}

static irqreturn_t irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	if (irq == chg->irqs[CHGIN])
		charger_update_awake(chg);
	if ((irq == chg->irqs[WCIN] || irq == chg->irqs[CHGIN]) &&
	    READ_ONCE(chg->wcin_auto)) {
		__pm_wakeup_event(chg->wcin_ws, 5000);
		mod_delayed_work(system_freezable_wq, &chg->wcin_work, 0);
	}
	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

/*
 * Battery droop. The charger flags a battery current over its BAT_OILO
 * threshold and a system voltage under its SYS_UVLO1/2 thresholds: a load
 * peak the battery cannot carry (cold, old or nearly empty), on the way to a
 * brown-out. Stock's battery current limiter then caps the big CPU clusters,
 * at the frequencies above which the gs201 device tree marks the operating
 * points turbo-mode. So that is what happens here: for DROOP_HOLD_MS after
 * such an interrupt no CPU may use its boost frequencies. The thresholds
 * are the ones the charger has (the bootloader's; they read as stock's).
 */
#define DROOP_HOLD_MS	10000

static void droop_set(struct max77759_charger *chg, bool hold)
{
	struct cpufreq_frequency_table *pos;
	struct cpufreq_policy *policy;
	struct freq_qos_request *req;
	unsigned int cpu;
	s32 limit;

	guard(mutex)(&chg->droop_lock);

	for_each_possible_cpu(cpu) {
		policy = cpufreq_cpu_get(cpu);
		if (!policy)
			continue;
		/* Once per policy */
		if (cpumask_first(policy->related_cpus) != cpu)
			goto put;

		limit = FREQ_QOS_MAX_DEFAULT_VALUE;
		if (hold && policy->freq_table) {
			limit = 0;
			cpufreq_for_each_valid_entry(pos, policy->freq_table)
				if (!(pos->flags & CPUFREQ_BOOST_FREQ))
					limit = max_t(s32, limit, pos->frequency);
			if (!limit)
				limit = FREQ_QOS_MAX_DEFAULT_VALUE;
		}

		req = &chg->droop_reqs[cpu];
		if (freq_qos_request_active(req))
			freq_qos_update_request(req, limit);
		else if (hold)
			freq_qos_add_request(&policy->constraints, req,
					     FREQ_QOS_MAX, limit);
put:
		cpufreq_cpu_put(policy);
	}
}

static void droop_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, droop_work.work);

	droop_set(chg, false);
	dev_info(chg->dev, "battery droop: CPU boost frequencies allowed again\n");
}

static void droop_trigger(struct max77759_charger *chg, const char *what)
{
	/* Quiet while it lasts: the interrupt can repeat many times a second */
	if (!delayed_work_pending(&chg->droop_work))
		dev_warn(chg->dev,
			 "battery droop (%s): no CPU boost frequencies for %u s\n",
			 what, DROOP_HOLD_MS / 1000);
	droop_set(chg, true);
	mod_delayed_work(system_wq, &chg->droop_work,
			 msecs_to_jiffies(DROOP_HOLD_MS));
}

static void droop_remove(void *data)
{
	struct max77759_charger *chg = data;
	unsigned int cpu;

	cancel_delayed_work_sync(&chg->droop_work);
	for_each_possible_cpu(cpu)
		if (freq_qos_request_active(&chg->droop_reqs[cpu]))
			freq_qos_remove_request(&chg->droop_reqs[cpu]);
}

static irqreturn_t droop_irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;
	int i;

	for (i = 0; i < NUM_IRQS; i++)
		if (chg->irqs[i] == irq)
			break;
	droop_trigger(chg, i < NUM_IRQS ? chgr_irqs_str[i] : "?");

	return irq_handler(irq, data);
}

/* Writing anything acts as a droop interrupt would: for testing the response */
static ssize_t droop_test_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	droop_trigger(dev_get_drvdata(dev), "test");

	return count;
}
static DEVICE_ATTR_WO(droop_test);

static int guard_read(int *decic, int *uv, int *ua);

/* An independent temperature check on every sample, including before enable. */
static int wcin_environment(struct max77759_charger *chg, bool charge)
{
	struct thermal_zone_device *zone;
	union power_supply_propval val;
	int ret, skin, batt, uv, ua;

	zone = thermal_zone_get_zone_by_name("virtual-skin-charge");
	if (IS_ERR(zone))
		return PTR_ERR(zone);
	ret = thermal_zone_get_temp(zone, &skin);
	if (ret)
		return ret;
	if (skin < 5000 || skin > 150000)
		return -ERANGE;
	scoped_guard(mutex, &chg->lock) {
		chg->wcin_skin_level = wcin_skin_level(chg->wcin_skin_level, skin);
		if (chg->wcin_auto)
			wcin_update_budget(chg, skin);
		if (!wcin_limit_code(chg))
			return -EBUSY;
	}
	ret = guard_read(&batt, &uv, &ua);
	if (ret)
		return ret;
	if (batt < 100 || batt >= 400)
		return -ERANGE;
	if (charge) {
		struct power_supply *battery;
		int max_ua = 300000;

		scoped_guard(mutex, &chg->lock) {
			if (chg->wcin_charging && chg->wcin_auto) {
				max_ua = WCIN_CC_UA(chg->wcin_cc) + 100000;
				/* The gauge can still report the last conversion after
				 * both PMIC current limits have read back lower.
				 */
				if (chg->wcin_previous_cc && ua > max_ua &&
				    time_before(jiffies, chg->wcin_settle_until))
					max_ua = WCIN_CC_UA(chg->wcin_previous_cc) + 100000;
				else
					chg->wcin_previous_cc = 0;
			}
		}
		/* Preserve the original window for the manual bench trial.
		 * Automatic EPP follows the verified step-charging voltage.
		 */
		if (uv < 3500000 || ua > max_ua ||
		    (chg->cheetah_profile && READ_ONCE(chg->wcin_auto) ?
		     uv >= (int)chg->fv_max_mv * 1000 : uv >= 4150000)) {
			dev_info(chg->dev, "WCIN battery %d uV %d uA, ceiling %d uA\n",
				 uv, ua, max_ua);
			return -ERANGE;
		}
		battery = power_supply_get_by_name(guard_psy);
		if (!battery)
			return -ENODEV;
		ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_CAPACITY, &val);
		power_supply_put(battery);
		if (ret)
			return ret;
		if (val.intval < 0 || val.intval >= READ_ONCE(chg->limit_end))
			return -EBUSY;
	}

	return 0;
}

static int wcin_load_allowed(struct max77759_charger *chg, bool charge)
{
	union power_supply_propval val;
	struct power_supply *rx;
	int ret;

	ret = wcin_environment(chg, charge);
	if (ret)
		return ret;
	rx = power_supply_get_by_name("p9412-wireless");
	if (!rx)
		return -ENODEV;
	ret = power_supply_get_property(rx, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	power_supply_put(rx);
	if (ret)
		return ret;
	if (val.intval < WCIN_TRIAL_UA)
		return -EAGAIN;

	guard(mutex)(&chg->lock);
	if (chg->wcin_auto && chg->wcin_selected) {
		unsigned int ceiling = (min(val.intval, WCIN_EPP_UA) - WCIN_TRIAL_UA) / 93750;

		/* Re-qualify after a transient low VOUT. If it recurs, stay
		 * below the offending load for the rest of this placement.
		 * Hardware faults and loss of contract still require detach.
		 */
		if (!ceiling && chg->wcin_step) {
			if (++chg->wcin_droops > 1)
				chg->wcin_lost_steps = WCIN_EPP_STEPS - chg->wcin_step + 1;
			dev_info(chg->dev, "WCIN droop at step %u, next ceiling %u\n",
				 chg->wcin_step, WCIN_EPP_STEPS - chg->wcin_lost_steps);
		}
		if (ceiling < WCIN_EPP_STEPS && ceiling <= chg->wcin_step) {
			chg->wcin_step = ceiling;
			chg->wcin_ticks = 0;
			chg->wcin_cooling = true;
			chg->wcin_resume_after = jiffies + msecs_to_jiffies(30000);
		}
		if (chg->wcin_cooling && !time_before(jiffies, chg->wcin_resume_after))
			chg->wcin_cooling = false;
		ceiling = min(ceiling, WCIN_EPP_STEPS - chg->wcin_lost_steps);
		if (!chg->wcin_cooling && chg->wcin_charging &&
		    chg->wcin_step < ceiling && ++chg->wcin_ticks >= 5) {
			chg->wcin_ticks = 0;
			chg->wcin_step++;
		}
	}
	return 0;
}

static int wcin_check_input(struct max77759_charger *chg, bool running)
{
	unsigned int ok, details;
	int ret;

	lockdep_assert_held(&chg->lock);
	if (chg->otg_stopped || chg->bypass || chg->therm_level >= THERM_LEVELS ||
	    chg->guard_inhibit || !READ_ONCE(temp_guard) || READ_ONCE(chg->guard_no_reading) ||
	    chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON)
		return -EBUSY;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	if (ok & MAX77759_CHGR_REG_CHG_INT_CHGIN)
		return -EBUSY;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, &details);
	if (ret)
		return ret;
	if (FIELD_GET(WCIN_DTLS_MASK, details) < 2)
		return -ENOLINK;
	if (!running)
		return 0;

	if (!chg->wcin_selected ||
	    chg->mode != (chg->wcin_charging ? MAX77759_CHGR_MODE_CHG_BUCK_ON :
						MAX77759_CHGR_MODE_BUCK_ON) ||
	    !(ok & MAX77759_CHGR_REG_CHG_INT_WCIN))
		return -ENOLINK;
	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_02, &details);
	if (ret)
		return ret;
	if (!(details & WCIN_STS) || (details & MAX77759_CHGR_REG_CHG_DETAILS_02_CHGIN_STS))
		return -ENOLINK;
	return wcin_set_limit(chg);
}

static int wcin_start(struct max77759_charger *chg)
{
	unsigned int value;
	int ret;

	ret = wcin_check_input(chg, false);
	if (ret)
		return ret;
	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &value);
	if (ret)
		return ret;
	value = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, value);
	if (value != MAX77759_CHGR_MODE_OFF && value != MAX77759_CHGR_MODE_BUCK_ON &&
	    value != MAX77759_CHGR_MODE_CHG_BUCK_ON)
		return -EBUSY;
	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_12, &value);
	if (ret)
		return ret;
	if ((value & INPUT_MASK) != INPUT_CHGIN)
		return -EBUSY;
	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_10, &value);
	if (ret)
		return ret;
	chg->saved_wcin_ilim = value & WCIN_ILIM_MASK;

	/* Even a failed write may have reached the PMIC. Always unwind. */
	chg->wcin_selected = true;
	ret = wcin_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (ret)
		return ret;
	ret = wcin_route(chg, true);
	if (ret)
		return ret;
	return wcin_mode(chg, MAX77759_CHGR_MODE_BUCK_ON);
}

/* Start with the buck alone. Check the input FET and live guard limits
 * before connecting the battery. Do not raise the guard's float voltage.
 */
static int wcin_charge_step(struct max77759_charger *chg)
{
	unsigned int cv, cc, mode, target, cap;
	int ret;

	lockdep_assert_held(&chg->lock);
	if (chg->inhibit || chg->limit_hold || chg->user_hold ||
	    READ_ONCE(chg->guard_cc_ua) < WCIN_TRIAL_CC_UA ||
	    chg->base_cc_ua < WCIN_TRIAL_CC_UA)
		return -EBUSY;
	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04, &cv);
	if (ret)
		return ret;
	cv = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM, cv);
	if (chg->wcin_auto && chg->cheetah_profile) {
		/* A cached tier alone cannot authorize an arbitrary CV.
		 * Match exactly what the temperature guard programmed.
		 */
		if (!chg->guard_programmed_fv_mv || cv > 50 ||
		    4000 + cv * 10 != chg->guard_programmed_fv_mv)
			return -ERANGE;
	} else if (cv > 20 || 4000 + cv * 10 > READ_ONCE(chg->guard_fv_mv)) {
		return -ERANGE;
	}

	if (!chg->wcin_charging) {
		chg->wcin_cc = WCIN_TRIAL_CC_CODE;
		chg->wcin_charging = true;
		ret = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_02,
				 MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, WCIN_TRIAL_CC_CODE);
		if (ret)
			return ret;
		return wcin_mode(chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
	}

	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02, &cc);
	if (ret)
		return ret;
	if (FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, cc) != chg->wcin_cc)
		return -EIO;
	ret = regmap_read_bypassed(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &mode);
	if (ret)
		return ret;
	if (FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode) !=
	    MAX77759_CHGR_MODE_CHG_BUCK_ON)
		return -EIO;

	/* Apply the same live battery ceiling as CHGIN before the EPP cap. */
	cap = min(READ_ONCE(chg->guard_cc_ua), chg->base_cc_ua);
	target = WCIN_TRIAL_CC_CODE + chg->wcin_step *
		 (WCIN_EPP_CC_CODE - WCIN_TRIAL_CC_CODE) / WCIN_EPP_STEPS;
	if (wcin_level(chg))
		cap = min(cap, (unsigned int)THERM_MAIN_UA(wcin_level(chg)));
	while (target > WCIN_TRIAL_CC_CODE && WCIN_CC_UA(target) > cap)
		target--;
	if (target == chg->wcin_cc)
		return 0;
	ret = wcin_write(chg, MAX77759_CHGR_REG_CHG_CNFG_02,
			 MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, target);
	if (!ret) {
		if (target < chg->wcin_cc && !chg->wcin_previous_cc) {
			chg->wcin_previous_cc = chg->wcin_cc;
			chg->wcin_settle_until = jiffies + msecs_to_jiffies(1000);
		}
		chg->wcin_cc = target;
	}
	return ret;
}

/* One synchronous trial. The original "1" request stays buck-only. */
static ssize_t wcin_test_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);
	unsigned long deadline;
	bool charge = sysfs_streq(buf, "charge");
	int ret, stop;

	if (!of_machine_is_compatible("google,gs201-cheetah"))
		return -ENODEV;
	if (!charge && !sysfs_streq(buf, "1"))
		return -EINVAL;
	scoped_guard(mutex, &chg->lock) {
		if (chg->wcin_busy || chg->wcin_selected || chg->wcin_auto)
			return -EBUSY;
		chg->wcin_busy = true;
	}

	ret = wcin_load_allowed(chg, charge);
	if (!ret) {
		scoped_guard(mutex, &chg->lock)
			ret = wcin_start(chg);
	}
	deadline = jiffies + msecs_to_jiffies(10000);
	while (!ret && time_before(jiffies, deadline)) {
		if (msleep_interruptible(200)) {
			ret = -EINTR;
			break;
		}
		ret = wcin_load_allowed(chg, charge);
		if (ret)
			break;
		scoped_guard(mutex, &chg->lock) {
			ret = wcin_check_input(chg, true);
			if (!ret && charge)
				ret = wcin_charge_step(chg);
		}
	}

	scoped_guard(mutex, &chg->lock) {
		stop = wcin_stop(chg);
		chg->wcin_busy = false;
	}
	dev_info(dev, "WCIN %s trial: result=%d restore=%d\n",
		 charge ? "charge" : "buck-only", ret, stop);
	if (stop || ret)
		return stop ?: ret;
	return count;
}
static DEVICE_ATTR_WO(wcin_test);

/*
 * WCIN is a separate input, not a TCPM source. Never keep a receiver
 * reference across work items. A station can vanish between any two reads.
 */
static int wcin_request_rx(bool enable)
{
	union power_supply_propval request = { .intval = enable };
	struct power_supply *rx;
	int ret;

	rx = power_supply_get_by_name("p9412-wireless");
	if (!rx)
		return -ENODEV;
	ret = power_supply_set_property(rx, POWER_SUPPLY_PROP_ONLINE, &request);
	power_supply_put(rx);
	return ret;
}

static bool wcin_rx_absent(void)
{
	union power_supply_propval val;
	struct power_supply *rx;
	int ret;

	rx = power_supply_get_by_name("p9412-wireless");
	if (!rx)
		return false;
	ret = power_supply_get_property(rx, POWER_SUPPLY_PROP_PRESENT, &val);
	power_supply_put(rx);
	return !ret && !val.intval;
}

static void wcin_work_item(struct work_struct *work)
{
	struct max77759_charger *chg = container_of(work, struct max77759_charger,
						    wcin_work.work);
	unsigned int delay = 2000;
	bool selected, blocked, notify = false, fault = false, check_ept = false;
	int ret;

	scoped_guard(mutex, &chg->lock) {
		if (!chg->wcin_auto || chg->otg_stopped)
			return;
		selected = chg->wcin_selected;
		blocked = chg->wcin_blocked;
		ret = wcin_check_input(chg, selected);
	}

	if (blocked) {
		/* Do not acknowledge another fault or cycle the load on a
		 * stationary pad. Require both the PMIC and receiver to detach.
		 */
		bool absent = ret == -ENOLINK && wcin_rx_absent();

		guard(mutex)(&chg->lock);
		if (chg->wcin_selected) {
			wcin_stop(chg);
			delay = 200;
		} else if (!absent) {
			chg->wcin_absent = 0;
		} else if (++chg->wcin_absent >= 2) {
			chg->wcin_blocked = false;
			chg->wcin_absent = 0;
			notify = true;
		} else {
			delay = 300;
		}
		goto out;
	}

	if (ret) {
		if (selected)
			goto stop;
		scoped_guard(mutex, &chg->lock)
			chg->wcin_samples = 0;
		goto out;
	}

	__pm_wakeup_event(chg->wcin_ws, 5000);
	delay = 200;
	if (!selected) {
		/* Let VOUT settle before the one-shot calibration. */
		scoped_guard(mutex, &chg->lock) {
			if (chg->inhibit || !READ_ONCE(chg->guard_cc_ua)) {
				delay = 2000;
				goto out;
			}
			if (++chg->wcin_samples < 6)
				goto out;
		}
		ret = wcin_environment(chg, true);
		if (ret) {
			delay = 2000;
			goto out;
		}
		ret = wcin_request_rx(true);
		if (ret == -EAGAIN || ret == -ENODEV) {
			/* Negotiation incomplete or driver not yet available. */
			delay = 1000;
			goto out;
		}
		if (ret) {
			fault = true;
			goto stop;
		}
	}

	ret = wcin_load_allowed(chg, true);
	if (ret)
		goto stop;

	scoped_guard(mutex, &chg->lock) {
		/* Recheck after the unlocked receiver / gauge transactions.
		 * TCPM, the guard or an explicit disable may have won the race.
		 */
		if (!chg->wcin_auto || chg->otg_stopped)
			return;
		if (chg->wcin_selected != selected) {
			chg->wcin_samples = 0;
			goto out;
		}
		if (chg->inhibit) {
			ret = -EBUSY;
		} else if (!selected) {
			ret = wcin_start(chg);
			notify = !ret;
		} else {
			ret = wcin_check_input(chg, true);
			if (!ret) {
				notify = !chg->wcin_charging;
				ret = wcin_charge_step(chg);
			}
		}
	}
	if (!ret)
		goto out;

stop:
	scoped_guard(mutex, &chg->lock) {
		if (!chg->wcin_auto)
			return;
		chg->wcin_samples = 0;
		chg->wcin_absent = 0;
		/* USB priority and a policy hold are reversible without moving
		 * the phone. Electrical faults require a fresh placement.
		 */
		chg->wcin_blocked = fault || ret != -EBUSY;
		if (wcin_stop(chg))
			chg->wcin_blocked = true;
		check_ept = chg->wcin_blocked && !chg->wcin_selected;
		dev_info(chg->dev, "WCIN stopped: %d, blocked=%d\n", ret, chg->wcin_blocked);
	}
	if (check_ept)
		wcin_request_rx(false);
	delay = 300;
	notify = true;
out:
	if (notify) {
		power_supply_changed(chg->psy);
		sysfs_notify(&chg->dev->kobj, NULL, "wcin_state");
	}
	if (READ_ONCE(chg->wcin_auto))
		queue_delayed_work(system_freezable_wq, &chg->wcin_work,
				   msecs_to_jiffies(delay));
}

static ssize_t wcin_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);

	guard(mutex)(&chg->lock);
	return sysfs_emit(buf, "%s\n", chg->wcin_blocked ? "blocked" :
			  chg->wcin_charging ? "charging" :
			  chg->wcin_selected ? "buck" :
			  chg->wcin_auto ? "waiting" : "off");
}
static DEVICE_ATTR_RO(wcin_state);

static ssize_t wcin_input_limit_ua_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);

	guard(mutex)(&chg->lock);
	return sysfs_emit(buf, "%u\n", chg->wcin_ilim ?
			  125000U + (chg->wcin_ilim - 3) * 31250U : 0);
}
static DEVICE_ATTR_RO(wcin_input_limit_ua);

static ssize_t wcin_auto_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(chg->wcin_auto));
}

static ssize_t wcin_auto_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);
	bool enable;
	int ret;

	if (!of_machine_is_compatible("google,gs201-cheetah"))
		return -ENODEV;
	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&chg->lock);
	if (chg->wcin_busy || chg->otg_stopped)
		return -EBUSY;
	if (enable && !chg->wcin_irq_wake) {
		ret = enable_irq_wake(chg->irqs[WCIN]);
		if (!ret)
			chg->wcin_irq_wake = true;
		else
			dev_warn(dev, "WCIN cannot wake the system: %d\n", ret);
	}
	chg->wcin_samples = 0;
	if (!enable) {
		ret = wcin_stop(chg);
		if (ret) {
			chg->wcin_blocked = true;
			return ret;
		}
		WRITE_ONCE(chg->wcin_auto, false);
		if (chg->wcin_irq_wake && !disable_irq_wake(chg->irqs[WCIN]))
			chg->wcin_irq_wake = false;
	} else {
		WRITE_ONCE(chg->wcin_auto, true);
		mod_delayed_work(system_freezable_wq, &chg->wcin_work, 0);
	}
	return count;
}
static DEVICE_ATTR_RW(wcin_auto);

static void wcin_cleanup(void *data)
{
	struct max77759_charger *chg = data;

	WRITE_ONCE(chg->wcin_auto, false);
	cancel_delayed_work_sync(&chg->wcin_work);
	scoped_guard(mutex, &chg->lock)
		wcin_stop(chg);
	wakeup_source_unregister(chg->wcin_ws);
}

static void wcin_wake_release(void *data)
{
	struct max77759_charger *chg = data;

	if (chg->wcin_irq_wake)
		disable_irq_wake(chg->irqs[WCIN]);
}

static struct attribute *max77759_charger_attrs[] = {
	&dev_attr_droop_test.attr,
	&dev_attr_wcin_test.attr,
	&dev_attr_wcin_state.attr,
	&dev_attr_wcin_input_limit_ua.attr,
	&dev_attr_wcin_auto.attr,
	NULL
};
ATTRIBUTE_GROUPS(max77759_charger);

static int max77759_init_irqhandler(struct max77759_charger *chg)
{
	struct device *dev = chg->dev;
	irq_handler_t thread_fn;
	char *name;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(chgr_irqs_str); i++) {
		ret = platform_get_irq_byname(to_platform_device(dev),
					      chgr_irqs_str[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "Failed to get irq resource for %s\n",
					     chgr_irqs_str[i]);

		chg->irqs[i] = ret;
		name = devm_kasprintf(dev, GFP_KERNEL, "%s:%s", dev_name(dev),
				      chgr_irqs_str[i]);
		if (!name)
			return dev_err_probe(dev, -ENOMEM,
					     "Failed to allocate space for irqname: %s\n",
					     chgr_irqs_str[i]);

		if (i == BAT_OILO || i == SYS_UVLO1 || i == SYS_UVLO2)
			thread_fn = droop_irq_handler;
		else
			thread_fn = irq_handler;

		ret = devm_request_threaded_irq(dev, chg->irqs[i], NULL,
						thread_fn, 0, name, chg);
		if (ret)
			return ret;
	}

	return 0;
}

static int max77759_charger_init(struct max77759_charger *chg)
{
	struct power_supply_battery_info *info;
	u32 regval, fast_chg_curr, fv;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &regval);
	if (ret)
		return ret;

	chg->mode = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, regval);
	ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (ret)
		return ret;

	if (power_supply_get_battery_info(chg->psy, &info)) {
		fv = CHG_FV_DEFAULT_MV;
		fast_chg_curr = CHG_CC_DEFAULT_UA;
	} else {
		fv = info->constant_charge_voltage_max_uv / 1000;
		fast_chg_curr = info->constant_charge_current_max_ua;
		if (info->charge_full_design_uah > 0)
			chg->design_uah = info->charge_full_design_uah;
		/* Recognize the original Cheetah DT, including bootloader DTBs.
		 * Never reinterpret a different battery's explicit maximum.
		 */
		chg->cheetah_profile = of_machine_is_compatible("google,gs201-cheetah") &&
			chg->design_uah == 4926000 && fv == 4450 && fast_chg_curr == 1466730;
	}
	chg->fv_max_mv = fv;
	chg->cc_max_ua = fast_chg_curr;
	chg->base_cc_ua = fast_chg_curr;

	ret = set_fast_charge_current_limit(chg, fast_chg_curr);
	if (ret)
		return ret;

	ret = set_float_voltage_limit(chg, fv);
	if (ret)
		return ret;

	ret = unlock_prot_regs(chg, true);
	if (ret)
		return ret;

	/* Disable wireless charging input */
	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_12,
				 MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL, 0);
	if (ret)
		goto relock;

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_18,
				 MAX77759_CHGR_REG_CHG_CNFG_18_WDTEN, 0);
	if (ret)
		goto relock;

	/*
	 * Disable the fast-charge safety timer. At a low input limit a full
	 * charge outlasts it, and the charger then stops in a timer fault
	 * with the cable still in, until it is replugged or reset.
	 */
	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_01,
				 MAX77759_CHGR_REG_CHG_CNFG_01_FCHGTIME, 0);
	if (ret)
		goto relock;

	return unlock_prot_regs(chg, false);

relock:
	(void)unlock_prot_regs(chg, false);
	return ret;
}

static void psy_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, psy_work.work);
	union power_supply_propval current_limit, online;
	int ret;

	ret = power_supply_get_property(chg->tcpm_psy,
					POWER_SUPPLY_PROP_CURRENT_MAX,
					&current_limit);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get CURRENT_MAX psy property, ret=%d\n",
			ret);
		goto err;
	}

	ret = power_supply_get_property(chg->tcpm_psy, POWER_SUPPLY_PROP_ONLINE,
					&online);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get ONLINE psy property, ret=%d\n",
			ret);
		goto err;
	}

	/*
	 * A source with Type-C default power (or a TCPC that cannot tell)
	 * reports no current limit; charge at the configured default then.
	 */
	if (online.intval && !current_limit.intval)
		current_limit.intval = default_ilim_ua;

	if (online.intval && current_limit.intval) {
		ret = set_input_current_limit(chg, current_limit.intval);
		if (ret) {
			dev_err(chg->dev,
				"Unable to set current limit, ret=%d\n", ret);
			goto err;
		}

		charger_set_input_mode(chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
	} else {
		charger_set_input_mode(chg, MAX77759_CHGR_MODE_OFF);
	}

	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt)
			dev_dbg(chg->dev,
				"chg psy_work succeeded after %u tries\n",
				chg->psy_work_retry_cnt);
		chg->psy_work_retry_cnt = 0;
	}

	return;

err:
	charger_set_input_mode(chg, MAX77759_CHGR_MODE_OFF);
	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt >= MAX_NUM_RETRIES) {
			dev_err(chg->dev, "chg psy work failed, giving up\n");
			return;
		}

		++chg->psy_work_retry_cnt;
		dev_dbg(chg->dev, "Retrying %u/%u chg psy_work\n",
			chg->psy_work_retry_cnt, MAX_NUM_RETRIES);
		queue_delayed_work(system_freezable_wq, &chg->psy_work,
				   msecs_to_jiffies(PSY_WORK_RETRY_DELAY_MS));
	}
}

static int psy_changed(struct notifier_block *nb, unsigned long evt, void *data)
{
	struct max77759_charger *chg = container_of(nb, struct max77759_charger,
						    nb);
	static const char *psy_name = "tcpm-source";
	struct power_supply *psy = data;

	/*
	 * A guard waiting for its first reading takes it as soon as the
	 * battery has one, rather than at its next retry.
	 */
	if (evt == PSY_EVENT_PROP_CHANGED && READ_ONCE(chg->guard_no_reading) &&
	    !strcmp(psy->desc->name, guard_psy))
		mod_delayed_work(system_freezable_wq, &chg->guard_work, 0);

	if (evt == PSY_EVENT_PROP_CHANGED && READ_ONCE(chg->wcin_auto) &&
	    !strcmp(psy->desc->name, "p9412-wireless"))
		mod_delayed_work(system_freezable_wq, &chg->wcin_work, 0);

	if (!strnstr(psy->desc->name, psy_name, strlen(psy_name)) ||
	    evt != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_OK;

	chg->tcpm_psy = psy;
	scoped_guard(mutex, &chg->retry_lock)
		chg->psy_work_retry_cnt = 0;

	queue_delayed_work(system_freezable_wq, &chg->psy_work, 0);

	return NOTIFY_OK;
}

static void max_tcpci_unregister_psy_notifier(void *nb)
{
	power_supply_unreg_notifier(nb);
}

/*
 * Without a Type-C port controller nothing ever reports a source, so start
 * charging at the default input current limit right away, as the
 * bootloader left it (CHG_BUCK_ON).
 */
static int max77759_charger_start_default(struct max77759_charger *chg)
{
	int ret;

	ret = set_input_current_limit(chg, default_ilim_ua);
	if (ret)
		return ret;

	return charger_set_mode(chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
}

/*
 * On unbind, leave charging on instead of in whatever state we had. The
 * OTG boost is off by now (chgin_otg_release()); a boost that would not
 * turn off gets another try here.
 */
static void max77759_charger_leave_charging(void *data)
{
	struct max77759_charger *chg = data;

	scoped_guard(mutex, &chg->lock) {
		if (wcin_stop(chg))
			return;
		if (chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON)
			return;
	}

	charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	charger_set_mode(chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
}

static int guard_classify(int decic)
{
	int i;

	if (decic < guard_temp_decic[0] || decic >= guard_temp_decic[GUARD_NBANDS])
		return -1;
	for (i = 0; i < GUARD_NBANDS - 1; i++)
		if (decic < guard_temp_decic[i + 1])
			break;
	return i;
}

/* Charging allowed in a band, for comparing how restrictive two bands are */
static unsigned int guard_band_score(int band)
{
	return band < 0 ? 0 : guard_cc_pct[band][0];
}

/*
 * Move to a more restrictive band at once; to a less restrictive one only
 * when the temperature is GUARD_HYST_DECIC inside it on both sides.
 */
static int guard_next_band(int cur, int decic)
{
	int band = guard_classify(decic);

	/* First reading (cur -2): take it as it is */
	if (cur < -1 || band == cur ||
	    guard_band_score(band) < guard_band_score(cur))
		return band;
	if (guard_classify(decic - GUARD_HYST_DECIC) == band &&
	    guard_classify(decic + GUARD_HYST_DECIC) == band)
		return band;
	return cur;
}

/* Highest tier of a band that may charge at all */
static int guard_top_tier(int band)
{
	int t;

	for (t = GUARD_NTIERS - 1; t > 0; t--)
		if (guard_cc_pct[band][t])
			break;
	return t;
}

static int guard_read(int *decic, int *uv, int *ua)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name(guard_psy);
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	if (!ret) {
		*decic = val.intval;
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
						&val);
		*uv = val.intval;
	}
	if (!ret) {
		/* Positive while charging (max17042_battery) */
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_NOW,
						&val);
		*ua = val.intval;
	}
	power_supply_put(psy);

	return ret;
}

/* The guard's current (and whether it allows charging), under the thermal cap */
static void guard_set_limits(struct max77759_charger *chg, u32 cc_ua,
			     bool inhibit)
{
	guard(mutex)(&chg->lock);

	chg->base_cc_ua = cc_ua;
	chg->guard_inhibit = inhibit;
	charger_apply_limits(chg);
}

/*
 * Is the charger that feeds the battery holding it at its float voltage
 * (tapering), rather than at its current limit? Stock switches tiers and
 * compensates the float only in taper: under its current, the battery may
 * take less than a tier allows for other reasons (an input limit, the
 * system's load on a direct charger), which isn't the end of the tier.
 */
static bool guard_tapering(struct max77759_charger *chg)
{
	union power_supply_propval val;
	struct power_supply *psy;
	bool bypass;
	u32 dtls;
	int ret;

	scoped_guard(mutex, &chg->lock)
		bypass = chg->bypass;

	if (bypass) {
		psy = power_supply_get_by_name(guard_dc_psy);
		if (!psy)
			return false;
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CHARGE_TYPE,
						&val);
		power_supply_put(psy);
		return !ret && val.intval == POWER_SUPPLY_CHARGE_TYPE_ADAPTIVE;
	}

	if (regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &dtls))
		return false;
	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, dtls)) {
	case MAX77759_CHGR_CHG_DTLS_CV:
	case MAX77759_CHGR_CHG_DTLS_TO:
	case MAX77759_CHGR_CHG_DTLS_DONE:
		return true;
	default:
		return false;
	}
}

/*
 * IR-drop compensation, as stock's msc_logic_irdrop() does: the charger
 * regulates its float at its own battery sense, the gauge reads the cell
 * behind the sense resistor and the contacts (~60 mOhm: 30 mV at 0.5 A), so
 * the cell tapers under the tier's voltage. While the main charger charges at
 * a tier's voltage, raise its float a step once the gauge has read more than
 * GUARD_COMP_UTV_UV under the tier for GUARD_COMP_DEBOUNCE readings in taper; lower
 * it a step as soon as the gauge reads over the tier, and hold off raising
 * for a while. Never more than 2 % over the tier (and the chip stops at
 * 4.5 V). Anything else (another tier or band, not charging, a direct
 * charger feeding the battery, a hold) drops it: the cell voltage is what
 * the tier limits, the float over it only makes up for the drop.
 */
static u32 guard_comp(struct max77759_charger *chg, bool keep, bool taper,
		      u32 fv, int uv, int ua, unsigned int *next_ms)
{
	u32 cap = min(fv * GUARD_COMP_DPCT / 1000, GUARD_COMP_HW_MAX_MV) - fv;
	u32 comp = chg->guard_comp_mv;
	bool main_charging;

	scoped_guard(mutex, &chg->lock)
		main_charging = chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON &&
				!chg->bypass && !chg->limit_hold &&
				!chg->user_hold;

	if (!keep || !main_charging || ua < GUARD_CHARGING_UA ||
	    uv < (int)fv * 1000 - GUARD_CV_RANGE_UV) {
		comp = 0;
		chg->guard_comp_cnt = 0;
	} else if (uv > (int)fv * 1000) {
		comp = comp > GUARD_COMP_STEP_MV ? comp - GUARD_COMP_STEP_MV : 0;
		chg->guard_comp_cnt = -GUARD_COMP_HOLD;
		*next_ms = GUARD_COMP_MS;
	} else {
		if (chg->guard_comp_cnt < 0)
			chg->guard_comp_cnt++;
		else if (!taper || uv >= (int)fv * 1000 - GUARD_COMP_UTV_UV)
			chg->guard_comp_cnt = 0;
		else if (++chg->guard_comp_cnt >= GUARD_COMP_DEBOUNCE) {
			comp += GUARD_COMP_STEP_MV;
			chg->guard_comp_cnt = 0;
		}
		*next_ms = GUARD_COMP_MS;
	}
	comp = min(comp, cap);

	if (comp != chg->guard_comp_mv)
		dev_info(chg->dev, "battery %d mV, %d mA: float %u + %u mV for the IR drop\n",
			 uv / 1000, ua / 1000, fv, comp);
	chg->guard_comp_mv = comp;
	return comp;
}

/* Back to the limits from the battery description, charging allowed */
static void guard_release(struct max77759_charger *chg)
{
	chg->guard_comp_mv = 0;
	chg->guard_comp_cnt = 0;
	guard_set_limits(chg, chg->cc_max_ua, false);
	set_float_voltage_limit(chg, chg->fv_max_mv);
	chg->guard_active = false;
	chg->guard_band = -2;
	WRITE_ONCE(chg->guard_cc_ua, 0);
	WRITE_ONCE(chg->guard_fv_top_mv, 0);
	dev_info(chg->dev, "temperature guard off\n");
}

/*
 * The charge thresholds, checked with the guard: hold at the end threshold,
 * charge again at the start one (5 % under the end if it isn't lower).
 */
static void limit_update(struct max77759_charger *chg)
{
	union power_supply_propval val;
	struct power_supply *psy;
	unsigned int end = READ_ONCE(chg->limit_end);
	unsigned int start = READ_ONCE(chg->limit_start);
	bool hold = chg->limit_hold;
	int ret;

	if (end >= 100) {
		hold = false;
	} else {
		psy = power_supply_get_by_name(guard_psy);
		if (!psy)
			return;
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY,
						&val);
		power_supply_put(psy);
		if (ret)
			return;
		if (start >= end)
			start = end > 5 ? end - 5 : 0;
		if (val.intval >= end)
			hold = true;
		else if (val.intval <= start)
			hold = false;
	}

	scoped_guard(mutex, &chg->lock) {
		if (hold == chg->limit_hold)
			return;
		chg->limit_hold = hold;
		charger_apply_limits(chg);
	}
	dev_info(chg->dev, "charge limit: %s\n",
		 hold ? "holding at the end threshold" : "charging");
	power_supply_changed(chg->psy);
}

/* The Cheetah DT used the lowest 10-46 C tier before the profile
 * existed. With a valid gauge sample the profile sets the battery limit.
 * Keep the direct charger's vote independent of the main buck's range.
 */
static u32 guard_main_current(struct max77759_charger *chg, u32 profile_ua)
{
	u32 ceiling = chg->cheetah_profile ? THERM_MAIN_UA(0) : chg->cc_max_ua;

	return min(profile_ua, ceiling);
}

static void guard_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, guard_work.work);
	int decic = 0, uv = 0, ua = 0, band, tier, top, ret;
	unsigned int next_ms = GUARD_PERIOD_MS;
	bool read_ok, taper = false;
	u32 fv, cc;

	limit_update(chg);

	if (!temp_guard) {
		WRITE_ONCE(chg->guard_no_reading, false);
		if (chg->guard_active)
			guard_release(chg);
		goto out;
	}

	if (!chg->guard_active) {
		chg->guard_active = true;
		chg->guard_band = -2;
		dev_info(chg->dev, "temperature guard on (%s)\n", guard_psy);
	}

	/*
	 * No reading, no charging. A missing reading is usually the gauge
	 * still starting (it answers once its model load is done), so look
	 * again soon instead of a guard period later.
	 */
	read_ok = !guard_read(&decic, &uv, &ua);
	WRITE_ONCE(chg->guard_no_reading, !read_ok);
	if (!read_ok)
		next_ms = GUARD_RETRY_MS;
	band = read_ok ? guard_next_band(chg->guard_band, decic) : -1;

	if (band < 0) {
		if (chg->guard_band != -1 && !read_ok)
			dev_warn(chg->dev, "no reading from %s: charging inhibited\n",
				 guard_psy);
		else if (chg->guard_band != -1)
			dev_info(chg->dev, "battery %s%d.%d C: charging inhibited\n",
				 decic < 0 ? "-" : "", abs(decic) / 10,
				 abs(decic) % 10);
		chg->guard_band = -1;
		WRITE_ONCE(chg->guard_cc_ua, 0);
		guard_set_limits(chg, chg->base_cc_ua, true);
		if (chg->guard_comp_mv) {
			chg->guard_comp_mv = 0;
			chg->guard_comp_cnt = 0;
			set_float_voltage_limit(chg, READ_ONCE(chg->guard_fv_mv) ?:
						chg->fv_max_mv);
		}
		goto out;
	}

	top = guard_top_tier(band);
	tier = chg->guard_tier;
	if (band != chg->guard_band || ua < GUARD_CHARGING_UA) {
		/* New band, or not charging: the tier of the voltage */
		tier = 0;
		while (tier < top && uv >= guard_cv_mv[tier] * 1000)
			tier++;
		chg->guard_switch_cnt = 0;
	} else if (tier < top &&
		   uv >= guard_cv_mv[tier] * 1000 - GUARD_CV_RANGE_UV) {
		/* Tapering at the tier's voltage: next tier once under its current */
		u32 next_ua = div_u64((u64)chg->design_uah *
				      guard_cc_pct[band][tier + 1], 100);

		taper = guard_tapering(chg);
		if (!taper || ua > next_ua)
			chg->guard_switch_cnt = 0;
		else if (++chg->guard_switch_cnt >= GUARD_SWITCH_CNT) {
			tier++;
			chg->guard_switch_cnt = 0;
		}
		next_ms = GUARD_TAPER_MS;
	}
	tier = min(tier, top);

	fv = min(guard_cv_mv[tier], chg->fv_max_mv);
	WRITE_ONCE(chg->guard_fv_top_mv, min(guard_cv_mv[top], chg->fv_max_mv));
	cc = div_u64((u64)chg->design_uah * guard_cc_pct[band][tier], 100);
	WRITE_ONCE(chg->guard_fv_mv, fv);
	WRITE_ONCE(chg->guard_cc_ua, cc);
	cc = guard_main_current(chg, cc);

	if (band != chg->guard_band || tier != chg->guard_tier)
		dev_info(chg->dev,
			 "battery %s%d.%d C, %d mV, %d mA: band %d-%d C, float %u mV, charge %u uA\n",
			 decic < 0 ? "-" : "", abs(decic) / 10, abs(decic) % 10,
			 uv / 1000, ua / 1000,
			 guard_temp_decic[band] / 10, guard_temp_decic[band + 1] / 10,
			 fv, cc);

	/* The direct charger follows guard_fv_mv: the tier, uncompensated */
	if (tier == top && band == chg->guard_band)
		taper = guard_tapering(chg);
	fv += guard_comp(chg, band == chg->guard_band && tier == chg->guard_tier,
			 taper, fv, uv, ua, &next_ms);
	scoped_guard(mutex, &chg->lock) {
		ret = set_float_voltage_limit(chg, fv);
		chg->guard_programmed_fv_mv = ret ? 0 : fv;
	}
	if (ret) {
		WRITE_ONCE(chg->guard_cc_ua, 0);
		guard_set_limits(chg, chg->cc_max_ua, true);
		next_ms = GUARD_RETRY_MS;
		goto out;
	}
	guard_set_limits(chg, cc, false);
	if ((cc > chg->cc_max_ua && READ_ONCE(chg->awake)) ||
	    READ_ONCE(chg->wcin_charging))
		next_ms = min(next_ms, 5000U);
	chg->guard_band = band;
	chg->guard_tier = tier;
out:
	queue_delayed_work(system_freezable_wq, &chg->guard_work, msecs_to_jiffies(next_ms));
}

static void max77759_charger_log_state(struct max77759_charger *chg,
				       const char *when)
{
	int fv = get_float_voltage(chg);
	int cc = get_fast_charge_current(chg);
	int ilim = get_input_current_limit(chg);
	u32 cnfg_00 = 0;

	regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &cnfg_00);
	dev_info(chg->dev,
		 "%s: mode %#lx, float voltage %d mV, fast charge %d uA, input limit %d uA\n",
		 when, FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, cnfg_00),
		 fv, cc, ilim);
}

static int max77759_charger_probe(struct platform_device *pdev)
{
	struct regulator_config chgin_otg_reg_cfg = { };
	struct power_supply_config psy_cfg = { };
	struct device *dev = &pdev->dev;
	struct max77759_charger *chg;
	int ret;

	device_set_of_node_from_dev(dev, dev->parent);
	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	platform_set_drvdata(pdev, chg);
	chg->dev = dev;
	chg->regmap = dev_get_regmap(dev->parent, "charger");
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "Missing regmap\n");

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize lock\n");

	ret = devm_mutex_init(dev, &chg->retry_lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize retry_lock\n");

	/* The charge limit from the module parameters, before the registration */
	chg->limit_start = min(charge_start_threshold, 100U);
	chg->limit_end = min(charge_end_threshold, 100U);

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = chg;
	chg->psy = devm_power_supply_register(dev, &max77759_charger_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "Failed to register psy\n");

	if (default_ilim_ua > CHG_DEFAULT_ILIM_MAX_UA) {
		dev_warn(dev, "default_ilim_ua %u too high, using %u\n",
			 default_ilim_ua, CHG_DEFAULT_ILIM_MAX_UA);
		default_ilim_ua = CHG_DEFAULT_ILIM_MAX_UA;
	}

	max77759_charger_log_state(chg, "found");

	ret = max77759_charger_init(chg);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize max77759 charger\n");

	if (default_ilim_ua) {
		ret = devm_add_action_or_reset(dev,
					       max77759_charger_leave_charging,
					       chg);
		if (ret)
			return ret;

		ret = max77759_charger_start_default(chg);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Failed to start charging\n");
	}

	chgin_otg_reg_cfg.dev = dev;
	chgin_otg_reg_cfg.driver_data = chg;
	chgin_otg_reg_cfg.of_node = dev_of_node(dev);
	chg->chgin_otg_rdev = devm_regulator_register(dev, &chgin_otg_reg_desc,
						      &chgin_otg_reg_cfg);
	if (IS_ERR(chg->chgin_otg_rdev))
		return dev_err_probe(dev, PTR_ERR(chg->chgin_otg_rdev),
				     "Failed to register chgin otg regulator\n");

	/* Released before the regulator: the boost is off when it goes */
	ret = devm_add_action_or_reset(dev, chgin_otg_release, chg);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &chg->psy_work, psy_work_item);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize psy work\n");

	/*
	 * Before the notifier, which can kick the guard work: devm then
	 * unregisters the notifier before it cancels the work.
	 */
	chg->guard_band = -2;
	ret = devm_delayed_work_autocancel(dev, &chg->guard_work, guard_work_item);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize guard work\n");

	chg->nb.notifier_call = psy_changed;
	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Unable to register psy notifier\n");

	ret = devm_add_action_or_reset(dev, max_tcpci_unregister_psy_notifier,
				       &chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to add devm action to unregister psy notifier\n");

	chg->droop_reqs = devm_kcalloc(dev, num_possible_cpus(),
				       sizeof(*chg->droop_reqs), GFP_KERNEL);
	if (!chg->droop_reqs)
		return -ENOMEM;
	ret = devm_mutex_init(dev, &chg->droop_lock);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&chg->droop_work, droop_work_item);
	ret = devm_add_action_or_reset(dev, droop_remove, chg);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&chg->wcin_work, wcin_work_item);
	chg->wcin_ws = wakeup_source_register(dev, "max77759-wcin");
	if (!chg->wcin_ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, wcin_cleanup, chg);
	if (ret)
		return ret;
	ret = max77759_init_irqhandler(chg);
	if (ret)
		return ret;
	/* Plugging in wakes the system (if the interrupt parent can) */
	ret = devm_add_action_or_reset(dev, wcin_wake_release, chg);
	if (ret)
		return ret;
	ret = enable_irq_wake(chg->irqs[CHGIN]);
	if (ret) {
		dev_info(dev, "CHGIN cannot wake the system: %d\n", ret);
	} else {
		ret = devm_add_action_or_reset(dev, charger_wake_release, chg);
		if (ret)
			return ret;
	}
	charger_update_awake(chg);

	/*
	 * The thermal limit, as a cooling device of the PMIC's node (this
	 * device's, see above): a thermal zone's cooling map can point at it.
	 * Charging works without one.
	 */
	if (of_property_present(dev->of_node, "#cooling-cells")) {
		struct thermal_cooling_device *cdev;

		cdev = devm_thermal_of_cooling_device_register(dev, 0,
							       "max77759-charger",
							       chg,
							       &therm_cdev_ops);
		if (IS_ERR(cdev))
			dev_warn(dev, "no cooling device: %pe\n", cdev);
	}

	/* 4926 mAh: the battery in our device tree, if it doesn't say */
	if (!chg->design_uah)
		chg->design_uah = 4926000;
	queue_delayed_work(system_freezable_wq, &chg->guard_work, 0);

	max77759_charger_log_state(chg, "probed");

	return 0;
}

/*
 * A direct PM request can bypass wakeup_count. Do not lose temperature
 * monitoring with charging enabled, or while another converter owns CHGIN.
 * The only wired test case is a deliberate user hold with hardware in
 * buck-only mode. The normal charger wakeup source stays active.
 */
static int max77759_charger_suspend(struct device *dev)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);
	unsigned int mode;
	int ret;

	guard(mutex)(&chg->lock);
	if (chg->wcin_busy || chg->wcin_selected || chg->bypass ||
	    chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON)
		return -EBUSY;

	ret = charger_input_valid(chg);
	if (ret <= 0)
		return ret;
	if (!chg->user_hold || !chg->inhibit)
		return -EBUSY;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &mode);
	if (ret)
		return ret;
	if (FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode) != MAX77759_CHGR_MODE_BUCK_ON)
		return -EBUSY;
	return 0;
}

static int max77759_charger_resume(struct device *dev)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);

	/* Re-evaluate the gauge after the bus is back, even after a short sleep. */
	mod_delayed_work(system_freezable_wq, &chg->guard_work, 0);
	if (READ_ONCE(chg->wcin_auto))
		mod_delayed_work(system_freezable_wq, &chg->wcin_work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77759_charger_pm, max77759_charger_suspend,
			       max77759_charger_resume);

static void max77759_charger_shutdown(struct platform_device *pdev)
{
	struct max77759_charger *chg = platform_get_drvdata(pdev);

	if (chg)
		chgin_otg_stop(chg, "shutdown");
}

static const struct platform_device_id max77759_charger_id[] = {
	{ .name = "max77759-charger" },
	{ }
};
MODULE_DEVICE_TABLE(platform, max77759_charger_id);

static struct platform_driver max77759_charger_driver = {
	.driver = {
		.name = "max77759-charger",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.dev_groups = max77759_charger_groups,
		.pm = pm_sleep_ptr(&max77759_charger_pm),
	},
	.probe = max77759_charger_probe,
	.shutdown = max77759_charger_shutdown,
	.id_table = max77759_charger_id,
};
module_platform_driver(max77759_charger_driver);

MODULE_AUTHOR("Amit Sunil Dhamne <amitsd@google.com>");
MODULE_DESCRIPTION("Maxim MAX77759 charger driver");
MODULE_LICENSE("GPL");
