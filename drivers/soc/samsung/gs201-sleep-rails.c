// SPDX-License-Identifier: GPL-2.0-only
/* Cheetah retention supplies. Only a scoped transition between two ON modes. */
#include <linux/bitfield.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/mfd/samsung/s2mpg13.h>
#include "gs201-sleep.h"

#define ACPM_PMIC_IPC		2
#define ACPM_PM_BANK		1
#define S2MPG13_CHANNEL		1
#define OP_MODE			GENMASK(7, 6)
#define FOLLOW_MIF		2
#define KEEP_ON			3

/*
 * CP4A gs201-pmic.dtsi sets these rails to SEC_OPMODE_ON. The bootloader
 * can instead leave them following PWREN_MIF. Keep the memory, AoC and
 * LDO inputs supplied even if MIF powers down. No voltage selection or
 * general BUCK write access is needed.
 */
static const u8 rail_ctrl[] = {
	S2MPG13_PMIC_B3S_CTRL,
	S2MPG13_PMIC_B4S_CTRL,
	S2MPG13_PMIC_B7S_CTRL,
	S2MPG13_PMIC_B9S_CTRL,
};

static int read_ctrl(struct acpm_handle *acpm, int i, u8 *value)
{
	return acpm->ops->pmic.read_reg(acpm, ACPM_PMIC_IPC, ACPM_PM_BANK,
					rail_ctrl[i], S2MPG13_CHANNEL, value);
}

static int set_mode(struct acpm_handle *acpm, int i, u8 from, u8 to)
{
	u8 val;
	int ret;

	ret = read_ctrl(acpm, i, &val);
	if (ret || !((val ^ to) & OP_MODE))
		return ret;
	if ((val ^ from) & OP_MODE)
		return -ESTALE;

	/*
	 * Only bit 6 changes. Firmware can adjust other control bits across
	 * the transition, so preserve them and compare the mode only.
	 */
	ret = acpm->ops->pmic.update_reg(acpm, ACPM_PMIC_IPC, ACPM_PM_BANK,
					  rail_ctrl[i], S2MPG13_CHANNEL, to & BIT(6), BIT(6));
	if (ret)
		return ret;
	ret = read_ctrl(acpm, i, &val);
	if (ret)
		return ret;
	return (val ^ to) & OP_MODE ? -EIO : 0;
}

/* IPC may sleep. Always run outside the IRQ-off syscore section. */
int gs201_rails_prepare(struct gs201_sleep *s, bool change)
{
	struct gs201_rails *r = &s->rails;
	int i, ret;

	BUILD_BUG_ON(ARRAY_SIZE(rail_ctrl) != ARRAY_SIZE(r->ctrl));
	for (i = 0; i < ARRAY_SIZE(rail_ctrl); i++) {
		ret = read_ctrl(s->acpm, i, &r->ctrl[i]);
		if (ret)
			return ret;
		if (FIELD_GET(OP_MODE, r->ctrl[i]) < FOLLOW_MIF)
			return -EINVAL;
	}
	if (!change)
		return 0;

	for (i = 0; i < ARRAY_SIZE(rail_ctrl); i++) {
		if (FIELD_GET(OP_MODE, r->ctrl[i]) == KEEP_ON)
			continue;

		/* Even a failed command might have reached the PMIC. */
		r->attempted |= BIT(i);
		ret = set_mode(s->acpm, i, r->ctrl[i], r->ctrl[i] | BIT(6));
		if (ret)
			return ret;
		r->verified |= BIT(i);
	}
	return 0;
}

int gs201_rails_finish(struct gs201_sleep *s)
{
	struct gs201_rails *r = &s->rails;
	int i, ret, rc = 0;

	for (i = ARRAY_SIZE(rail_ctrl) - 1; i >= 0; i--) {
		if (!(r->attempted & BIT(i)))
			continue;

		ret = set_mode(s->acpm, i, r->ctrl[i] | BIT(6), r->ctrl[i]);
		if (!ret)
			r->restored |= BIT(i);
		else if (!rc)
			rc = ret;
	}
	return rc;
}
