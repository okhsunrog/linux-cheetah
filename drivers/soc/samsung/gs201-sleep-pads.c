// SPDX-License-Identifier: GPL-2.0-only
/* GS201 GPIO state must be restored before TOP_OUT releases retention. */
#include <linux/bitfield.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/gs201-pinctrl.h>

#include "gs201-sleep.h"

enum gs201_pinctrl {
	PERIC0,
	PERIC1,
	HSI1,
	HSI2,
	HSI2_UFS,
};

static const struct {
	const char *path;
	const char *bank;
} pins[] = {
	[PERIC0]   = { "/soc@0/pinctrl@10840000", "gpp0" },
	[PERIC1]   = { "/soc@0/pinctrl@10c40000", "gpp20" },
	[HSI1]     = { "/soc@0/pinctrl@11840000", "gph0" },
	[HSI2]     = { "/soc@0/pinctrl@14440000", "gph2" },
	[HSI2_UFS] = { "/soc@0/pinctrl@14460000", "gph3" },
};

static void put_pin_device(void *data)
{
	put_device(data);
}

int gs201_pads_init(struct gs201_sleep *s)
{
	unsigned int i;

	BUILD_BUG_ON(ARRAY_SIZE(pins) != ARRAY_SIZE(s->pins));
	for (i = 0; i < ARRAY_SIZE(pins); i++) {
		struct device_node *np __free(device_node) = of_find_node_by_path(pins[i].path);
		struct platform_device *pdev;
		int ret;

		/* HSI1 has no active modem client in the Cheetah test configuration. */
		if (i == HSI1 && np && !of_device_is_available(np))
			continue;
		if (!np || !of_device_is_available(np))
			return -ENODEV;
		pdev = of_find_device_by_node(np);
		if (!pdev)
			return -ENODEV;
		s->pins[i] = &pdev->dev;
		ret = devm_add_action_or_reset(s->dev, put_pin_device, s->pins[i]);
		if (ret)
			return ret;
	}
	return 0;
}

int gs201_pads_check(struct gs201_sleep *s)
{
	struct gs201_pin_state state;
	unsigned int i;
	int ret;

	s->pads_ready = false;
	for (i = 0; i < ARRAY_SIZE(pins); i++) {
		if (!s->pins[i])
			continue;
		gs201_mark(s, 0x300 + i);
		ret = gs201_pinctrl_saved(s->pins[i], pins[i].bank, &state);
		if (ret)
			return ret;
		if (i == PERIC0) {
			/* gpp0-1 is the active-high, switched UFS VCC supply. */
			s->vcc_off = FIELD_GET(GENMASK(7, 4), state.func) == 1 &&
				     !(state.data & BIT(1));
		}
		if (i == HSI2 && (state.data & BIT(4))) {
			/* Keep BCM4389 powered but in reset until PCIe is restored. */
			if (FIELD_GET(GENMASK(19, 16), state.func) != 1 ||
			    FIELD_GET(GENMASK(3, 0), state.func) != 1 ||
			    (state.data & BIT(0)) ||
			    FIELD_GET(GENMASK(9, 8), state.con_pdn) != 3 ||
			    FIELD_GET(GENMASK(1, 0), state.con_pdn) != 3)
				return -EBUSY;
			s->wifi_retained = true;
		}
		if (i == HSI2_UFS) {
			/* gph3-0/1 carry REFCLK and RST_N. Both retain their mux. */
			s->ufs_mux = state.func & 0xff;
			s->ufs_pdn = state.con_pdn & 0xf;
			if (s->ufs_mux != 0x22 || s->ufs_pdn != 0xf || (state.pud_pdn & 0xf))
				return -EINVAL;
		}
	}
	if (!s->vcc_off)
		return -EBUSY;
	s->pads_ready = true;
	return 0;
}

int gs201_pads_restore(struct gs201_sleep *s)
{
	unsigned int i;
	int ret;

	if (!s->pads_ready)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(pins); i++) {
		if (!s->pins[i])
			continue;
		gs201_mark(s, 0x310 + i);
		ret = gs201_pinctrl_restore(s->pins[i]);
		if (ret)
			return ret;
	}
	s->pads_ready = false;
	return 0;
}
