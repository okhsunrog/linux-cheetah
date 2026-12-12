// SPDX-License-Identifier: GPL-2.0-only
/*
 * Virtual thermal sensor: a temperature computed from other thermal zones.
 *
 * Phones estimate the temperature of their case (skin) from board
 * thermistors that each sit next to something warmer or cooler than the
 * case: Android's thermal HAL combines them (Pixel 7 Pro's
 * thermal_info_config.json: VIRTUAL-SKIN is the MAXIMUM of four
 * WEIGHTED_AVG pairs with offsets). This driver does that in the kernel and
 * registers the result as an ordinary thermal sensor, so a thermal zone
 * with trips and cooling maps can throttle on it without any userspace.
 *
 *	skin_gnss_disp: thermal-virtual-gnss-disp {
 *		compatible = "thermal-virtual-sensor";
 *		#thermal-sensor-cells = <0>;
 *		thermal-zones-in = <&gnss_tcxo_tz>, <&disp_tz>;
 *		aggregation = "weighted-sum";		// or "maximum"
 *		coefficients = <580 420>;		// per mille, signed
 *		offset-millicelsius = <(-450)>;		// optional
 *	};
 *
 * The inputs are thermal zone nodes (under /thermal-zones), found by name
 * once registered; a virtual sensor's own zone can be the input of another
 * one. No cycles. Nothing holds the input zones: unbind a virtual sensor
 * before the driver of one of its inputs.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

enum thermal_virtual_op {
	THERMAL_VIRTUAL_WEIGHTED_SUM,
	THERMAL_VIRTUAL_MAXIMUM,
};

struct thermal_virtual {
	enum thermal_virtual_op op;
	int offset;			/* millicelsius */
	int count;
	struct thermal_zone_device **in;
	s32 *coefficients;		/* per mille, for the weighted sum */
};

static int thermal_virtual_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct thermal_virtual *tv = thermal_zone_device_priv(tz);
	int i, t, ret, highest = INT_MIN;
	s64 sum = 0;

	for (i = 0; i < tv->count; i++) {
		ret = thermal_zone_get_temp(tv->in[i], &t);
		if (ret)
			return ret;	/* never a made-up cool reading */
		if (tv->op == THERMAL_VIRTUAL_MAXIMUM)
			highest = max(highest, t);
		else
			sum += (s64)t * tv->coefficients[i];
	}

	if (tv->op == THERMAL_VIRTUAL_MAXIMUM)
		*temp = highest + tv->offset;
	else
		*temp = (int)div_s64(sum, 1000) + tv->offset;
	return 0;
}

static const struct thermal_zone_device_ops thermal_virtual_ops = {
	.get_temp = thermal_virtual_get_temp,
};

static int thermal_virtual_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct thermal_zone_device *tz;
	struct thermal_virtual *tv;
	const char *op = "weighted-sum";
	int i, ret;

	tv = devm_kzalloc(dev, sizeof(*tv), GFP_KERNEL);
	if (!tv)
		return -ENOMEM;

	tv->count = of_count_phandle_with_args(np, "thermal-zones-in", NULL);
	if (tv->count <= 0)
		return dev_err_probe(dev, -EINVAL, "no thermal-zones-in\n");

	of_property_read_string(np, "aggregation", &op);
	if (!strcmp(op, "weighted-sum"))
		tv->op = THERMAL_VIRTUAL_WEIGHTED_SUM;
	else if (!strcmp(op, "maximum"))
		tv->op = THERMAL_VIRTUAL_MAXIMUM;
	else
		return dev_err_probe(dev, -EINVAL, "unknown aggregation %s\n", op);

	if (tv->op == THERMAL_VIRTUAL_WEIGHTED_SUM) {
		tv->coefficients = devm_kcalloc(dev, tv->count,
						sizeof(*tv->coefficients),
						GFP_KERNEL);
		if (!tv->coefficients)
			return -ENOMEM;
		ret = of_property_read_u32_array(np, "coefficients",
						 (u32 *)tv->coefficients,
						 tv->count);
		if (ret)
			return dev_err_probe(dev, ret,
					     "need one coefficient per input\n");
	}
	of_property_read_s32(np, "offset-millicelsius", &tv->offset);

	tv->in = devm_kcalloc(dev, tv->count, sizeof(*tv->in), GFP_KERNEL);
	if (!tv->in)
		return -ENOMEM;

	for (i = 0; i < tv->count; i++) {
		struct device_node *zone __free(device_node) =
			of_parse_phandle(np, "thermal-zones-in", i);

		if (!zone)
			return dev_err_probe(dev, -EINVAL, "bad thermal-zones-in %d\n", i);

		/* A zone's type is its node name (thermal_of) */
		tz = thermal_zone_get_zone_by_name(zone->name);
		if (IS_ERR(tz))
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "waiting for thermal zone %s\n",
					     zone->name);

		/*
		 * No device link: a zone is a class device with no driver, and
		 * a managed link to it warns when this driver binds. The
		 * inputs' providers (generic-adc-thermal, this driver) aren't
		 * unloaded while the phone runs; unbind this one first if they
		 * ever are.
		 */
		tv->in[i] = tz;
	}

	tz = devm_thermal_of_zone_register(dev, 0, tv, &thermal_virtual_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz), "registering its zone\n");

	dev_info(dev, "%s of %d zones\n", op, tv->count);
	return 0;
}

static const struct of_device_id thermal_virtual_of_match[] = {
	{ .compatible = "thermal-virtual-sensor" },
	{ }
};
MODULE_DEVICE_TABLE(of, thermal_virtual_of_match);

static struct platform_driver thermal_virtual_driver = {
	.probe = thermal_virtual_probe,
	.driver = {
		.name = "thermal-virtual",
		.of_match_table = thermal_virtual_of_match,
	},
};
module_platform_driver(thermal_virtual_driver);

MODULE_DESCRIPTION("Thermal sensor computed from other thermal zones");
MODULE_LICENSE("GPL");
