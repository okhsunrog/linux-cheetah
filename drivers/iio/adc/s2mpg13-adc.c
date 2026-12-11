// SPDX-License-Identifier: GPL-2.0-only
/*
 * NTC thermistor ADC of the Samsung S2MPG13 PMIC
 *
 * The S2MPG13 sub-PMIC paired with Google's gs201 SoC measures eight NTC
 * thermistor inputs in its power meter block, which is reached through the
 * ACPM firmware like the rest of the PMIC. The NTC engine samples every
 * enabled channel in turn and keeps a low-pass filtered 12-bit code per
 * channel; the code falls as the thermistor warms. On the Pixel 7 boards
 * the inputs are the board's skin, USB port, display, wireless coil,
 * battery and GNSS oscillator thermistors.
 *
 * This driver only reports the raw codes. The conversion to a temperature
 * depends on the thermistor and its pull-up, so it belongs to the board's
 * device tree (generic-adc-thermal with a lookup table).
 *
 * The register layout and the start-up are those of Google's GPL
 * s2mpg13_spmic_thermal driver (kernel/google-modules/soc/gs): the sample
 * rate, then any over-temperature fault threshold, then the channel
 * enables, written between two restarts of the NTC engine through the
 * MT_TRIM block, and the meter enable again at the end. A channel reads 0
 * until the engine has sampled it once; that takes up to one round at the
 * slowest rate, 6.4 s.
 *
 * Each channel also has an 8-bit over-temperature fault threshold (the
 * code's upper eight bits). Google programs it from a zone's "hot" trip,
 * named backup-shutdown-hw in the stock device tree: the PMIC's own
 * shutdown, below the software one. Only the thresholds the device tree
 * gives here are written, as the stock phone writes only the one of the
 * thermistor with such a trip; the others keep what the bootloader left.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/iio/iio.h>
#include <linux/jiffies.h>
#include <linux/mfd/samsung/s2mpg13.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define S2MPG13_ADC_ALL_CHANNELS	GENMASK(S2MPG13_NTC_NUM - 1, 0)
#define S2MPG13_ADC_CODE_MAX		GENMASK(11, 0)

/* Between the writes of the start-up sequence, as Google's driver waits */
#define S2MPG13_ADC_STEP_MIN_US		100
#define S2MPG13_ADC_STEP_MAX_US		10000
#define S2MPG13_ADC_SETTLE_MS		50

/*
 * A channel still at 0 this long after the start-up has no reading: one
 * round at 0.15625 Hz is 6.4 s; Google's driver waits up to 64 s.
 */
#define S2MPG13_ADC_FIRST_SAMPLE_MS	20000

struct s2mpg13_adc {
	struct device *dev;
	struct regmap *meter;
	struct regmap *mt_trim;
	unsigned long started;		/* jiffies at the end of the start-up */
};

#define S2MPG13_ADC_CHANNEL(_ch) {					\
	.type = IIO_VOLTAGE,						\
	.indexed = 1,							\
	.channel = (_ch),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.datasheet_name = "NTC" #_ch,					\
}

static const struct iio_chan_spec s2mpg13_adc_channels[] = {
	S2MPG13_ADC_CHANNEL(0),
	S2MPG13_ADC_CHANNEL(1),
	S2MPG13_ADC_CHANNEL(2),
	S2MPG13_ADC_CHANNEL(3),
	S2MPG13_ADC_CHANNEL(4),
	S2MPG13_ADC_CHANNEL(5),
	S2MPG13_ADC_CHANNEL(6),
	S2MPG13_ADC_CHANNEL(7),
};

static int s2mpg13_adc_read_code(struct s2mpg13_adc *adc, unsigned int ch,
				 int *code)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(adc->meter,
			       S2MPG13_METER_LPF_DATA_NTC0_1 + 2 * ch, buf,
			       sizeof(buf));
	if (ret)
		return ret;

	*code = buf[0] | (buf[1] & 0x0f) << 8;

	/* Not sampled yet: the thermal core asks again soon on -EAGAIN */
	if (!*code)
		return time_before(jiffies, adc->started +
				   msecs_to_jiffies(S2MPG13_ADC_FIRST_SAMPLE_MS)) ?
			-EAGAIN : -ENODATA;

	return 0;
}

static int s2mpg13_adc_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct s2mpg13_adc *adc = iio_priv(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	ret = s2mpg13_adc_read_code(adc, chan->channel, val);
	if (ret)
		return ret;

	return IIO_VAL_INT;
}

static const struct iio_info s2mpg13_adc_info = {
	.read_raw = s2mpg13_adc_read_raw,
};

static void s2mpg13_adc_step_delay(void)
{
	usleep_range(S2MPG13_ADC_STEP_MIN_US, S2MPG13_ADC_STEP_MAX_US);
}

/*
 * Google's sequence for a change of the channel enables (b/200582715):
 * the NTC engine is restarted through MT_TRIM before the enables are
 * cleared and again before they are written. Writing them stops the power
 * meter, so it is enabled again at the end (b/228112807).
 */
static int s2mpg13_adc_set_channels(struct s2mpg13_adc *adc, u8 mask)
{
	int ret;

	ret = regmap_write(adc->mt_trim, S2MPG13_MT_TRIM_COMMON2, 0);
	if (ret)
		goto err;
	s2mpg13_adc_step_delay();
	ret = regmap_write(adc->mt_trim, S2MPG13_MT_TRIM_COMMON2,
			   S2MPG13_MT_TRIM_COMMON2_NTC);
	if (ret)
		goto err;
	s2mpg13_adc_step_delay();
	ret = regmap_write(adc->meter, S2MPG13_METER_CTRL3, 0);
	if (ret)
		goto err;
	s2mpg13_adc_step_delay();
	ret = regmap_write(adc->mt_trim, S2MPG13_MT_TRIM_COMMON2, 0);
	if (ret)
		goto err;
	s2mpg13_adc_step_delay();
	ret = regmap_write(adc->mt_trim, S2MPG13_MT_TRIM_COMMON2,
			   S2MPG13_MT_TRIM_COMMON2_NTC);
	if (ret)
		goto err;
	s2mpg13_adc_step_delay();
	ret = regmap_write(adc->meter, S2MPG13_METER_CTRL3, mask);
	if (ret)
		goto err;
	msleep(S2MPG13_ADC_SETTLE_MS);

	ret = regmap_update_bits(adc->meter, S2MPG13_METER_CTRL1,
				 S2MPG13_METER_CTRL1_METER_EN,
				 S2MPG13_METER_CTRL1_METER_EN);
	if (ret)
		dev_warn(adc->dev, "power meter not enabled again: %d\n", ret);

	return 0;

err:
	regmap_write(adc->meter, S2MPG13_METER_CTRL3, 0);
	return ret;
}

/* Pairs of <channel code>: the 12-bit code of each over-temperature fault */
static int s2mpg13_adc_set_faults(struct s2mpg13_adc *adc)
{
	static const char prop[] = "samsung,ot-fault-codes";
	u32 pairs[2 * S2MPG13_NTC_NUM];
	int n, i, ret;

	n = device_property_count_u32(adc->dev, prop);
	if (n == -EINVAL)
		return 0;
	if (n <= 0 || n % 2 || n > ARRAY_SIZE(pairs))
		return dev_err_probe(adc->dev, -EINVAL, "bad %s\n", prop);

	ret = device_property_read_u32_array(adc->dev, prop, pairs, n);
	if (ret)
		return ret;

	for (i = 0; i < n; i += 2) {
		u32 ch = pairs[i], code = pairs[i + 1];

		if (ch >= S2MPG13_NTC_NUM || code > S2MPG13_ADC_CODE_MAX)
			return dev_err_probe(adc->dev, -EINVAL,
					     "bad %s entry <%u %u>\n", prop,
					     ch, code);

		ret = regmap_write(adc->meter, S2MPG13_METER_NTC_OT_FAULT0 + ch,
				   code >> 4);
		if (ret)
			return ret;

		dev_info(adc->dev, "NTC%u over-temperature fault at code %#x\n",
			 ch, code);
	}

	return 0;
}

/* As Google's driver does on removal */
static void s2mpg13_adc_stop(void *data)
{
	struct s2mpg13_adc *adc = data;

	s2mpg13_adc_set_channels(adc, 0);
}

static int s2mpg13_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct s2mpg13_adc *adc;
	int ret;

	/* Only for a board that describes the thermistors */
	if (!dev->of_node)
		return -ENODEV;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	adc->dev = dev;

	adc->meter = dev_get_regmap(dev->parent, "meter");
	if (!adc->meter)
		return dev_err_probe(dev, -ENODEV, "no meter regmap\n");
	adc->mt_trim = dev_get_regmap(dev->parent, "mt_trim");
	if (!adc->mt_trim)
		return dev_err_probe(dev, -ENODEV, "no MT_TRIM regmap\n");

	ret = regmap_update_bits(adc->meter, S2MPG13_METER_CTRL1,
				 S2MPG13_METER_CTRL1_NTC_SAMP,
				 FIELD_PREP(S2MPG13_METER_CTRL1_NTC_SAMP,
					    S2MPG13_NTC_SAMP_0P15625HZ));
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the sample rate\n");

	ret = s2mpg13_adc_set_faults(adc);
	if (ret)
		return ret;

	ret = s2mpg13_adc_set_channels(adc, S2MPG13_ADC_ALL_CHANNELS);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable the NTC channels\n");
	adc->started = jiffies;

	ret = devm_add_action_or_reset(dev, s2mpg13_adc_stop, adc);
	if (ret)
		return ret;

	indio_dev->name = "s2mpg13-adc";
	indio_dev->info = &s2mpg13_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = s2mpg13_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(s2mpg13_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id s2mpg13_adc_of_match[] = {
	{ .compatible = "samsung,s2mpg13-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpg13_adc_of_match);

static const struct platform_device_id s2mpg13_adc_id[] = {
	{ .name = "s2mpg13-adc" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpg13_adc_id);

static struct platform_driver s2mpg13_adc_driver = {
	.driver = {
		.name = "s2mpg13-adc",
		.of_match_table = s2mpg13_adc_of_match,
	},
	.probe = s2mpg13_adc_probe,
	.id_table = s2mpg13_adc_id,
};
module_platform_driver(s2mpg13_adc_driver);

MODULE_DESCRIPTION("Samsung S2MPG13 NTC thermistor ADC");
MODULE_LICENSE("GPL");
