// SPDX-License-Identifier: GPL-2.0-only
/*
 * Renesas P9412 receiver diagnostics and EPP calibration. Register layout and units from
 * Google's pantah p9221_charger.h and p9221_chip.c.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/machine.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/power_supply.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>

#define P9412_CHIP_ID		0x00
#define P9412_EXPECTED_ID	0x9412
#define P9412_VRECT		0x40
#define P9412_MODE		0x4c
#define P9412_MODE_BPP		0x01
#define P9412_MODE_EPP		0x02
#define P9412_MODE_PROP		0x03
#define P9412_EPP_NEG_POWER	0x89
#define P9412_PROP_CUR_POWER	0xc6

/* Big-endian address, little-endian data. Never send a register payload. */
static int p9412_read(struct i2c_client *client, u16 reg, u8 *buf, u16 len)
{
	__be16 addr = cpu_to_be16(reg);
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .len = sizeof(addr), .buf = (u8 *)&addr },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int p9412_snapshot_show(struct seq_file *s, void *unused)
{
	struct i2c_client *client = s->private;
	u8 data[8], mode, end_mode, power;
	u16 id;
	int ret;

	ret = p9412_read(client, P9412_CHIP_ID, data, 2);
	if (ret)
		return ret;

	id = get_unaligned_le16(data);
	seq_printf(s, "chip_id=0x%04x\n", id);
	if (id != P9412_EXPECTED_ID)
		return 0;

	ret = p9412_read(client, P9412_MODE, &mode, 1);
	if (ret)
		return ret;

	seq_printf(s, "mode=0x%02x\n", mode);
	if (mode != P9412_MODE_BPP && mode != P9412_MODE_EPP && mode != P9412_MODE_PROP)
		return 0;

	/* Four consecutive 16-bit ADC readings, starting at VRECT. */
	ret = p9412_read(client, P9412_VRECT, data, sizeof(data));
	if (ret)
		return ret;

	if (mode != P9412_MODE_BPP) {
		u16 reg = mode == P9412_MODE_EPP ? P9412_EPP_NEG_POWER : P9412_PROP_CUR_POWER;

		ret = p9412_read(client, reg, &power, 1);
		if (ret)
			return ret;
	}

	/* Avoid attributing a sample taken during negotiation to the wrong profile. */
	ret = p9412_read(client, P9412_MODE, &end_mode, 1);
	if (ret)
		return ret;
	if (mode != end_mode)
		return -EAGAIN;

	seq_printf(s, "vrect_mv=%u\n", get_unaligned_le16(data));
	seq_printf(s, "vout_mv=%u\n", get_unaligned_le16(data + 2));
	seq_printf(s, "iout_ma=%u\n", get_unaligned_le16(data + 4));
	seq_printf(s, "die_temp_c=%u\n", get_unaligned_le16(data + 6));
	if (mode != P9412_MODE_BPP)
		seq_printf(s, "negotiated_mw=%u\n", power * 500);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(p9412_snapshot);
/*
 * Bring-up on cheetah only. We have observed this EPP operating point on
 * the MDY-10-EP. Reject the initial 5 W contract and the interval where
 * negotiation has finished but the rectifier is still coming up.
 */
#define P9412_STATUS		0x34
#define P9412_RX_FAULTS		GENMASK(4, 2) /* OVV, OVC, OVT */
#define P9412_STARTUP_OVC	1
#define P9412_OVC		BIT(3)
#define P9412_INT_ENABLE	0x38
#define P9412_INT_CLEAR		0x3a
#define P9412_CMD		0x4e
#define P9412_CLEAR_IRQ		BIT(5)
#define P9412_VOUT_SET		0x6c
#define P9412_FOD		0x70

/* Stock cheetah CP4A p9412@3c/fod_epp, also logged by Android at probe. */
static const u8 cheetah_fod_epp[] = {
	0xad, 0x54, 0x83, 0x7a, 0x89, 0x44, 0x87, 0x46,
	0x8a, 0x33, 0x8d, 0x17, 0x32, 0x11, 0x01, 0x50,
};

static int p9412_check_epp(struct i2c_client *client, bool preparing, int *limit_ua)
{
	u8 data[8], mode, power;
	unsigned int mv, ma, temp, status, irq;
	int ret;

	if (!of_machine_is_compatible("google,gs201-cheetah") || client->addr != 0x3c)
		return -ENODEV;

	ret = p9412_read(client, P9412_CHIP_ID, data, 2);
	if (ret)
		return ret;
	if (get_unaligned_le16(data) != P9412_EXPECTED_ID)
		return -ENODEV;

	ret = p9412_read(client, P9412_MODE, &mode, 1);
	if (ret)
		return ret;
	if (mode != P9412_MODE_EPP) {
		dev_info_ratelimited(&client->dev, "EPP unavailable: mode=%#x\n", mode);
		return -EAGAIN;
	}

	ret = p9412_read(client, P9412_EPP_NEG_POWER, &power, 1);
	if (ret)
		return ret;
	if (power != 20) { /* 500 mW units */
		dev_info_ratelimited(&client->dev, "EPP contract: %u mW\n", power * 500);
		return -EAGAIN;
	}

	ret = p9412_read(client, P9412_VOUT_SET, data, 2);
	if (ret)
		return ret;
	if (get_unaligned_le16(data) <= 550) { /* Google uses BPP FOD through 5.5 V */
		dev_info_ratelimited(&client->dev, "EPP setpoint: %u mV\n",
				     get_unaligned_le16(data) * 10);
		return -EAGAIN;
	}

	ret = p9412_read(client, P9412_VRECT, data, sizeof(data));
	if (ret)
		return ret;
	mv = get_unaligned_le16(data + 2);
	ma = get_unaligned_le16(data + 4);
	temp = get_unaligned_le16(data + 6);
	if (mv < 9000 || mv > 10500 || ma > (limit_ua ? 1050 : 400) || !temp || temp == 0xffff) {
		dev_warn_ratelimited(&client->dev, "EPP range: %u mV %u mA %u C\n",
				     mv, ma, temp);
		return -ERANGE;
	}

	ret = p9412_read(client, P9412_STATUS, data, 4);
	if (ret)
		return ret;
	status = get_unaligned_le16(data);
	irq = get_unaligned_le16(data + 2);
	if ((status | irq) & P9412_RX_FAULTS) {
		dev_warn_ratelimited(&client->dev, "EPP fault: status=%#06x irq=%#06x\n",
				     status, irq);
		/* Only the explicit pre-load step may acknowledge an old OVC. */
		if (preparing && ma < 100 && !(status & P9412_RX_FAULTS) &&
		    (irq & P9412_RX_FAULTS) == P9412_OVC)
			return P9412_STARTUP_OVC;
		return -EIO;
	}

	ret = p9412_read(client, P9412_MODE, &mode, 1);
	if (ret)
		return ret;
	if (mode != P9412_MODE_EPP) {
		dev_info_ratelimited(&client->dev, "EPP mode changed to %#x\n", mode);
		return -EAGAIN;
	}
	/* As on pantah, use the 10 W contract for ICL. Die temperature
	 * is telemetry. Hardware OVT above and the skin and battery
	 * controllers in the charger own thermal protection.
	 */
	if (limit_ua) {
		if (mv < 9600)
			dev_info_ratelimited(&client->dev, "EPP droop: %u mV %u mA\n", mv, ma);
		*limit_ua = mv < 9600 ? 250000 : 1000000;
	}
	return 0;
}

static int p9412_command_idle(struct i2c_client *client)
{
	u8 data[2];
	int ret;

	ret = p9412_read(client, P9412_CMD, data, sizeof(data));
	if (ret)
		return ret;
	return get_unaligned_le16(data) ? -EBUSY : 0;
}

/* The MDY-10-EP can leave OVC latched during startup. Never mask it or
 * retry a recurring fault. Require five clean observations before FOD.
 */
static int p9412_ack_startup_ovc(struct i2c_client *client)
{
	const u8 mask[] = { 0, P9412_INT_CLEAR, P9412_OVC, 0 };
	const u8 ack[] = { 0, P9412_CMD, P9412_CLEAR_IRQ, 0 };
	int i, ret;

	ret = p9412_command_idle(client);
	if (ret)
		return ret;
	ret = i2c_master_send(client, mask, sizeof(mask));
	if (ret != sizeof(mask))
		return ret < 0 ? ret : -EIO;
	ret = p9412_command_idle(client);
	if (ret)
		return ret;
	ret = i2c_master_send(client, ack, sizeof(ack));
	if (ret != sizeof(ack))
		return ret < 0 ? ret : -EIO;
	for (i = 0; i < 5; i++) {
		msleep(100);
		ret = p9412_check_epp(client, false, NULL);
		if (ret)
			return ret;
	}
	return 0;
}

static int p9412_verify_fod(struct i2c_client *client)
{
	u8 data[sizeof(cheetah_fod_epp)];
	int ret;

	ret = p9412_read(client, P9412_FOD, data, sizeof(data));
	if (ret)
		return ret;
	return memcmp(data, cheetah_fod_epp, sizeof(data)) ? -ENODATA : 0;
}

static DEFINE_MUTEX(p9412_cmd_lock);

/* Called only after the load has been disconnected. Never clear a
 * latched fault. Match pantah's EPT reason and bounded repeat count.
 */
static int p9412_end_fault(struct i2c_client *client)
{
	const u8 send[] = { 0, P9412_CMD, BIT(3), 0 };
	u8 reason[] = { 0, 0x3f, 0 };
	u8 data[4];
	unsigned int faults;
	int i, ret;

	if (!of_machine_is_compatible("google,gs201-cheetah") || client->addr != 0x3c)
		return -ENODEV;

	guard(mutex)(&p9412_cmd_lock);
	for (i = 0; i < 3; i++) {
		if (i)
			msleep(500);
		ret = p9412_read(client, P9412_CHIP_ID, data, 2);
		if (ret || get_unaligned_le16(data) != P9412_EXPECTED_ID)
			return ret ?: -ENODEV;
		ret = p9412_read(client, P9412_STATUS, data, sizeof(data));
		if (ret)
			return ret;
		faults = get_unaligned_le16(data) | get_unaligned_le16(data + 2);
		if (faults & BIT(4))
			reason[2] = 4; /* overvoltage */
		else if (faults & BIT(2))
			reason[2] = 3; /* overtemperature */
		else
			return 0;
		ret = p9412_command_idle(client);
		if (ret)
			return ret;
		ret = i2c_master_send(client, reason, sizeof(reason));
		if (ret != sizeof(reason))
			return ret < 0 ? ret : -EIO;
		ret = p9412_command_idle(client);
		if (ret)
			return ret;
		ret = i2c_master_send(client, send, sizeof(send));
		if (ret != sizeof(send))
			return ret < 0 ? ret : -EIO;
	}
	return 0;
}

struct p9412_events {
	struct i2c_client *client;
	struct power_supply *psy;
	struct gpio_desc *enable;
	struct notifier_block source_nb;
	struct delayed_work source_work;
	bool wired;
	int irq;
	bool armed;
	bool failed;
};

/* Leave faults latched for the selector. A failed transfer or a stuck
 * level must not spin the IRQ thread or hide an unavailable receiver.
 */
static irqreturn_t p9412_irq_thread(int irq, void *data)
{
	struct p9412_events *events = data;
	struct i2c_client *client = events->client;
	const u8 ack[] = { 0, P9412_CMD, P9412_CLEAR_IRQ, 0 };
	u8 mask[] = { 0, P9412_INT_CLEAR, 0, 0 };
	u8 state[4];
	unsigned int pending;
	int ret;

	scoped_guard(mutex, &p9412_cmd_lock) {
		ret = p9412_read(client, P9412_STATUS, state, sizeof(state));
		if (!ret) {
			pending = get_unaligned_le16(state + 2);
			if (!pending || ((pending | get_unaligned_le16(state)) & P9412_RX_FAULTS))
				ret = -EIO;
			else
				put_unaligned_le16(pending, mask + 2);
		}
		if (!ret)
			ret = p9412_command_idle(client);
		if (!ret && i2c_master_send(client, mask, sizeof(mask)) != sizeof(mask))
			ret = -EIO;
		if (!ret)
			ret = p9412_command_idle(client);
		if (!ret && i2c_master_send(client, ack, sizeof(ack)) != sizeof(ack))
			ret = -EIO;
		if (!ret) {
			usleep_range(5000, 6000);
			return IRQ_HANDLED;
		}

		disable_irq_nosync(irq);
		events->armed = false;
		WRITE_ONCE(events->failed, true);
	}
	power_supply_changed(events->psy);
	return IRQ_HANDLED;
}

/* The firmware DT on early Cheetah ports has the bank but no receiver.
 * The legacy client is instantiated by userspace on USI15.
 */
static int p9412_irq_number(struct i2c_client *client)
{
	struct of_phandle_args spec = {
		.args_count = 2,
		.args = { 5, IRQ_TYPE_LEVEL_LOW },
	};
	u32 base;
	int irq;

	if (client->irq || client->dev.of_node)
		return client->irq;
	if (!of_machine_is_compatible("google,gs201-cheetah") ||
	    client->addr != 0x3c || !client->adapter->dev.of_node ||
	    of_property_read_u32(client->adapter->dev.of_node, "reg", &base) ||
	    base != 0x10da0000)
		return 0;
	spec.np = of_find_node_by_name(NULL, "gpa9-gpio-bank");
	if (!spec.np)
		return 0;
	irq = irq_create_of_mapping(&spec);
	of_node_put(spec.np);
	return irq;
}

/* Preserve other enabled events. The receiver resets on field loss. */
static int p9412_enable_faults(struct i2c_client *client)
{
	u8 msg[] = { 0, P9412_INT_ENABLE, 0, 0 };
	int ret;

	ret = p9412_read(client, P9412_INT_ENABLE, msg + 2, 2);
	if (ret || (msg[2] & P9412_RX_FAULTS) == P9412_RX_FAULTS)
		return ret;
	msg[2] |= P9412_RX_FAULTS;
	ret = i2c_master_send(client, msg, sizeof(msg));
	if (ret != sizeof(msg))
		return ret < 0 ? ret : -EIO;
	ret = p9412_read(client, P9412_INT_ENABLE, msg + 2, 2);
	if (ret)
		return ret;
	return (msg[2] & P9412_RX_FAULTS) == P9412_RX_FAULTS ? 0 : -EIO;
}

/* Only a pre-load request can change the calibration. */
static int p9412_prepare_epp(struct i2c_client *client)
{
	struct p9412_events *events = i2c_get_clientdata(client);
	u8 msg[2 + sizeof(cheetah_fod_epp)];
	int ret;

	guard(mutex)(&p9412_cmd_lock);
	if (events->wired)
		return -EAGAIN;
	ret = p9412_check_epp(client, true, NULL);
	if (ret == P9412_STARTUP_OVC)
		ret = p9412_ack_startup_ovc(client);
	if (ret)
		return ret;
	ret = p9412_verify_fod(client);
	if (ret == -ENODATA) {
		put_unaligned_be16(P9412_FOD, msg);
		memcpy(msg + 2, cheetah_fod_epp, sizeof(cheetah_fod_epp));
		ret = i2c_master_send(client, msg, sizeof(msg));
		if (ret != sizeof(msg))
			return ret < 0 ? ret : -EIO;
		ret = p9412_verify_fod(client);
	}
	if (ret)
		return ret;
	ret = p9412_enable_faults(client);
	if (ret)
		return ret;
	ret = p9412_check_epp(client, false, NULL);
	if (!ret && events->irq > 0 && !events->armed) {
		WRITE_ONCE(events->failed, false);
		events->armed = true;
		enable_irq(events->irq);
	}
	return ret;
}

static ssize_t prepare_epp_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	ret = p9412_prepare_epp(to_i2c_client(dev));
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_WO(prepare_epp);

/* Internal request from the input selector. Do not expose a writable
 * ONLINE attribute: disconnecting a load is the selector's responsibility.
 */
static int p9412_set_property(struct power_supply *psy, enum power_supply_property prop,
			      const union power_supply_propval *val)
{
	if (prop != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	if (!val->intval)
		return p9412_end_fault(power_supply_get_drvdata(psy));
	if (val->intval != 1)
		return -EINVAL;
	return p9412_prepare_epp(power_supply_get_drvdata(psy));
}

static int p9412_get_property(struct power_supply *psy, enum power_supply_property prop,
			      union power_supply_propval *val)
{
	struct i2c_client *client = power_supply_get_drvdata(psy);
	struct p9412_events *events = i2c_get_clientdata(client);
	u8 data[2];
	int ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_PRESENT:
		ret = p9412_read(client, P9412_CHIP_ID, data, 2);
		if (ret && ret != -ENXIO)
			return ret;
		val->intval = !ret && get_unaligned_le16(data) == P9412_EXPECTED_ID;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
	case POWER_SUPPLY_PROP_TEMP:
		ret = p9412_read(client, prop == POWER_SUPPLY_PROP_VOLTAGE_NOW ? 0x42 :
				  prop == POWER_SUPPLY_PROP_CURRENT_NOW ? 0x44 : 0x46, data, 2);
		if (ret)
			return ret == -ENXIO ? -ENODATA : ret;
		val->intval = get_unaligned_le16(data) *
			      (prop == POWER_SUPPLY_PROP_TEMP ? 10 : 1000);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_ONLINE:
		break;
	default:
		return -EINVAL;
	}

	if (READ_ONCE(events->failed)) {
		val->intval = 0;
		return 0;
	}
	ret = p9412_check_epp(client, false, &val->intval);
	if (!ret) {
		ret = p9412_verify_fod(client);
		if (ret)
			dev_info_ratelimited(&client->dev, "EPP FOD check failed: %d\n", ret);
	} else if (ret != -ENXIO) {
		dev_info_ratelimited(&client->dev, "EPP receiver check failed: %d\n", ret);
	}

	/* A receiver with no field normally NACKs. Only allow a verified load. */
	if (ret || prop == POWER_SUPPLY_PROP_ONLINE)
		val->intval = !ret;
	return 0;
}

static const enum power_supply_property p9412_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc p9412_desc = {
	.name = "p9412-wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = p9412_props,
	.num_properties = ARRAY_SIZE(p9412_props),
	.get_property = p9412_get_property,
	.set_property = p9412_set_property,
};


static ssize_t vrect_mv_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	u8 raw[2];
	int ret = p9412_read(to_i2c_client(dev), P9412_VRECT, raw, sizeof(raw));

	if (ret)
		return ret;
	return sysfs_emit(buf, "%u\n", get_unaligned_le16(raw));
}
static DEVICE_ATTR_RO(vrect_mv);

static ssize_t negotiated_mw_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);
	u8 mode, power, end_mode;
	int ret;

	ret = p9412_read(client, P9412_MODE, &mode, 1);
	if (ret || mode != P9412_MODE_EPP)
		return ret ?: -ENODATA;
	ret = p9412_read(client, P9412_EPP_NEG_POWER, &power, 1);
	if (ret)
		return ret;
	ret = p9412_read(client, P9412_MODE, &end_mode, 1);
	if (ret || mode != end_mode)
		return ret ?: -EAGAIN;
	return sysfs_emit(buf, "%u\n", power * 500);
}
static DEVICE_ATTR_RO(negotiated_mw);

static struct attribute *p9412_readings_attrs[] = {
	&dev_attr_vrect_mv.attr,
	&dev_attr_negotiated_mw.attr,
	NULL
};
ATTRIBUTE_GROUPS(p9412_readings);

static void p9412_remove_debugfs(void *data)
{
	debugfs_remove(data);
}

/* Pantah routes cpout-en through P9XXX_GPIO_CPOUT_EN. On Cheetah
 * gpio_wlc_en and gpio_qien alias the same active-low QI_EN_L.
 * CHGIN can be valid but unable to conduct while VOUT is still high,
 * so test PRESENT, not ONLINE. Do not rely on a cable edge at boot.
 */
static void p9412_source_work(struct work_struct *work)
{
	struct p9412_events *events = container_of(to_delayed_work(work),
						   struct p9412_events, source_work);
	union power_supply_propval present;
	struct power_supply *charger;
	int ret;

	charger = power_supply_get_by_name("max77759-charger");
	if (!charger)
		return;
	ret = power_supply_get_property(charger, POWER_SUPPLY_PROP_PRESENT, &present);
	power_supply_put(charger);
	if (ret) {
		mod_delayed_work(system_freezable_wq, &events->source_work,
				 msecs_to_jiffies(1000));
		return;
	}

	scoped_guard(mutex, &p9412_cmd_lock) {
		if (events->wired == !!present.intval)
			return;
		ret = gpiod_direction_output(events->enable, !present.intval);
		if (ret) {
			dev_err_ratelimited(&events->client->dev, "QI_EN_L failed: %d\n", ret);
			return;
		}
		events->wired = !!present.intval;
	}
	power_supply_changed(events->psy);
}

static int p9412_source_changed(struct notifier_block *nb, unsigned long event, void *data)
{
	struct p9412_events *events = container_of(nb, struct p9412_events, source_nb);
	struct power_supply *psy = data;

	if (event == PSY_EVENT_PROP_CHANGED && !strcmp(psy->desc->name, "max77759-charger"))
		queue_delayed_work(system_freezable_wq, &events->source_work,
				   msecs_to_jiffies(100));
	return NOTIFY_OK;
}

static void p9412_unregister_source(void *data)
{
	struct p9412_events *events = data;

	power_supply_unreg_notifier(&events->source_nb);
}

static int p9412_source_init(struct p9412_events *events)
{
	struct i2c_client *client = events->client;
	struct device *dev = &client->dev;
	u32 base;
	int ret;

	if (!of_machine_is_compatible("google,gs201-cheetah") || client->addr != 0x3c)
		return 0;
	if (dev->of_node) {
		events->enable = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	} else {
		struct gpiod_lookup_table *lookup;

		if (of_property_read_u32(client->adapter->dev.of_node, "reg", &base) ||
		    base != 0x10da0000)
			return -ENODEV;
		lookup = devm_kzalloc(dev, struct_size(lookup, table, 2), GFP_KERNEL);
		if (!lookup)
			return -ENOMEM;
		lookup->dev_id = dev_name(dev);
		lookup->table[0] = GPIO_LOOKUP("gpp0", 0, "enable", GPIO_ACTIVE_LOW);
		gpiod_add_lookup_table(lookup);
		events->enable = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
		gpiod_remove_lookup_table(lookup);
	}
	if (IS_ERR(events->enable))
		return dev_err_probe(dev, PTR_ERR(events->enable), "cannot acquire QI_EN_L\n");
	if (!gpiod_is_active_low(events->enable))
		return -EINVAL;
	ret = gpiod_get_value_cansleep(events->enable);
	if (ret < 0)
		return ret;
	events->wired = !ret;
	ret = devm_delayed_work_autocancel(dev, &events->source_work, p9412_source_work);
	if (ret)
		return ret;
	events->source_nb.notifier_call = p9412_source_changed;
	ret = power_supply_reg_notifier(&events->source_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, p9412_unregister_source, events);
	if (!ret)
		queue_delayed_work(system_freezable_wq, &events->source_work, 0);
	return ret;
}

static int p9412_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = { .drv_data = client };
	struct p9412_events *events;
	struct power_supply *psy;
	int ret;
	struct dentry *file;
	const char *name;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	events = devm_kzalloc(dev, sizeof(*events), GFP_KERNEL);
	if (!events)
		return -ENOMEM;
	events->client = client;
	i2c_set_clientdata(client, events);

	/* Off the pad the receiver may not ACK. Do not require an ACK at probe. */
	name = devm_kasprintf(dev, GFP_KERNEL, "p9412-%s", dev_name(dev));
	if (!name)
		return -ENOMEM;

	file = debugfs_create_file(name, 0400, NULL, client, &p9412_snapshot_fops);
	if (IS_ERR(file))
		return PTR_ERR(file);

	ret = devm_add_action_or_reset(dev, p9412_remove_debugfs, file);
	if (ret)
		return ret;

	psy = devm_power_supply_register(dev, &p9412_desc, &cfg);
	if (IS_ERR(psy))
		return PTR_ERR(psy);

	events->psy = psy;
	events->irq = p9412_irq_number(client);
	if (events->irq > 0) {
		ret = devm_request_threaded_irq(dev, events->irq, NULL, p9412_irq_thread,
						IRQF_ONESHOT | IRQF_TRIGGER_LOW | IRQF_NO_AUTOEN,
						"p9412-rx", events);
		if (ret)
			return dev_err_probe(dev, ret, "cannot request receiver IRQ\n");
	} else {
		dev_warn(dev, "no receiver IRQ, using polled supervision\n");
	}
	ret = p9412_source_init(events);
	if (ret)
		return ret;
	return device_create_file(dev, &dev_attr_prepare_epp);
}

static void p9412_remove(struct i2c_client *client)
{
	device_remove_file(&client->dev, &dev_attr_prepare_epp);
}

static const struct of_device_id p9412_of_match[] = {
	{ .compatible = "idt,p9412" },
	{ }
};
MODULE_DEVICE_TABLE(of, p9412_of_match);

static const struct i2c_device_id p9412_ids[] = {
	{ "p9412" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, p9412_ids);

static struct i2c_driver p9412_driver = {
	.driver = {
		.name = "p9412",
		.of_match_table = p9412_of_match,
		.dev_groups = p9412_readings_groups,
	},
	.probe = p9412_probe,
	.remove = p9412_remove,
	.id_table = p9412_ids,
};
module_i2c_driver(p9412_driver);

MODULE_DESCRIPTION("Renesas P9412 wireless receiver diagnostics and EPP calibration");
MODULE_LICENSE("GPL");
