// SPDX-License-Identifier: GPL-2.0-only
/*
 * Renesas P9412 receiver diagnostics. Register layout and units from
 * Google's pantah p9221_charger.h and p9221_chip.c.
 */
#include <linux/debugfs.h>
#include <linux/i2c.h>
#include <linux/module.h>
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

static void p9412_remove_debugfs(void *data)
{
	debugfs_remove(data);
}

static int p9412_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct dentry *file;
	const char *name;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	/* Off the pad the receiver may not ACK. Defer all I/O until read. */
	name = devm_kasprintf(dev, GFP_KERNEL, "p9412-%s", dev_name(dev));
	if (!name)
		return -ENOMEM;

	file = debugfs_create_file(name, 0400, NULL, client, &p9412_snapshot_fops);
	if (IS_ERR(file))
		return PTR_ERR(file);

	return devm_add_action_or_reset(dev, p9412_remove_debugfs, file);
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
	},
	.probe = p9412_probe,
	.id_table = p9412_ids,
};
module_i2c_driver(p9412_driver);

MODULE_DESCRIPTION("Renesas P9412 wireless receiver diagnostics");
MODULE_LICENSE("GPL");
