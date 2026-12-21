// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google BigOcean AV1 decoder (gs201), bring-up driver
 *
 * Runs one frame at a time from a complete register image prepared by user space, as the vendor's
 * driver does. Meant for validating the register layout; the interface for applications is to be a
 * V4L2 stateless decoder.
 */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "bigocean.h"

#define BIGO_REG_PRODUCT	0x00
#define BIGO_REG_CFG		0x04
#define BIGO_REG_STAT		0x08
#define BIGO_STAT_ENABLE	BIT(0)
#define BIGO_STAT_IRQ		BIT(6)
#define BIGO_STAT_IRQMASK	GENMASK(6, 2)

#define BIGO_PD_STATUS_ON	BIT(0)
#define BIGO_RATE_IDLE		95000000UL
#define BIGO_RATE_DEFAULT	400000000UL

struct bigo_dev {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct miscdevice misc;
	struct mutex lock;		/* one job at a time; also users and rate */
	struct completion done;
	unsigned int users;
	u32 status;			/* STAT as read by the interrupt handler */
};

struct bigo_map {
	struct list_head list;
	struct dma_buf *buf;
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
	u32 iova;
};

struct bigo_ctx {
	struct bigo_dev *bigo;
	struct mutex lock;		/* maps */
	struct list_head maps;
	u32 regs[BIGO_REGS_SIZE / 4];
};

static irqreturn_t bigo_isr(int irq, void *arg)
{
	struct bigo_dev *bigo = arg;
	u32 stat = readl(bigo->base + BIGO_REG_STAT);

	if (!(stat & BIGO_STAT_IRQ))
		return IRQ_NONE;

	bigo->status = stat;
	writel(stat & ~BIGO_STAT_IRQMASK, bigo->base + BIGO_REG_STAT);
	complete(&bigo->done);
	return IRQ_HANDLED;
}

static int bigo_run(struct bigo_dev *bigo, u32 *regs)
{
	u32 stat;
	int ret = 0;

	reinit_completion(&bigo->done);
	regs[BIGO_REG_STAT / 4] &= ~(BIGO_STAT_ENABLE | BIGO_STAT_IRQMASK);
	memcpy_toio(bigo->base, regs, BIGO_REGS_SIZE);
	stat = readl(bigo->base + BIGO_REG_STAT);
	writel(stat | BIGO_STAT_ENABLE, bigo->base + BIGO_REG_STAT);

	if (!wait_for_completion_timeout(&bigo->done, msecs_to_jiffies(500))) {
		bigo->status = readl(bigo->base + BIGO_REG_STAT);
		writel(bigo->status & ~BIGO_STAT_ENABLE, bigo->base + BIGO_REG_STAT);
		dev_err(bigo->dev, "timeout, status %#x\n", bigo->status);
		ret = -ETIMEDOUT;
	}
	if (readl_poll_timeout(bigo->base + BIGO_REG_STAT, stat, !(stat & BIGO_STAT_ENABLE), 100,
			       10000)) {
		dev_err(bigo->dev, "still enabled, status %#x\n", stat);
		ret = -ETIMEDOUT;
	}

	memcpy_fromio(regs, bigo->base, BIGO_REGS_SIZE);
	regs[BIGO_REG_STAT / 4] = bigo->status;
	return ret;
}

static void bigo_unmap_one(struct bigo_map *map)
{
	list_del(&map->list);
	dma_buf_unmap_attachment_unlocked(map->att, map->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(map->buf, map->att);
	dma_buf_put(map->buf);
	kfree(map);
}

static int bigo_map_one(struct bigo_ctx *ctx, struct bigo_ioc_mapping *m)
{
	struct bigo_map *map;
	int ret;

	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;

	map->buf = dma_buf_get(m->fd);
	if (IS_ERR(map->buf)) {
		ret = PTR_ERR(map->buf);
		goto err_free;
	}
	map->att = dma_buf_attach(map->buf, ctx->bigo->dev);
	if (IS_ERR(map->att)) {
		ret = PTR_ERR(map->att);
		goto err_put;
	}
	map->sgt = dma_buf_map_attachment_unlocked(map->att, DMA_BIDIRECTIONAL);
	if (IS_ERR(map->sgt)) {
		ret = PTR_ERR(map->sgt);
		goto err_detach;
	}
	/* The hardware takes one address per buffer: the IOMMU has to make it contiguous. */
	if (sg_dma_len(map->sgt->sgl) < map->buf->size) {
		dev_err(ctx->bigo->dev, "buffer of %zu bytes is not contiguous\n", map->buf->size);
		ret = -EINVAL;
		goto err_unmap;
	}
	map->iova = lower_32_bits(sg_dma_address(map->sgt->sgl));
	m->iova = map->iova;
	list_add_tail(&map->list, &ctx->maps);
	return 0;

err_unmap:
	dma_buf_unmap_attachment_unlocked(map->att, map->sgt, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(map->buf, map->att);
err_put:
	dma_buf_put(map->buf);
err_free:
	kfree(map);
	return ret;
}

static long bigo_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct bigo_ctx *ctx = file->private_data;
	struct bigo_dev *bigo = ctx->bigo;
	void __user *uarg = (void __user *)arg;
	struct bigo_ioc_mapping m;
	struct bigo_ioc_regs r;
	struct bigo_map *map;
	int ret;

	switch (cmd) {
	case BIGO_IOCX_PROCESS:
		if (copy_from_user(&r, uarg, sizeof(r)))
			return -EFAULT;
		if (r.regs_size != BIGO_REGS_SIZE)
			return -EINVAL;
		/* The maps stay in place while the hardware uses them. */
		scoped_guard(mutex, &ctx->lock) {
			if (copy_from_user(ctx->regs, u64_to_user_ptr(r.regs), BIGO_REGS_SIZE))
				return -EFAULT;
			scoped_guard(mutex, &bigo->lock)
				ret = bigo_run(bigo, ctx->regs);
			if (copy_to_user(u64_to_user_ptr(r.regs), ctx->regs, BIGO_REGS_SIZE))
				return -EFAULT;
		}
		return ret;
	case BIGO_IOCX_MAP:
		if (copy_from_user(&m, uarg, sizeof(m)))
			return -EFAULT;
		scoped_guard(mutex, &ctx->lock)
			ret = bigo_map_one(ctx, &m);
		if (!ret && copy_to_user(uarg, &m, sizeof(m)))
			return -EFAULT;
		return ret;
	case BIGO_IOCX_UNMAP:
		if (copy_from_user(&m, uarg, sizeof(m)))
			return -EFAULT;
		scoped_guard(mutex, &ctx->lock) {
			list_for_each_entry(map, &ctx->maps, list) {
				if (map->iova == m.iova) {
					bigo_unmap_one(map);
					return 0;
				}
			}
		}
		return -ENOENT;
	case BIGO_IOCX_SET_RATE:
		if (arg < BIGO_RATE_IDLE || arg > 620000000)
			return -EINVAL;
		scoped_guard(mutex, &bigo->lock)
			ret = clk_set_rate(bigo->clk, arg);
		return ret;
	}
	return -ENOTTY;
}

static int bigo_open(struct inode *inode, struct file *file)
{
	struct bigo_dev *bigo = container_of(file->private_data, struct bigo_dev, misc);
	struct bigo_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->bigo = bigo;
	mutex_init(&ctx->lock);
	INIT_LIST_HEAD(&ctx->maps);

	scoped_guard(mutex, &bigo->lock) {
		if (!bigo->users) {
			ret = clk_set_rate(bigo->clk, BIGO_RATE_DEFAULT);
			if (ret) {
				kfree(ctx);
				return ret;
			}
		}
		bigo->users++;
	}
	file->private_data = ctx;
	return 0;
}

static int bigo_release(struct inode *inode, struct file *file)
{
	struct bigo_ctx *ctx = file->private_data;
	struct bigo_dev *bigo = ctx->bigo;
	struct bigo_map *map, *tmp;

	list_for_each_entry_safe(map, tmp, &ctx->maps, list)
		bigo_unmap_one(map);
	scoped_guard(mutex, &bigo->lock) {
		if (!--bigo->users)
			clk_set_rate(bigo->clk, BIGO_RATE_IDLE);
	}
	kfree(ctx);
	return 0;
}

static const struct file_operations bigo_fops = {
	.owner = THIS_MODULE,
	.open = bigo_open,
	.release = bigo_release,
	.unlocked_ioctl = bigo_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/* A register access with the power domain off resets the SoC. */
static int bigo_check_power(struct device *dev)
{
	struct regmap *pmu;
	unsigned int reg, val;
	int ret;

	pmu = syscon_regmap_lookup_by_phandle_args(dev->of_node, "samsung,pmu-syscon", 1, &reg);
	if (IS_ERR(pmu))
		return dev_err_probe(dev, PTR_ERR(pmu), "no PMU regmap\n");
	ret = regmap_read(pmu, reg, &val);
	if (ret)
		return dev_err_probe(dev, ret, "no power domain status\n");
	if (!(val & BIGO_PD_STATUS_ON))
		return dev_err_probe(dev, -ENXIO, "power domain is off (%#x)\n", val);
	return 0;
}

static int bigo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bigo_dev *bigo;
	int irq, ret;

	bigo = devm_kzalloc(dev, sizeof(*bigo), GFP_KERNEL);
	if (!bigo)
		return -ENOMEM;
	bigo->dev = dev;
	mutex_init(&bigo->lock);
	init_completion(&bigo->done);
	platform_set_drvdata(pdev, bigo);

	ret = bigo_check_power(dev);
	if (ret)
		return ret;

	bigo->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bigo->base))
		return PTR_ERR(bigo->base);

	bigo->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(bigo->clk))
		return dev_err_probe(dev, PTR_ERR(bigo->clk), "no clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	dma_set_max_seg_size(dev, UINT_MAX);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, bigo_isr, 0, dev_name(dev), bigo);
	if (ret)
		return ret;

	dev_info(dev, "product %#x config %#x status %#x, %lu MHz\n",
		 readl(bigo->base + BIGO_REG_PRODUCT), readl(bigo->base + BIGO_REG_CFG),
		 readl(bigo->base + BIGO_REG_STAT), clk_get_rate(bigo->clk) / 1000000);

	bigo->misc.minor = MISC_DYNAMIC_MINOR;
	bigo->misc.name = "bigocean";
	bigo->misc.fops = &bigo_fops;
	bigo->misc.parent = dev;
	return misc_register(&bigo->misc);
}

static void bigo_remove(struct platform_device *pdev)
{
	struct bigo_dev *bigo = platform_get_drvdata(pdev);

	misc_deregister(&bigo->misc);
}

static const struct of_device_id bigo_of_match[] = {
	{ .compatible = "google,gs201-bigocean" },
	{ }
};
MODULE_DEVICE_TABLE(of, bigo_of_match);

static struct platform_driver bigo_driver = {
	.probe = bigo_probe,
	.remove = bigo_remove,
	.driver = {
		.name = "bigocean",
		.of_match_table = bigo_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(bigo_driver);

MODULE_DESCRIPTION("Google BigOcean AV1 decoder");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
