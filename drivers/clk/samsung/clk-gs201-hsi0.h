/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CLK_GS201_HSI0_H
#define __CLK_GS201_HSI0_H

struct dev_pm_ops;
struct platform_device;
struct samsung_cmu_info;

int gs201_hsi0_probe(struct platform_device *pdev, const struct samsung_cmu_info *cmu);
void gs201_cmu_shutdown(struct platform_device *pdev);
extern const struct dev_pm_ops gs201_cmu_pm_ops;

#endif
