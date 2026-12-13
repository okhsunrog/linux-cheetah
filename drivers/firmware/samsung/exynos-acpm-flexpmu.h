/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __EXYNOS_ACPM_FLEXPMU_H
#define __EXYNOS_ACPM_FLEXPMU_H

/*
 * GS201 ACPM firmware ABI, fw_header/{common,framework}.h. Firmware
 * pointers are 32-bit offsets in SRAM, including on an arm64 host.
 */
#define ACPM_PLUGIN_SIZE	48
#define ACPM_PLUGIN_OPS		12
#define ACPM_OPS_VERSION_END	63
#define ACPM_OPS_MAJOR		64
#define ACPM_OPS_BUFFERS	68
#define ACPM_BUF_HEADER_SIZE	24
#define ACPM_BUFFER_LINKS_MAX	64
#define FLEXPMU_LINE_SIZE	16
#define FLEXPMU_REQUIRED_SIZE	(24 * FLEXPMU_LINE_SIZE)

static bool acpm_sram_contains(size_t size, u32 offset, size_t length)
{
	return offset && IS_ALIGNED(offset, sizeof(u32)) &&
	       offset < size && length <= size - offset;
}

/*
 * Locate the named buffer only. Accept one unambiguous match, and bound
 * malformed or cyclic lists even if firmware changes a link as we read it.
 */
static int gs201_find_flexpmu(void __iomem *sram, size_t size, u32 table,
			     u32 count, u32 *offset)
{
	u32 i, found = 0;

	if (!count || count > 32 ||
	    !acpm_sram_contains(size, table, count * ACPM_PLUGIN_SIZE))
		return -EINVAL;

	for (i = 0; i < count; i++) {
		u32 ops, next, budget = ACPM_BUFFER_LINKS_MAX;

		ops = readl(sram + table + i * ACPM_PLUGIN_SIZE + ACPM_PLUGIN_OPS);
		if (!ops)
			continue;
		if (!acpm_sram_contains(size, ops, ACPM_OPS_BUFFERS + sizeof(u32)))
			return -EINVAL;
		/* Pre-versioned plugin_ops has no buffers member. */
		if (readb(sram + ops + ACPM_OPS_VERSION_END) ||
		    !readb(sram + ops + ACPM_OPS_MAJOR))
			continue;

		next = readl(sram + ops + ACPM_OPS_BUFFERS);
		while (next) {
			char name[12];
			u32 start, len, node = next;

			if (!budget--)
				return -ELOOP;
			if (!acpm_sram_contains(size, node, ACPM_BUF_HEADER_SIZE))
				return -EINVAL;
			next = readl(sram + node + 8);
			memcpy_fromio(name, sram + node + 12, sizeof(name));
			if (memcmp(name, "FLEXPMU_DBG", sizeof(name)))
				continue;
			start = readl(sram + node + 4);
			len = readl(sram + node);
			if (found || len < FLEXPMU_REQUIRED_SIZE ||
			    !acpm_sram_contains(size, start, len))
				return -EINVAL;
			found = start;
		}
	}

	if (!found)
		return -ENOENT;
	*offset = found;
	return 0;
}

#endif
