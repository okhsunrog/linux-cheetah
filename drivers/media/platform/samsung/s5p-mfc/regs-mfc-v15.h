/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Register definition file for Samsung MFC V15.x Interface (FIMV) driver
 *
 * MFC v15.6 is found in the Google GS201 SoC. Its register map is the v8+
 * map used by v12; only the differences used by this driver are listed here.
 */

#ifndef _REGS_MFC_V15_H
#define _REGS_MFC_V15_H

#include <linux/sizes.h>
#include "regs-mfc-v12.h"

/* Firmware base for the non-secure firmware; 0x0054 is the secure one */
#define S5P_FIMV_RISC_NONSECURE_BASE_ADDR_V15	0x0068
#define S5P_FIMV_MFC_VERSION_V15		0xF028
#define S5P_FIMV_FW_STATUS_INFO_V15		0xF0A4
#define S5P_FIMV_FW_STATUS_READY_V15		BIT(0)

/* Dynamic DPB */
#define S5P_FIMV_D_NAL_START_OPTIONS_V15	0xF5AC
#define S5P_FIMV_D_AVAILABLE_DPB_FLAG_UPPER_V15	0xF5B8
#define S5P_FIMV_D_DYNAMIC_DPB_FLAG_UPPER_V15	0xF5D4
#define S5P_FIMV_D_DYNAMIC_DPB_FLAG_LOWER_V15	0xF5D8
#define S5P_FIMV_D_USED_DPB_FLAG_UPPER_V15	0xF720
#define S5P_FIMV_D_USED_DPB_FLAG_LOWER_V15	0xF724
#define S5P_FIMV_D_INIT_BUF_OPT_DYNAMIC_DPB_V15	BIT(3)

/* VP9 decoder stride: 0 = 16 byte aligned, 1 = 64 (Google); 2 = the stride registers (as observed) */
#define S5P_FIMV_D_INIT_BUF_OPT_STRIDE_ALIGN_MASK_V15	(0x3 << 7)
#define S5P_FIMV_D_INIT_BUF_OPT_STRIDE_ALIGN_SET_V15	(0x2 << 7)

/*
 * 10 bit decoding (HEVC Main 10, VP9 profile 2). PIXEL_FORMAT bits 5:4 pick
 * how 10 bit frames are written: 1 = P010 (16 bit samples, the value in the
 * upper 10 bits), 0 = "8+2": each plane as 8 bit samples (the upper 8 bits)
 * followed, in the same buffer, by a plane holding the lower 2 bits.
 */
#define S5P_FIMV_PIXEL_FORMAT_MEM_TYPE_P010_V15	(0x1 << 4)
#define S5P_FIMV_D_MIN_FIRST_PLANE_DPB_SIZE_V15	0xF0F4
#define S5P_FIMV_D_MIN_SECOND_PLANE_DPB_SIZE_V15	0xF0F8
#define S5P_FIMV_D_MIN_FIRST_PLANE_2BIT_DPB_SIZE_V15	0xF10C
#define S5P_FIMV_D_MIN_SECOND_PLANE_2BIT_DPB_SIZE_V15	0xF110
#define S5P_FIMV_D_FIRST_PLANE_2BIT_DPB_SIZE_V15	0xF578
#define S5P_FIMV_D_SECOND_PLANE_2BIT_DPB_SIZE_V15	0xF57C
#define S5P_FIMV_D_FIRST_PLANE_2BIT_DPB_STRIDE_SIZE_V15	0xF580
#define S5P_FIMV_D_SECOND_PLANE_2BIT_DPB_STRIDE_SIZE_V15	0xF584
#define S5P_FIMV_D_DECODED_PICTURE_PROFILE_V15	0xF660
#define S5P_FIMV_D_BIT_DEPTH_LUMA_MINUS8_SHIFT_V15	16
#define S5P_FIMV_D_BIT_DEPTH_CHROMA_MINUS8_SHIFT_V15	19
#define S5P_FIMV_D_BIT_DEPTH_MINUS8_MASK_V15	0x7
/* What the firmware wants after each plane of a 10 bit frame (Google: 256) */
#define S5P_FIMV_D_10BIT_PLANE_EXTRA_V15	256

/* MFCv15 variant defines */
#define MFC_VERSION_V15			0xF0
#define MFC_HW_VERSION_V15		0x15060000
#define MFC_NUM_PORTS_V15		1
#define MAX_FW_SIZE_V15			(SZ_1M)
#define MAX_CPB_SIZE_V15		(7 * SZ_1M)
#define MFC_OTHER_DEC_CTX_BUF_SIZE_V15	(60 * SZ_1K)
#define MFC_HEVC_ENC_CTX_BUF_SIZE_V15	(50 * SZ_1K)
#define MFC_OTHER_ENC_CTX_BUF_SIZE_V15	(50 * SZ_1K)

/*
 * The firmware rejects every buffer below its own base address, so the
 * firmware and all the driver's private buffers share one region with the
 * firmware at its start.
 */
#define MFC_MEM_SIZE_V15		(64 * SZ_1M)

/* MFC v16.6 of Google zuma: runs on the v15 support, only the IP differs */
#define MFC_HW_VERSION_V16		0x16060000

#endif /*_REGS_MFC_V15_H*/
