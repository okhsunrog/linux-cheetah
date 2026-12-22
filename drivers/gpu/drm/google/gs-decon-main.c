// SPDX-License-Identifier: GPL-2.0-only
/*
 * Flip-only KMS driver for the Google Tensor DECON0, on a display the
 * bootloader left running.
 *
 * The bootloader brings up DECON0 -> DSIM0 -> the panel in DSI command
 * mode, with DSC, and scans out its framebuffer through DPP0. This driver
 * keeps all of that configuration. It only:
 *
 *  - points DPP0's read DMA at a new buffer and requests a shadow update,
 *    which the hardware applies at the next frame start; the first one
 *    also switches DPP0 from the bootloader's ARGB8888 to XRGB8888;
 *  - optionally drives DQE0 on GS201 (see the dqe parameter in gs-dqe.c);
 *  - counts frame start interrupts, which in command mode come once per
 *    panel TE pulse while the hardware trigger is unmasked, and completes
 *    page flips once the shadow update has been taken;
 *  - on gs201, sends frames only on change (the frames parameter): the
 *    trigger is unmasked for each shadow update request and masked again
 *    once the frame that took it has started, and vblanks come from DECON's
 *    TE interrupt, which runs while the trigger is masked; elsewhere, and
 *    as a fallback, vblanks are the frame starts;
 *  - switches between 60 and 120 Hz without a modeset, through the DSIM
 *    driver (link timers and the panel, gs-dsim.h), with memory bus and
 *    display clock floors from the ACPM DVFS clocks (on gs201 at 60 Hz
 *    too, where the memory interface scales below the 60 Hz needs).
 *
 * It never stops DECON, never touches the DPU clocks or power domains, so
 * the DPU is never powered down under a running DECON. With the CRTC off
 * it scans out a black frame.
 *
 * The "stage" module parameter selects how much it does:
 *
 *  0: log the DECON and DPP0 state, read only
 *  1: also enable the frame start/done interrupts and count them, to
 *     measure the refresh rate (sysfs "stats"); on G4, start its trigger
 *     and restore the saved trigger bits when the measurement is removed
 *  2: also register a DRM device that takes the display over from
 *     simpledrm (default)
 *
 * Register layout from Google's GPL display driver
 * (google-modules/display/samsung/cal_9845/regs-decon.h and regs-dpp.h),
 * which gs201 shares with gs101. On gs101 only DECON0's address and the
 * interrupt numbers differ (device tree). G3 and G4 offsets and the
 * fourteen-window mask follow cal_9865/regs-decon.h and regs-dpp.h in the
 * same GPL driver, which builds that CAL for both.
 */

#include <linux/aperture.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_debugfs_crc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "gs-dqe.h"
#include "gs-dsim.h"

/* DECON main */
#define DECON_VERSION			0x0000
#define DECON_FRAME_COUNT		0x0004
#define DECON_GLOBAL_CON		0x0020
#define GLOBAL_CON_OPERATION_MODE_CMD	BIT(8)
#define GLOBAL_CON_RUN_STATUS		BIT(4)
#define GLOBAL_CON_DECON_EN		BIT(1)
#define GLOBAL_CON_DECON_EN_F		BIT(0)
#define DECON_TRIG_CON			0x0030
#define TRIG_CON_HW_TRIG_MASK_DECON	BIT(4)
#define TRIG_CON_HW_TRIG_EN		BIT(0)
#define DECON_HW_TE_CNT			0x0038
#define DECON_SHD_REG_UP_REQ		0x0050
#define SHD_REG_UP_REQ_GLOBAL		BIT(31)
#define SHD_REG_UP_REQ_CMP		BIT(20)
#define SHD_REG_UP_REQ_ALL_WIN		0x3f
#define DECON_INT_EN			0x0060
#define INT_EN_FRAME_DONE		BIT(13)
#define INT_EN_FRAME_START		BIT(12)
#define INT_EN_EXTRA			BIT(4)
#define INT_EN				BIT(0)
/* the "extra" sources; the same bits in INT_EN_EXTRA and INT_PEND_EXTRA */
#define DECON_INT_EN_EXTRA		0x0064
#define EXTRA_TE_RISE			BIT(16)
#define EXTRA_RESOURCE_CONFLICT		BIT(4)
#define EXTRA_TIME_OUT			BIT(0)
#define DECON_INT_PEND			0x0070
#define INT_PEND_FRAME_DONE		BIT(13)
#define INT_PEND_FRAME_START		BIT(12)
#define INT_PEND_EXTRA			BIT(4)
#define DECON_INT_PEND_EXTRA		0x0074
#define DECON_BLD_BG_IMG_SIZE_PRI	0x0220

/* DPP0 read DMA; the registers in use are mirrored at +0x400 */
#define RDMA_ENABLE			0x0000
#define RDMA_IN_CTRL_0			0x0008
#define IDMA_IMG_FORMAT			GENMASK(13, 8)
#define IDMA_AFBC_EN			BIT(1)
/*
 * Google's regs-dpp.h names the formats by byte order in memory, so its
 * "BGRX8888" (4) is DRM_FORMAT_XRGB8888, and the bootloader's "BGRA8888"
 * (0) is DRM_FORMAT_ARGB8888. Its "XRGB8888" (7) swaps the channels.
 */
/* 0..7 are the 32-bit RGB formats */
#define IDMA_IMG_FORMAT_LAST_8888	7
#define RDMA_SRC_SIZE			0x0010
#define RDMA_SRC_HEIGHT_G4		0x0014
#define RDMA_SRC_OFFSET			0x0014
#define RDMA_IMG_SIZE			0x0018
#define RDMA_BASEADDR_Y8		0x0040
/* AFBC: the payload's base, which the header's offsets count from */
#define RDMA_BASEADDR_C8		0x0044
#define RDMA_SRC_STRIDE_1		0x0054
/* restarts the AFBC decoder when a block takes more cycles than this */
#define RDMA_RECOVERY_CTRL		0x0070
#define IDMA_RECOVERY_NUM		GENMASK(31, 1)
#define IDMA_RECOVERY_EN		BIT(0)
#define RDMA_IRQ			0x0004
#define IDMA_FBC_ERR_IRQ		BIT(23)
#define IDMA_RECOVERY_TRG_IRQ		BIT(22)
#define IDMA_CONFIG_ERR_IRQ		BIT(21)
#define DMA_SHD_OFFSET			0x0400

/* The DSI interface of the DECON_SUB block: a checksum of what goes out */
#define DSIMIF_CRC_CON			0x0080
#define CRC_START			BIT(0)
#define DSIMIF_CRC_DATA_R		0x0084
#define DSIMIF_CRC_DATA_G		0x0088
#define DSIMIF_CRC_DATA_B		0x008c

/* The AFBC superblock: 16x16 pixels, a 16-byte header, 4 bytes per pixel */
#define AFBC_BLOCK			16
#define AFBC_HEADER_SIZE		16

/*
 * What the driver writes on a flip: every window, the global registers
 * and the compressor, as Google's command-mode commit does.
 */
#define SHD_REG_UP_REQ_FLIP(windows)	(SHD_REG_UP_REQ_GLOBAL | \
					 SHD_REG_UP_REQ_CMP | \
					 (windows))

/*
 * DECON clears the shadow update request as the frame starts; allow it
 * this long after the frame start interrupt before deferring the flip's
 * completion to the frame done.
 */
#define GS_DECON_LATCH_POLL_US		20

/* A flip not taken within this time is completed anyway. */
#define GS_DECON_FLIP_TIMEOUT_MS	100

/* More frame interrupts than this per second means one is stuck. */
#define GS_DECON_IRQ_STORM		2000

/* How long the TE interrupt self-test watches, with and without frames. */
#define GS_DECON_TE_TEST_MS		50

/* A rate switch starts right after a frame; one at 60 Hz takes 16.7 ms. */
#define GS_DECON_FRAME_DONE_TIMEOUT_MS	50

enum gs_decon_stage {
	GS_DECON_STAGE_READ,
	GS_DECON_STAGE_MEASURE,
	GS_DECON_STAGE_KMS,
};

static int stage = GS_DECON_STAGE_KMS;
module_param(stage, int, 0444);
MODULE_PARM_DESC(stage,
		 "0 = log state only, 1 = count frame interrupts, 2 = KMS (default)");

static unsigned int max_refresh = 120;
module_param(max_refresh, uint, 0444);
MODULE_PARM_DESC(max_refresh, "Highest refresh rate to offer, 60 or 120 (default)");

static unsigned int screen_off;
module_param(screen_off, uint, 0644);
MODULE_PARM_DESC(screen_off,
		 "With the CRTC off: 0 = send black frames (default; with frames on change one), 1 = stop sending frames, 2 = also put the panel to sleep");

static bool sleep_te;
module_param(sleep_te, bool, 0644);
MODULE_PARM_DESC(sleep_te,
		 "GS201 S6E3HC4: wait for TE after Display Off before sending Sleep In");

static bool fbdev;
module_param(fbdev, bool, 0444);
MODULE_PARM_DESC(fbdev,
		 "Text console on the panel (replaces the boot splash with a console, default: off)");

enum gs_decon_frames {
	/* a frame on every TE pulse, as the bootloader leaves DECON */
	GS_DECON_FRAMES_TE,
	/* frames on change, and on every TE pulse while vblank is on */
	GS_DECON_FRAMES_VBLANK,
	/* frames on change only, vblank from the TE interrupt */
	GS_DECON_FRAMES_CHANGE,
};

/*
 * Read at each request and frame interrupt, so a change takes effect at
 * the next frame; the vblank source changes when vblank is next enabled.
 * The fbdev console takes part through dirty framebuffers: its writes
 * become commits (gs_decon_dirty_mode_config_funcs).
 */
static unsigned int frames = GS_DECON_FRAMES_CHANGE;
module_param(frames, uint, 0644);
MODULE_PARM_DESC(frames,
		 "gs201: 0 = a frame on every TE, 1 = frames on change, on every TE while vblank is on, 2 = frames on change only (default)");

static int vblank_off_ms = 50;
module_param(vblank_off_ms, int, 0644);
MODULE_PARM_DESC(vblank_off_ms,
		 "gs201: vblank interrupt off this long after its last user, from the next screen on (default 50; <= 0: DRM's vblankoffdelay)");

/*
 * Floors while frames go out, at 60 and 120 Hz, in kHz (DISPLAY-PLAN.md
 * D5.2). DPP0 reads 1.08 GB/s at 60 Hz and 2.16 GB/s at 120 Hz. 1352 MHz is
 * the lowest MIF level measured clean with the panel running at 60 Hz;
 * stock pairs 120 Hz with it too. DECON needs 1440 * 3120 * hz * 1.1 / 2
 * pixels per clock: 148 MHz at 60 Hz (the 267 MHz DISP level) and 297 MHz
 * at 120 Hz (the 310 MHz level).
 */
static unsigned int mif_floor_khz[2] = { 1352000, 1352000 };
module_param_array(mif_floor_khz, uint, NULL, 0644);
MODULE_PARM_DESC(mif_floor_khz,
		 "MIF floor in kHz while frames go out at 60 (gs201 only),120 Hz (default 1352000,1352000)");

static unsigned int disp_floor_khz[2] = { 267000, 310000 };
module_param_array(disp_floor_khz, uint, NULL, 0644);
MODULE_PARM_DESC(disp_floor_khz,
		 "DISP floor in kHz while frames go out at 60 (gs201 only),120 Hz (default 267000,310000)");

/*
 * With frames on change most of the time no frame goes out, and the floors
 * only hold the memory interface and DECON up for nothing: drop them once
 * no frame has gone out for floor_hold_ms, as Google's driver releases its
 * bandwidth votes when DECON idles. The next update raises them again
 * before its frame.
 */
static bool frame_floors = true;
module_param(frame_floors, bool, 0644);
MODULE_PARM_DESC(frame_floors,
		 "gs201: floors only while frames go out (default), or all the time the CRTC is on");

static unsigned int floor_hold_ms = 100;
module_param(floor_hold_ms, uint, 0644);
MODULE_PARM_DESC(floor_hold_ms,
		 "gs201: keep the floors this long after the last frame, in ms (default 100)");

/* Stock idles DISP at 134 MHz; the bootloader leaves it at 400 MHz. */
static unsigned int disp_idle_khz;
module_param(disp_idle_khz, uint, 0644);
MODULE_PARM_DESC(disp_idle_khz,
		 "gs201: DISP rate in kHz while no frames go out, e.g. 134000 (0 = leave DISP at its boot rate, default)");

/*
 * The S6E3HC4 at 1440x3120, 60 and 120 Hz, as in Google's panel driver.
 * The bootloader starts it at 60 Hz.
 */
#define GS_DECON_MODE(hz) {						\
	.clock = (1440 + 80 + 24 + 36) * (3120 + 12 + 4 + 14) * (hz) / 1000, \
	.hdisplay = 1440,						\
	.hsync_start = 1440 + 80,					\
	.hsync_end = 1440 + 80 + 24,					\
	.htotal = 1440 + 80 + 24 + 36,					\
	.vdisplay = 3120,						\
	.vsync_start = 3120 + 12,					\
	.vsync_end = 3120 + 12 + 4,					\
	.vtotal = 3120 + 12 + 4 + 14,					\
	.width_mm = 71,							\
	.height_mm = 155,						\
	.type = DRM_MODE_TYPE_DRIVER,					\
}

static const struct drm_display_mode gs_decon_modes[] = {
	GS_DECON_MODE(60),
	GS_DECON_MODE(120),
};

/*
 * TG4B/TG4C timings from panel-gs-tg4b.c and panel-gs-tg4c.c, at 60 Hz (the
 * bootloader's) and 120 Hz. TG4A uses different porches; DECON only needs
 * the active size and the totals.
 */
#define TEGU_DECON_MODE(hz) {						\
	.clock = (1080 + 32 + 12 + 16) * (2424 + 12 + 4 + 15) * (hz) / 1000, \
	.hdisplay = 1080,						\
	.hsync_start = 1080 + 32,					\
	.hsync_end = 1080 + 32 + 12,					\
	.htotal = 1080 + 32 + 12 + 16,					\
	.vdisplay = 2424,						\
	.vsync_start = 2424 + 12,					\
	.vsync_end = 2424 + 12 + 4,					\
	.vtotal = 2424 + 12 + 4 + 15,					\
	.type = DRM_MODE_TYPE_DRIVER,					\
}

static const struct drm_display_mode tegu_decon_modes[] = {
	TEGU_DECON_MODE(60),
	TEGU_DECON_MODE(120),
};

/*
 * The Pixel 8 Pro's HK3 at 1344x2992, from panel-gs-hk3.c, at 60 Hz (the
 * bootloader's) and 120 Hz.
 */
#define HK3_DECON_MODE(hz) {						\
	.clock = (1344 + 80 + 24 + 42) * (2992 + 12 + 4 + 22) * (hz) / 1000, \
	.hdisplay = 1344,						\
	.hsync_start = 1344 + 80,					\
	.hsync_end = 1344 + 80 + 24,					\
	.htotal = 1344 + 80 + 24 + 42,					\
	.vdisplay = 2992,						\
	.vsync_start = 2992 + 12,					\
	.vsync_end = 2992 + 12 + 4,					\
	.vtotal = 2992 + 12 + 4 + 22,					\
	.width_mm = 70,							\
	.height_mm = 155,						\
	.type = DRM_MODE_TYPE_DRIVER,					\
}

static const struct drm_display_mode hk3_decon_modes[] = {
	HK3_DECON_MODE(60),
	HK3_DECON_MODE(120),
};

struct gs_decon_soc_data {
	const struct drm_display_mode *modes;
	unsigned int num_modes;
	u32 image_size_reg;
	u32 source_offset_reg;
	u32 shadow_update_mask;
	bool separate_source_height;
	bool padded_pitch;
	bool start_hw_trigger;
	/* the bootloader leaves MIF and DISP above the 120 Hz floors */
	bool floors_optional;
	/* floors at 60 Hz too: MIF devfreq goes below what 60 Hz needs */
	bool floors_60hz;
	/* a devfreq driver sets MIF's rate; without one, put the probe rate back */
	bool mif_devfreq;
	/* hold the boot framebuffer's aperture after evicting simpledrm */
	bool hold_boot_fb;
	/* a VT switch around system sleep only with the fbdev console */
	bool vt_switch_fbdev_only;
	/* frames only on change, vblank from the TE interrupt */
	bool frames_on_change;
	/* DPP0 can read AFBC */
	bool afbc;
};

static const struct gs_decon_soc_data gs201_decon_data = {
	.modes = gs_decon_modes,
	.num_modes = ARRAY_SIZE(gs_decon_modes),
	.image_size_reg = RDMA_IMG_SIZE,
	.source_offset_reg = RDMA_SRC_OFFSET,
	.shadow_update_mask = SHD_REG_UP_REQ_FLIP(SHD_REG_UP_REQ_ALL_WIN),
	.floors_60hz = true,
	.mif_devfreq = true,
	.frames_on_change = true,
	.afbc = true,
};

/*
 * gs101 is gs201's DECON; the boot framebuffer and sleep handling below were
 * found and tested on raven only, so they stay off for gs201.
 */
static const struct gs_decon_soc_data gs101_decon_data = {
	.modes = gs_decon_modes,
	.num_modes = ARRAY_SIZE(gs_decon_modes),
	.image_size_reg = RDMA_IMG_SIZE,
	.source_offset_reg = RDMA_SRC_OFFSET,
	.shadow_update_mask = SHD_REG_UP_REQ_FLIP(SHD_REG_UP_REQ_ALL_WIN),
	.hold_boot_fb = true,
	.vt_switch_fbdev_only = true,
};

static const struct gs_decon_soc_data zumapro_decon_data = {
	.modes = tegu_decon_modes,
	.num_modes = ARRAY_SIZE(tegu_decon_modes),
	.image_size_reg = 0x001c,
	.source_offset_reg = 0x0018,
	.shadow_update_mask = SHD_REG_UP_REQ_FLIP(0x3fff),
	.separate_source_height = true,
	.padded_pitch = true,
	.start_hw_trigger = true,
	.floors_optional = true,
};

/* G3 shares G4's CAL (cal_9865) and DECON0 registers. */
static const struct gs_decon_soc_data zuma_decon_data = {
	.modes = hk3_decon_modes,
	.num_modes = ARRAY_SIZE(hk3_decon_modes),
	.image_size_reg = 0x001c,
	.source_offset_reg = 0x0018,
	.shadow_update_mask = SHD_REG_UP_REQ_FLIP(0x3fff),
	.separate_source_height = true,
	.padded_pitch = true,
	.start_hw_trigger = true,
	.floors_optional = true,
};

#define GS_DECON_BOOT_HZ		60

struct gs_decon {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;

	struct device *dev;
	const struct gs_decon_soc_data *soc;
	void __iomem *regs;
	void __iomem *dma;
	/* optional, for frame checksums (debugfs crc) */
	void __iomem *dsimif;
	int irq_fs;
	int irq_fd;
	int irq_extra;
	u32 int_en_boot;
	u32 int_en_extra_boot;
	bool irqs_on;
	u32 trig_con_boot;
	bool trigger_started;

	/* the bootloader's framebuffer, scanned out when no plane is */
	struct resource boot_fb;
	u32 width;
	u32 height;
	u32 pitch;

	/* optional ACPM DVFS domains, floors while frames go out */
	struct clk *mif;
	/* MIF at probe, put back when a floor goes without MIF devfreq */
	unsigned long mif_rest;
	struct clk *disp;
	unsigned long disp_boot;
	/* serialises floor changes, and protects floor_hz to disp_rate */
	struct mutex floor_lock;
	/* the rate the floors are up for; 0: down, no frames go out */
	unsigned int floor_hz;
	/* the last floors set, in Hz, and DISP's rate if set (disp_idle_khz) */
	unsigned long floor_mif;
	unsigned long floor_disp;
	unsigned long disp_rate;
	/* drops the floors once no frame has gone out for floor_hold_ms */
	struct delayed_work floor_work;

	/* the link and panel, for rate switching; NULL: 60 Hz only */
	struct gs_dsim *dsim;
	/* highest rate offered, and the one the panel runs at */
	unsigned int max_hz;
	unsigned int hz;

	/* panel asleep (screen off); shutting down */
	bool panel_asleep;
	bool going_down;

	/*
	 * Protects TRIG_CON, INT_EN_EXTRA and the fields below. Taken inside
	 * dc->lock and inside DRM's vbl_lock (enable_vblank), never around
	 * either.
	 */
	spinlock_t trig_lock;
	/* DECON's trigger masked: no frames go out */
	bool trigger_masked;
	/* DRM has vblank on; it comes from the TE interrupt, seen since */
	bool vblank_on;
	bool te_vblank;
	bool te_seen;
	/* the TE interrupt runs with the trigger masked (probe self-test) */
	bool te_ok;
	unsigned int te_storm;
	ktime_t te_storm_start;
	u64 te_count;
	/* trigger unmasked after it was masked */
	u64 arms;
	/* DECON TIME_OUT or RESOURCE_CONFLICT */
	u64 decon_errors;

	/* the frame done count, for waiting on the next frame */
	wait_queue_head_t frame_wq;
	unsigned int fd_seq;

	/* protects everything below */
	spinlock_t lock;
	struct drm_pending_vblank_event *event;
	bool flip_pending;
	/* Capture only the black wake frame and the first plane after enable. */
	enum { WAKE_IDLE, WAKE_BLACK, WAKE_NEXT, WAKE_PLANE, WAKE_LATCHED } wake;
	dma_addr_t scanout;
	/* DPP0's format and AFBC bits of RDMA_IN_CTRL_0 */
	u32 dma_ctrl;
	u32 flip_mask;
	struct gs_dqe dqe;
	struct delayed_work flip_timeout;
	/* a commit between atomic_begin and atomic_flush; CRTC on */
	bool committing;
	bool active;
	/* last floor raise, update request or frame done */
	ktime_t last_busy;

	u64 fs_count;
	u64 fd_count;
	/* between a frame start and its frame done */
	bool in_flight;
	/* DSIM underruns, counted at frame done */
	u64 underruns;
	/* frames whose AFBC buffer DPP0 could not decode */
	u64 afbc_errors;
	/* a frame checksum is read at each frame done */
	bool crc_on;
	u64 flips;
	u64 flip_timeouts;
	/* flips completed at frame done, i.e. after a late latch */
	u64 flips_late;
	/* from arming the page flip event to sending it */
	ktime_t flip_armed;
	u64 flip_latency_us_sum;
	u32 flip_latency_us_max;
	u64 flip_latency_n;
	ktime_t start;
	u32 frame_count_start;
	unsigned int storm;
	ktime_t storm_start;
	bool kms;
};

static inline struct gs_decon *drm_to_decon(struct drm_device *drm)
{
	return container_of(drm, struct gs_decon, drm);
}

static void gs_decon_dump(struct gs_decon *dc)
{
	static const struct {
		const char *name;
		bool dma;
		u32 offset;
	} regs[] = {
		{ "VERSION", false, DECON_VERSION },
		{ "FRAME_COUNT", false, DECON_FRAME_COUNT },
		{ "GLOBAL_CON", false, DECON_GLOBAL_CON },
		{ "TRIG_CON", false, DECON_TRIG_CON },
		{ "HW_TE_CNT", false, DECON_HW_TE_CNT },
		{ "SHD_REG_UP_REQ", false, DECON_SHD_REG_UP_REQ },
		{ "INT_EN", false, DECON_INT_EN },
		{ "INT_EN_EXTRA", false, DECON_INT_EN_EXTRA },
		{ "INT_PEND", false, DECON_INT_PEND },
		{ "INT_PEND_EXTRA", false, DECON_INT_PEND_EXTRA },
		{ "BLD_BG_SIZE", false, DECON_BLD_BG_IMG_SIZE_PRI },
		{ "RDMA_ENABLE", true, RDMA_ENABLE },
		{ "RDMA_IN_CTRL_0", true, RDMA_IN_CTRL_0 },
		{ "RDMA_SRC_SIZE", true, RDMA_SRC_SIZE },
		{ "RDMA_SRC_OFFSET", true, RDMA_SRC_OFFSET },
		{ "RDMA_IMG_SIZE", true, RDMA_IMG_SIZE },
		{ "RDMA_BASEADDR", true, RDMA_BASEADDR_Y8 },
		{ "RDMA_BASEADDR*", true, RDMA_BASEADDR_Y8 + DMA_SHD_OFFSET },
		{ "RDMA_STRIDE_1", true, RDMA_SRC_STRIDE_1 },
		{ "RDMA_RECOVERY", true, RDMA_RECOVERY_CTRL },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u32 offset = regs[i].offset;

		if (regs[i].dma && offset == RDMA_IMG_SIZE)
			offset = dc->soc->image_size_reg;
		if (regs[i].dma && offset == RDMA_SRC_OFFSET)
			offset = dc->soc->source_offset_reg;
		dev_info(dc->dev, "%-15s = 0x%08x\n", regs[i].name,
			 readl((regs[i].dma ? dc->dma : dc->regs) + offset));
	}
	if (dc->soc->separate_source_height)
		dev_info(dc->dev, "RDMA_SRC_HEIGHT = 0x%08x\n",
			 readl(dc->dma + RDMA_SRC_HEIGHT_G4));
}

/*
 * Checks that the pipeline is the one this driver knows how to drive:
 * DECON on in command mode, DPP0 scanning a linear 8888 buffer, full
 * screen, from the reserved boot framebuffer.
 */
static int gs_decon_check_boot_state(struct gs_decon *dc)
{
	const u32 run = GLOBAL_CON_OPERATION_MODE_CMD | GLOBAL_CON_DECON_EN |
			GLOBAL_CON_DECON_EN_F;
	u32 global = readl(dc->regs + DECON_GLOBAL_CON);
	u32 size = readl(dc->dma + dc->soc->image_size_reg);
	u32 src = readl(dc->dma + RDMA_SRC_SIZE);
	u32 addr = readl(dc->dma + RDMA_BASEADDR_Y8);
	u32 source_width, source_height;

	if ((global & run) != run) {
		dev_err(dc->dev, "DECON is not running in command mode (GLOBAL_CON 0x%08x)\n",
			global);
		return -ENODEV;
	}

	dc->width = size & 0x3fff;
	dc->height = (size >> 16) & 0x3fff;
	if (dc->soc->separate_source_height) {
		source_width = src & 0xffffff;
		source_height = readl(dc->dma + RDMA_SRC_HEIGHT_G4) & 0xffffff;
	} else {
		source_width = src & 0xffff;
		source_height = src >> 16;
	}
	/* the source width is the stride in pixels */
	dc->pitch = source_width * 4;
	if (dc->width != dc->soc->modes[0].hdisplay ||
	    dc->height != dc->soc->modes[0].vdisplay ||
	    source_height != dc->height || dc->pitch < dc->width * 4) {
		dev_err(dc->dev, "unexpected scanout size %ux%u (source %ux%u)\n",
			dc->width, dc->height, source_width, source_height);
		return -ENODEV;
	}

	if (addr != dc->boot_fb.start ||
	    resource_size(&dc->boot_fb) < (resource_size_t)dc->pitch * dc->height) {
		dev_err(dc->dev, "DPP0 scans 0x%08x, not the boot framebuffer %pR\n",
			addr, &dc->boot_fb);
		return -ENODEV;
	}

	return 0;
}

static void gs_decon_storm_check(struct gs_decon *dc)
{
	ktime_t now = ktime_get();

	if (ktime_ms_delta(now, dc->storm_start) >= 1000) {
		dc->storm_start = now;
		dc->storm = 0;
	}
	if (++dc->storm > GS_DECON_IRQ_STORM) {
		dev_err(dc->dev, "frame interrupt storm, disabling the interrupts\n");
		disable_irq_nosync(dc->irq_fs);
		disable_irq_nosync(dc->irq_fd);
	}
}

/* Trigger */

/* What the frames parameter asks for, as far as this DECON can do it. */
static unsigned int gs_decon_frames(struct gs_decon *dc)
{
	unsigned int mode = READ_ONCE(frames);

	if (!dc->soc->frames_on_change || !dc->kms ||
	    READ_ONCE(dc->going_down))
		return GS_DECON_FRAMES_TE;
	if (mode >= GS_DECON_FRAMES_CHANGE && !READ_ONCE(dc->te_ok))
		return GS_DECON_FRAMES_VBLANK;

	return min_t(unsigned int, mode, GS_DECON_FRAMES_CHANGE);
}

/*
 * With the trigger masked DECON sends no frames, and so reads no memory;
 * it stays enabled (GLOBAL_CON untouched), as the bootloader leaves it.
 * Masking takes effect at the next TE pulse: a frame already started goes
 * out whole. dc->trig_lock is held.
 */
static void gs_decon_set_trigger(struct gs_decon *dc, bool run)
{
	u32 val = readl(dc->regs + DECON_TRIG_CON);

	lockdep_assert_held(&dc->trig_lock);

	if (run) {
		val &= ~TRIG_CON_HW_TRIG_MASK_DECON;
		if (dc->soc->start_hw_trigger)
			val |= TRIG_CON_HW_TRIG_EN;
		if (dc->trigger_masked)
			dc->arms++;
	} else {
		val |= TRIG_CON_HW_TRIG_MASK_DECON;
	}
	writel(val, dc->regs + DECON_TRIG_CON);
	WRITE_ONCE(dc->trigger_masked, !run);
}

static void gs_decon_run_trigger(struct gs_decon *dc, bool run)
{
	unsigned long flags;

	spin_lock_irqsave(&dc->trig_lock, flags);
	if (dc->trigger_masked == run)
		gs_decon_set_trigger(dc, run);
	spin_unlock_irqrestore(&dc->trig_lock, flags);
}

/* The TE rising edge interrupt, on the "extra" line. dc->trig_lock is held. */
static void gs_decon_set_te_irq(struct gs_decon *dc, bool on)
{
	u32 extra = readl(dc->regs + DECON_INT_EN_EXTRA);
	u32 en = readl(dc->regs + DECON_INT_EN);

	if (on) {
		writel(EXTRA_TE_RISE, dc->regs + DECON_INT_PEND_EXTRA);
		dc->te_seen = false;
		writel(extra | EXTRA_TE_RISE, dc->regs + DECON_INT_EN_EXTRA);
		writel(en | INT_EN_EXTRA, dc->regs + DECON_INT_EN);
		return;
	}

	extra &= ~EXTRA_TE_RISE;
	writel(extra, dc->regs + DECON_INT_EN_EXTRA);
	if (!extra && !(dc->int_en_boot & INT_EN_EXTRA))
		writel(en & ~INT_EN_EXTRA, dc->regs + DECON_INT_EN);
}

/*
 * A shadow update was requested: let the next TE pulse start a frame.
 * dc->lock is held.
 */
static void gs_decon_arm_locked(struct gs_decon *dc)
{
	spin_lock(&dc->trig_lock);
	if (dc->trigger_masked)
		gs_decon_set_trigger(dc, true);
	spin_unlock(&dc->trig_lock);
}

/*
 * After a frame start or done: with nothing left to send, mask the trigger
 * so the next TE pulse sends nothing; unless frames on every TE are wanted,
 * or vblank is on and comes from the frames. dc->lock is held.
 */
static void gs_decon_disarm_locked(struct gs_decon *dc)
{
	unsigned int mode = gs_decon_frames(dc);

	if (mode == GS_DECON_FRAMES_TE || dc->flip_pending)
		return;

	spin_lock(&dc->trig_lock);
	if (!dc->trigger_masked && (!dc->vblank_on || dc->te_vblank))
		gs_decon_set_trigger(dc, false);
	spin_unlock(&dc->trig_lock);
}

/*
 * Whether this frame start is a vblank DRM has not been told of yet: with
 * vblank from frame starts, always; from TE, only if the TE interrupt that
 * started the frame is still pending (take it now, so the flip completed
 * here gets its time), or came before the interrupt was on. dc->lock is
 * held.
 */
static bool gs_decon_fs_vblank(struct gs_decon *dc)
{
	bool vblank = true;

	spin_lock(&dc->trig_lock);
	if (dc->te_vblank) {
		if (readl(dc->regs + DECON_INT_PEND_EXTRA) & EXTRA_TE_RISE) {
			writel(EXTRA_TE_RISE, dc->regs + DECON_INT_PEND_EXTRA);
			dc->te_count++;
		} else if (dc->te_seen) {
			vblank = false;
		}
		dc->te_seen = true;
	}
	spin_unlock(&dc->trig_lock);

	return vblank;
}

static void gs_decon_send_event_locked(struct gs_decon *dc)
{
	struct drm_device *drm = &dc->drm;

	if (!dc->event)
		return;

	spin_lock(&drm->event_lock);
	drm_crtc_send_vblank_event(&dc->crtc, dc->event);
	spin_unlock(&drm->event_lock);
	drm_crtc_vblank_put(&dc->crtc);
	dc->event = NULL;
}

/* The new address is in use: complete the flip. dc->lock is held. */
static void gs_decon_flip_done_locked(struct gs_decon *dc, bool late)
{
	if (unlikely(dc->wake == WAKE_BLACK || dc->wake == WAKE_PLANE)) {
		gs_dsim_wake_event(dc->dsim, GS_WAKE_LATCH, late);
		if (dc->wake == WAKE_PLANE)
			dc->wake = WAKE_LATCHED;
	}
	dc->flip_pending = false;
	dc->flips++;
	if (late)
		dc->flips_late++;

	if (dc->event) {
		u32 us = ktime_us_delta(ktime_get(), dc->flip_armed);

		dc->flip_latency_us_sum += us;
		dc->flip_latency_n++;
		dc->flip_latency_us_max = max(dc->flip_latency_us_max, us);
		cancel_delayed_work(&dc->flip_timeout);
	}
	gs_decon_send_event_locked(dc);
}

/* Whether DECON has taken the requested update, polling up to @poll_us. */
static bool gs_decon_flip_latched(struct gs_decon *dc, unsigned int poll_us)
{
	u32 req;

	if (!poll_us)
		return !(readl(dc->regs + DECON_SHD_REG_UP_REQ) &
			 dc->flip_mask);

	return !readl_poll_timeout_atomic(dc->regs + DECON_SHD_REG_UP_REQ, req,
					  !(req & dc->flip_mask), 1, poll_us);
}

static irqreturn_t gs_decon_fs_irq(int irq, void *data)
{
	struct gs_decon *dc = data;
	u32 pend = readl(dc->regs + DECON_INT_PEND);

	if (!(pend & INT_PEND_FRAME_START))
		return IRQ_NONE;

	/* write-one-to-clear, only our bit */
	writel(INT_PEND_FRAME_START, dc->regs + DECON_INT_PEND);

	spin_lock(&dc->lock);
	dc->fs_count++;
	if (unlikely(dc->wake == WAKE_BLACK || dc->wake == WAKE_PLANE))
		gs_dsim_wake_event(dc->dsim, GS_WAKE_START, dc->fs_count);
	dc->in_flight = true;
	gs_decon_storm_check(dc);

	if (dc->kms) {
		if (gs_decon_fs_vblank(dc))
			drm_crtc_handle_vblank(&dc->crtc);

		/*
		 * The request bits clear once the new registers are in use,
		 * as this frame starts. Complete the flip at the vblank that
		 * latched it, as other drivers do; a request made after the
		 * latch waits for the next frame.
		 */
		if (dc->flip_pending &&
		    gs_decon_flip_latched(dc, GS_DECON_LATCH_POLL_US))
			gs_decon_flip_done_locked(dc, false);
		/* as Google's driver masks once the flip is done */
		gs_decon_disarm_locked(dc);
	}
	spin_unlock(&dc->lock);

	return IRQ_HANDLED;
}

static irqreturn_t gs_decon_fd_irq(int irq, void *data)
{
	struct gs_decon *dc = data;
	u32 pend = readl(dc->regs + DECON_INT_PEND);

	if (!(pend & INT_PEND_FRAME_DONE))
		return IRQ_NONE;

	writel(INT_PEND_FRAME_DONE, dc->regs + DECON_INT_PEND);

	spin_lock(&dc->lock);
	dc->fd_count++;
	dc->in_flight = false;
	dc->last_busy = ktime_get();
	WRITE_ONCE(dc->fd_seq, dc->fd_seq + 1);
	if (dc->crc_on) {
		u32 crcs[] = {
			readl(dc->dsimif + DSIMIF_CRC_DATA_R),
			readl(dc->dsimif + DSIMIF_CRC_DATA_G),
			readl(dc->dsimif + DSIMIF_CRC_DATA_B),
		};

		drm_crtc_add_crc_entry(&dc->crtc, true, dc->fd_seq, crcs);
	}
	if (dc->dma_ctrl & IDMA_AFBC_EN) {
		u32 irq = readl(dc->dma + RDMA_IRQ) &
			  (IDMA_FBC_ERR_IRQ | IDMA_RECOVERY_TRG_IRQ |
			   IDMA_CONFIG_ERR_IRQ);

		if (unlikely(irq)) {
			writel(readl(dc->dma + RDMA_IRQ) & (irq | 0xffff),
			       dc->dma + RDMA_IRQ);
			dc->afbc_errors++;
			dev_warn_ratelimited(dc->dev, "AFBC read: RDMA_IRQ 0x%08x\n",
					     irq);
		}
	}
	if (dc->dsim && gs_dsim_take_underrun(dc->dsim))
		dc->underruns++;
	if (dc->kms) {
		/* a latch the frame start interrupt missed: don't wait a frame more */
		if (dc->flip_pending && gs_decon_flip_latched(dc, 0))
			gs_decon_flip_done_locked(dc, true);
		gs_decon_disarm_locked(dc);
	}
	if (unlikely(dc->wake == WAKE_BLACK || dc->wake == WAKE_LATCHED)) {
		gs_dsim_wake_event(dc->dsim, GS_WAKE_DONE, dc->fd_seq);
		if (dc->wake == WAKE_LATCHED)
			dc->wake = WAKE_IDLE;
	}
	spin_unlock(&dc->lock);
	wake_up(&dc->frame_wq);

	return IRQ_HANDLED;
}

/* Reads of INT_PEND_EXTRA per interrupt, for a TE pulse during the clear. */
#define GS_DECON_EXTRA_PASSES		3

/*
 * TE pulses, and DECON's own error reports, on the "extra" line. Under
 * dc->lock, as the frame start interrupt, which may take a TE pulse too:
 * a flip completed there then always sees this vblank counted.
 */
static irqreturn_t gs_decon_extra_irq(int irq, void *data)
{
	struct gs_decon *dc = data;
	bool vblank = false, storm = false, hit = false;
	u32 pend, seen = 0;
	ktime_t now;
	int i;

	spin_lock(&dc->lock);
	spin_lock(&dc->trig_lock);
	for (i = 0; i < GS_DECON_EXTRA_PASSES; i++) {
		pend = readl(dc->regs + DECON_INT_PEND_EXTRA);
		if (!pend && (i || !(readl(dc->regs + DECON_INT_PEND) & INT_PEND_EXTRA)))
			break;
		/* write-one-to-clear: the sources, then their summary bit */
		writel(pend, dc->regs + DECON_INT_PEND_EXTRA);
		writel(INT_PEND_EXTRA, dc->regs + DECON_INT_PEND);
		seen |= pend;
		hit = true;
	}
	if (!hit) {
		spin_unlock(&dc->trig_lock);
		spin_unlock(&dc->lock);
		return IRQ_NONE;
	}

	if (seen & EXTRA_TE_RISE) {
		dc->te_count++;
		dc->te_seen = true;
		vblank = dc->te_vblank;
	}
	if (seen & (EXTRA_TIME_OUT | EXTRA_RESOURCE_CONFLICT)) {
		dc->decon_errors++;
		dev_warn_ratelimited(dc->dev, "DECON INT_PEND_EXTRA 0x%08x\n",
				     seen);
	}

	now = ktime_get();
	if (ktime_ms_delta(now, dc->te_storm_start) >= 1000) {
		dc->te_storm_start = now;
		dc->te_storm = 0;
	}
	if (++dc->te_storm > GS_DECON_IRQ_STORM) {
		dev_err(dc->dev, "TE interrupt storm, vblank from frame start from now on\n");
		disable_irq_nosync(dc->irq_extra);
		gs_decon_set_te_irq(dc, false);
		WRITE_ONCE(dc->te_ok, false);
		WRITE_ONCE(dc->te_vblank, false);
		/* a vblank user now needs the frames */
		if (dc->vblank_on && dc->trigger_masked) {
			gs_decon_set_trigger(dc, true);
			storm = true;
		}
		vblank = false;
	}
	spin_unlock(&dc->trig_lock);

	if (vblank && dc->kms)
		drm_crtc_handle_vblank(&dc->crtc);
	spin_unlock(&dc->lock);
	if (storm)
		mod_delayed_work(system_wq, &dc->floor_work, 0);

	return IRQ_HANDLED;
}

static void gs_decon_flip_timeout(struct work_struct *work)
{
	struct gs_decon *dc = container_of(to_delayed_work(work),
					   struct gs_decon, flip_timeout);
	unsigned long flags;

	spin_lock_irqsave(&dc->lock, flags);
	/*
	 * The work can have started as its flip completed, and wait here while
	 * the next one is requested: that one has just begun.
	 */
	if (dc->flip_pending && dc->event &&
	    ktime_ms_delta(ktime_get(), dc->flip_armed) >= GS_DECON_FLIP_TIMEOUT_MS / 2) {
		dc->flip_pending = false;
		dc->flip_timeouts++;
		if (dc->wake == WAKE_BLACK || dc->wake == WAKE_PLANE) {
			gs_dsim_wake_event(dc->dsim, GS_WAKE_TIMEOUT, -ETIMEDOUT);
			dc->wake = WAKE_IDLE;
		}
		dev_warn_ratelimited(dc->dev,
				     "flip not taken in %u ms (no TE?), SHD_REG_UP_REQ 0x%08x\n",
				     GS_DECON_FLIP_TIMEOUT_MS,
				     readl(dc->regs + DECON_SHD_REG_UP_REQ));
		spin_lock(&dc->drm.event_lock);
		if (dc->event) {
			drm_crtc_send_vblank_event(&dc->crtc, dc->event);
			dc->event = NULL;
			spin_unlock(&dc->drm.event_lock);
			spin_unlock_irqrestore(&dc->lock, flags);
			drm_crtc_vblank_put(&dc->crtc);
			return;
		}
		spin_unlock(&dc->drm.event_lock);
	}
	spin_unlock_irqrestore(&dc->lock, flags);
}

#define GS_DMA_CTRL_MASK	(IDMA_IMG_FORMAT | IDMA_AFBC_EN)

/* RDMA_IN_CTRL_0's format and AFBC bits for a framebuffer */
static u32 gs_decon_dma_ctrl(const struct drm_framebuffer *fb)
{
	u32 format = GS_DMA_XRGB8888;

	if (gs_dqe_10bit(fb->format->format))
		format = GS_DMA_BGRA1010102;
	else if (fb->format->format == DRM_FORMAT_XBGR8888)
		format = GS_DMA_XBGR8888;

	return FIELD_PREP(IDMA_IMG_FORMAT, format) |
	       (drm_is_afbc(fb->modifier) ? IDMA_AFBC_EN : 0);
}

/*
 * Asks DECON to take the staged registers (DPP0, and DQE with @color) at
 * the next frame start, and lets that frame go out. The caller holds
 * dc->lock.
 */
static void gs_decon_request_locked(struct gs_decon *dc, bool color)
{
	dc->flip_mask = dc->soc->shadow_update_mask;
	if (color)
		dc->flip_mask |= GS_DQE_SHADOW;
	if (color && dc->dqe.cgc_pending) {
		dc->flip_mask |= GS_CGC_SHADOW;
		dc->dqe.cgc_pending = false;
	}
	writel(readl(dc->regs + DECON_SHD_REG_UP_REQ) | dc->flip_mask,
	       dc->regs + DECON_SHD_REG_UP_REQ);
	dc->flip_pending = true;
	dc->last_busy = ktime_get();
	/* every update, DQE and color only ones included, sends a frame */
	gs_decon_arm_locked(dc);
}

static void gs_decon_set_scanout_locked(struct gs_decon *dc, dma_addr_t addr,
					u32 pitch, u32 ctrl, bool color)
{
	/* Switch format and address in the same shadow update. */
	if (dc->dma_ctrl != ctrl) {
		u32 val = readl(dc->dma + RDMA_IN_CTRL_0);
		u32 recovery = 0;

		val &= ~GS_DMA_CTRL_MASK;
		writel(val | ctrl, dc->dma + RDMA_IN_CTRL_0);
		/* a millisecond, as Google's driver */
		if (ctrl & IDMA_AFBC_EN)
			recovery = IDMA_RECOVERY_EN |
				   FIELD_PREP(IDMA_RECOVERY_NUM,
					      READ_ONCE(disp_floor_khz[1]));
		if (dc->soc->afbc)
			writel(recovery, dc->dma + RDMA_RECOVERY_CTRL);
		dc->dma_ctrl = ctrl;
	}
	if (ctrl & IDMA_AFBC_EN)
		writel(lower_32_bits(addr), dc->dma + RDMA_BASEADDR_C8);

	/* G4's source width includes row padding, in pixels, not bytes. */
	if (dc->soc->padded_pitch)
		writel(pitch / 4, dc->dma + RDMA_SRC_SIZE);
	writel(lower_32_bits(addr), dc->dma + RDMA_BASEADDR_Y8);
	dc->scanout = addr;
	gs_decon_request_locked(dc, color);
}

/* Floors */

/*
 * Floors for frames at @hz, or none for @hz 0. A floor, not a rate: others
 * may vote higher. The clock core leaves a clock that already runs at or
 * above the floor alone, and dropping the floor changes nothing either; the
 * rate stays until someone sets another, on MIF its devfreq driver. Only
 * with disp_idle_khz does this driver set DISP's rate itself, which nothing
 * else uses. dc->floor_lock is held.
 */
static void gs_decon_apply_floors(struct gs_decon *dc, unsigned int hz)
{
	unsigned int i = hz > GS_DECON_BOOT_HZ;
	bool on = hz && (i || dc->soc->floors_60hz);
	unsigned long mif = on ? READ_ONCE(mif_floor_khz[i]) * 1000UL : 0;
	unsigned long disp = on ? READ_ONCE(disp_floor_khz[i]) * 1000UL : 0;
	unsigned long idle = 0, rate = 0;
	int ret;

	lockdep_assert_held(&dc->floor_lock);

	if (dc->disp && dc->soc->frames_on_change)
		idle = READ_ONCE(disp_idle_khz) * 1000UL;
	if (idle) {
		rate = max(disp, idle);
		disp = 0;
	}

	dc->floor_hz = hz;
	if (mif == dc->floor_mif && disp == dc->floor_disp &&
	    rate == dc->disp_rate)
		return;

	if (mif != dc->floor_mif) {
		ret = clk_set_min_rate(dc->mif, mif);
		if (ret)
			dev_warn(dc->dev, "MIF floor %lu Hz: %d\n", mif, ret);
		/*
		 * Without MIF devfreq nothing else votes on MIF, so it would
		 * stay at the 120 Hz floor after every 120 Hz stint.
		 */
		if (!mif && !dc->soc->mif_devfreq && dc->mif_rest &&
		    clk_get_rate(dc->mif) > dc->mif_rest) {
			ret = clk_set_rate(dc->mif, dc->mif_rest);
			if (ret)
				dev_warn(dc->dev, "MIF back to %lu Hz: %d\n",
					 dc->mif_rest, ret);
		}
		dc->floor_mif = mif;
	}

	/* raise DISP's rate before dropping its floor, and the reverse */
	if (rate && rate != dc->disp_rate) {
		ret = clk_set_rate(dc->disp, rate);
		if (ret)
			dev_warn(dc->dev, "DISP at %lu Hz: %d\n", rate, ret);
	}
	if (disp != dc->floor_disp) {
		ret = clk_set_min_rate(dc->disp, disp);
		if (ret)
			dev_warn(dc->dev, "DISP floor %lu Hz: %d\n", disp, ret);
		dc->floor_disp = disp;
	}
	if (!rate && dc->disp_rate) {
		/* disp_idle_khz turned off: back to the boot rate */
		ret = clk_set_rate(dc->disp, dc->disp_boot);
		if (ret)
			dev_warn(dc->dev, "DISP back at %lu Hz: %d\n",
				 dc->disp_boot, ret);
	}
	dc->disp_rate = rate;

	dev_dbg(dc->dev, "floors for %u Hz: MIF %lu Hz, DISP %lu Hz\n", hz,
		clk_get_rate(dc->mif), clk_get_rate(dc->disp));
}

/* Floors for frames on every TE, from probe and on the way out. */
static void gs_decon_floors_up(struct gs_decon *dc)
{
	mutex_lock(&dc->floor_lock);
	gs_decon_apply_floors(dc, dc->hz);
	mutex_unlock(&dc->floor_lock);
}

/* The floor work drops the floors once no frame went out for a while. */
static void gs_decon_queue_floor_work(struct gs_decon *dc)
{
	if (dc->soc->frames_on_change)
		queue_delayed_work(system_wq, &dc->floor_work,
				   msecs_to_jiffies(READ_ONCE(floor_hold_ms)));
}

/*
 * Frames at @hz are about to go out: the floors up first, process
 * context. They go down again from the floor work.
 */
static void gs_decon_floors_busy(struct gs_decon *dc, unsigned int hz)
{
	unsigned long flags;

	spin_lock_irqsave(&dc->lock, flags);
	dc->last_busy = ktime_get();
	spin_unlock_irqrestore(&dc->lock, flags);

	mutex_lock(&dc->floor_lock);
	gs_decon_apply_floors(dc, hz);
	mutex_unlock(&dc->floor_lock);

	gs_decon_queue_floor_work(dc);
}

/* The floor work looks again at most this often. */
#define GS_DECON_FLOOR_POLL_MIN_MS	10

/*
 * Drops the floors when no frame goes out or is about to, and none went
 * out for floor_hold_ms (with frame_floors), or the CRTC is off. Until
 * then it raises them if something sent frames without them (the vblank
 * fallback) and looks again later, unless frames run on every TE with the
 * CRTC on (or floors are wanted for as long as it is on): the CRTC disable
 * brings it back then.
 */
static void gs_decon_floor_work(struct work_struct *work)
{
	struct gs_decon *dc = container_of(to_delayed_work(work),
					   struct gs_decon, floor_work);
	unsigned int hold = READ_ONCE(floor_hold_ms);
	bool per_frame = READ_ONCE(frame_floors);
	bool masked, active, idle;
	unsigned long flags;
	s64 since;

	mutex_lock(&dc->floor_lock);
	spin_lock_irqsave(&dc->lock, flags);
	since = ktime_ms_delta(ktime_get(), dc->last_busy);
	masked = READ_ONCE(dc->trigger_masked);
	active = READ_ONCE(dc->active);
	idle = masked && !dc->in_flight && !dc->flip_pending &&
	       !dc->committing && (per_frame ? since >= hold : !active);
	spin_unlock_irqrestore(&dc->lock, flags);

	if (idle)
		gs_decon_apply_floors(dc, 0);
	else if (!dc->floor_hz)
		gs_decon_apply_floors(dc, READ_ONCE(dc->hz));
	mutex_unlock(&dc->floor_lock);

	if (idle || (!masked && gs_decon_frames(dc) == GS_DECON_FRAMES_TE) ||
	    (!per_frame && active))
		return;

	if (since >= 0 && since < hold)
		hold -= since;
	queue_delayed_work(system_wq, &dc->floor_work,
			   msecs_to_jiffies(max(hold, GS_DECON_FLOOR_POLL_MIN_MS)));
}

/*
 * Scans out the boot framebuffer, cleared to black, so that no buffer
 * DRM is about to free is still being read. Waits until DECON has taken
 * the new address, or two frames at 60 Hz.
 */
static void gs_decon_park(struct gs_decon *dc)
{
	size_t size = (size_t)dc->pitch * dc->height;
	unsigned long flags;
	void *fb;
	u32 val;

	if (dc->scanout == dc->boot_fb.start)
		return;

	fb = memremap(dc->boot_fb.start, size, MEMREMAP_WC);
	if (fb) {
		memset(fb, 0, size);
		memunmap(fb);
	}

	/* floors and request under floor_lock: the floor work can't step in */
	mutex_lock(&dc->floor_lock);
	gs_decon_apply_floors(dc, dc->hz);
	spin_lock_irqsave(&dc->lock, flags);
	gs_decon_set_scanout_locked(dc, dc->boot_fb.start, dc->pitch,
				    FIELD_PREP(IDMA_IMG_FORMAT, GS_DMA_XRGB8888),
				    gs_dqe_update(&dc->dqe, NULL, false));
	spin_unlock_irqrestore(&dc->lock, flags);
	mutex_unlock(&dc->floor_lock);
	gs_decon_queue_floor_work(dc);

	if (readl_poll_timeout(dc->regs + DECON_SHD_REG_UP_REQ, val,
			       !(val & dc->flip_mask), 1000, 40000))
		dev_warn(dc->dev, "boot framebuffer not taken yet\n");
}

/* Refresh rate */

static int gs_decon_wait_frame_done_from(struct gs_decon *dc, unsigned int seq)
{
	if (wait_event_timeout(dc->frame_wq, READ_ONCE(dc->fd_seq) != seq,
			       msecs_to_jiffies(GS_DECON_FRAME_DONE_TIMEOUT_MS)))
		return 0;

	dev_warn_ratelimited(dc->dev, "no frame done in %u ms\n",
			     GS_DECON_FRAME_DONE_TIMEOUT_MS);
	return -ETIMEDOUT;
}

static int gs_decon_wait_frame_done(struct gs_decon *dc)
{
	return gs_decon_wait_frame_done_from(dc, READ_ONCE(dc->fd_seq));
}

/*
 * Waits until no frame is going out: for the frame done of one that is,
 * or of the next one while the trigger runs. With the trigger masked and
 * nothing in flight nothing goes out, and there is no frame to wait for.
 */
static void gs_decon_wait_idle(struct gs_decon *dc)
{
	unsigned long flags;
	unsigned int seq;
	bool quiet;

	/* the frame done count with the state, so its frame done can't slip by */
	spin_lock_irqsave(&dc->lock, flags);
	quiet = READ_ONCE(dc->trigger_masked) && !dc->in_flight &&
		!dc->flip_pending;
	seq = dc->fd_seq;
	spin_unlock_irqrestore(&dc->lock, flags);

	if (!quiet)
		gs_decon_wait_frame_done_from(dc, seq);
}

/*
 * Switches the panel and the link to @hz (DISPLAY-PLAN.md D5.2): floors
 * up first, then, right after a frame has gone out, the DSIM timers and
 * the panel's rate set, which it takes at its next frame; floors down last.
 * Called from the commit tail. On failure everything stays at the old rate.
 */
static void gs_decon_set_rate(struct gs_decon *dc, unsigned int hz)
{
	unsigned int old = dc->hz;
	int ret;

	if (!dc->dsim || hz == old)
		return;

	gs_decon_floors_busy(dc, max(hz, old));

	gs_decon_wait_idle(dc);
	ret = gs_dsim_set_refresh_rate(dc->dsim, hz);
	if (ret) {
		dev_err(dc->dev, "staying at %u Hz: %d\n", old, ret);
		gs_decon_floors_busy(dc, old);
		return;
	}
	WRITE_ONCE(dc->hz, hz);

	gs_decon_floors_busy(dc, hz);

	dev_info(dc->dev, "%u Hz\n", hz);
}

/* Tensor G4 leaves refresh masked; start it only after the IRQs are ready. */
static void gs_decon_start_boot_trigger(struct gs_decon *dc)
{
	const u32 mask = TRIG_CON_HW_TRIG_MASK_DECON | TRIG_CON_HW_TRIG_EN;

	if (!dc->soc->start_hw_trigger)
		return;

	dc->trig_con_boot = readl(dc->regs + DECON_TRIG_CON);
	if ((dc->trig_con_boot & mask) == TRIG_CON_HW_TRIG_EN)
		return;

	spin_lock_irq(&dc->trig_lock);
	gs_decon_set_trigger(dc, true);
	spin_unlock_irq(&dc->trig_lock);
	dc->trigger_started = true;
}

/* A measurement-only probe or a failed takeover must leave the handoff intact. */
static void gs_decon_restore_boot_trigger(struct gs_decon *dc)
{
	const u32 mask = TRIG_CON_HW_TRIG_MASK_DECON | TRIG_CON_HW_TRIG_EN;
	u32 val;

	if (!dc->trigger_started)
		return;

	spin_lock_irq(&dc->trig_lock);
	val = readl(dc->regs + DECON_TRIG_CON);
	val = (val & ~mask) | (dc->trig_con_boot & mask);
	writel(val, dc->regs + DECON_TRIG_CON);
	WRITE_ONCE(dc->trigger_masked, !!(val & TRIG_CON_HW_TRIG_MASK_DECON));
	spin_unlock_irq(&dc->trig_lock);
	dc->trigger_started = false;
}

/*
 * The CRTC has already turned vblank off. The GS201 hardware counter still
 * advances on TE while the frame trigger is masked. Observe one new edge
 * without starting a frame or changing interrupt ownership. The caller has
 * switched the link to 60 Hz. A timeout already spans a full frame.
 */
static int gs_decon_wait_sleep_te(void *data)
{
	struct gs_decon *dc = data;
	u32 before = readl(dc->regs + DECON_HW_TE_CNT);
	u32 now;

	return readl_poll_timeout(dc->regs + DECON_HW_TE_CNT, now,
				  (u16)now != (u16)before, 100, 20000);
}

/*
 * Screen off, after the black frame and the drop to 60 Hz: stop the
 * frames (screen_off >= 1), then display off, sleep in and reset
 * (screen_off >= 2). Undone by gs_decon_screen_on().
 */
static void gs_decon_screen_off(struct gs_decon *dc)
{
	unsigned int mode = READ_ONCE(screen_off);
	int ret;

	if (dc->going_down || !mode)
		return;

	/* the black frame has gone out */
	gs_decon_wait_idle(dc);
	gs_decon_run_trigger(dc, false);

	if (mode < 2 || !dc->dsim || dc->hz != GS_DECON_BOOT_HZ)
		return;

	if (dc->soc == &gs201_decon_data && READ_ONCE(sleep_te))
		ret = gs_dsim_panel_sleep_sync(dc->dsim, gs_decon_wait_sleep_te, dc);
	else
		ret = gs_dsim_panel_sleep(dc->dsim);
	if (ret) {
		dev_err(dc->dev, "panel sleep failed: %d\n", ret);
		return;
	}
	WRITE_ONCE(dc->panel_asleep, true);
	sysfs_notify(&dc->dev->kobj, NULL, "panel_asleep");
	dev_dbg(dc->dev, "panel asleep\n");
}

/*
 * Cold init of a sleeping panel, one black frame, display on; or just let
 * frames run again: on every TE (@every_te, or with frames=0), or from the
 * next update on.
 */
static void gs_decon_screen_on(struct gs_decon *dc, bool every_te)
{
	bool wake = dc->panel_asleep;
	unsigned long flags;
	unsigned int seq;
	int ret, wait = -EALREADY;

	if (wake) {
		ret = gs_dsim_panel_wake(dc->dsim, false);
		if (ret) {
			/* still in reset: the next screen on tries again */
			dev_err(dc->dev, "panel cold init failed: %d\n", ret);
			wake = false;
		} else {
			spin_lock_irqsave(&dc->lock, flags);
			dc->wake = WAKE_BLACK;
			gs_dsim_wake_event(dc->dsim, GS_WAKE_BLACK, dc->hz);
			spin_unlock_irqrestore(&dc->lock, flags);
		}
	}

	if (every_te || gs_decon_frames(dc) == GS_DECON_FRAMES_TE) {
		if (READ_ONCE(dc->trigger_masked)) {
			gs_decon_floors_busy(dc, dc->hz);
			gs_decon_run_trigger(dc, true);
			if (wake)
				wait = gs_decon_wait_frame_done(dc);
		}
	} else if (wake) {
		/* the black frame the panel shows at display on */
		mutex_lock(&dc->floor_lock);
		gs_decon_apply_floors(dc, dc->hz);
		spin_lock_irqsave(&dc->lock, flags);
		gs_decon_request_locked(dc, false);
		gs_dsim_wake_event(dc->dsim, GS_WAKE_ARM, dc->flip_mask);
		seq = dc->fd_seq;
		spin_unlock_irqrestore(&dc->lock, flags);
		mutex_unlock(&dc->floor_lock);
		gs_decon_queue_floor_work(dc);
		wait = gs_decon_wait_frame_done_from(dc, seq);
	}

	if (wake) {
		spin_lock_irqsave(&dc->lock, flags);
		dc->wake = WAKE_IDLE;
		gs_dsim_wake_event(dc->dsim, GS_WAKE_WAIT, wait);
		spin_unlock_irqrestore(&dc->lock, flags);
		ret = gs_dsim_panel_wake(dc->dsim, true);
		if (ret) {
			dev_err(dc->dev, "panel display on failed: %d\n", ret);
		} else {
			spin_lock_irqsave(&dc->lock, flags);
			dc->wake = WAKE_NEXT;
			spin_unlock_irqrestore(&dc->lock, flags);
		}
		WRITE_ONCE(dc->panel_asleep, false);
		sysfs_notify(&dc->dev->kobj, NULL, "panel_asleep");
		dev_dbg(dc->dev, "panel awake\n");
	}
}

static unsigned int gs_decon_mode_hz(struct gs_decon *dc,
				     const struct drm_display_mode *mode)
{
	int i;

	for (i = 0; i < dc->soc->num_modes; i++)
		if (drm_mode_equal(mode, &dc->soc->modes[i]) &&
		    drm_mode_vrefresh(&dc->soc->modes[i]) <= dc->max_hz)
			return drm_mode_vrefresh(&dc->soc->modes[i]);

	return 0;
}

/* DRM */

static int gs_decon_plane_atomic_check(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct gs_decon *dc = drm_to_decon(plane->dev);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb = new->fb;
	dma_addr_t addr;
	int ret;

	if (!new->crtc || !fb)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	if (!crtc_state)
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(new, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret)
		return ret;

	/* G4 accepts padded RGB rows; older variants keep the boot layout. */
	if (fb->width != dc->width || fb->height != dc->height ||
	    new->src_x || new->src_y ||
	    (dc->soc->padded_pitch ?
	     (fb->pitches[0] < dc->width * 4 || fb->pitches[0] % 4 ||
	      fb->pitches[0] / 4 > 0xffffff) :
	     fb->pitches[0] != dc->pitch)) {
		drm_dbg_kms(plane->dev, "fb %ux%u pitch %u does not match %ux%u pitch %u\n",
			    fb->width, fb->height, fb->pitches[0],
			    dc->width, dc->height, dc->pitch);
		return -EINVAL;
	}

	/*
	 * A header and a full payload for every block. The headers themselves
	 * hold payload offsets that DPP0 follows, and only a DRM master can put
	 * them here.
	 */
	if (drm_is_afbc(fb->modifier)) {
		struct drm_gem_object *obj = drm_gem_fb_get_obj(fb, 0);
		size_t blocks = DIV_ROUND_UP(fb->width, AFBC_BLOCK) *
				DIV_ROUND_UP(fb->height, AFBC_BLOCK);
		size_t size = blocks * (AFBC_HEADER_SIZE +
					AFBC_BLOCK * AFBC_BLOCK * 4);

		if (fb->offsets[0] || !obj || obj->size < size) {
			drm_dbg_kms(plane->dev, "AFBC buffer under %zu bytes\n",
				    size);
			return -EINVAL;
		}
	}

	/* DPP0 takes a 32-bit address and the DPU SysMMU is bypassed. */
	addr = drm_fb_dma_get_gem_addr(fb, new, 0);
	if (upper_32_bits(addr))
		return -EINVAL;

	return 0;
}

static void gs_decon_plane_atomic_update(struct drm_plane *plane,
					 struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct gs_decon *dc = drm_to_decon(plane->dev);
	struct drm_crtc_state *crtc_state;
	unsigned long flags;
	bool color, ten;

	if (!new->fb || !new->visible)
		return;

	crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	ten = gs_dqe_10bit(new->fb->format->format);
	spin_lock_irqsave(&dc->lock, flags);
	color = gs_dqe_update(&dc->dqe, crtc_state, ten);
	gs_decon_set_scanout_locked(dc, drm_fb_dma_get_gem_addr(new->fb, new, 0),
				    new->fb->pitches[0],
				    gs_decon_dma_ctrl(new->fb), color);
	if (unlikely(dc->wake == WAKE_NEXT)) {
		dc->wake = WAKE_PLANE;
		gs_dsim_wake_event(dc->dsim, GS_WAKE_RATE, dc->hz);
		gs_dsim_wake_event(dc->dsim, GS_WAKE_PLANE, dc->flip_mask);
	}
	spin_unlock_irqrestore(&dc->lock, flags);
}

static void gs_decon_plane_atomic_disable(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	gs_decon_park(drm_to_decon(plane->dev));
}

static const struct drm_plane_helper_funcs gs_decon_plane_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = gs_decon_plane_atomic_check,
	.atomic_update = gs_decon_plane_atomic_update,
	.atomic_disable = gs_decon_plane_atomic_disable,
};

static const struct drm_plane_funcs gs_decon_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

/*
 * DPP0 takes RGB AFBC with 16x16 blocks and without the colour transform: a
 * YTR buffer gives decoder errors. The components are in memory order R, G, B,
 * A, so only XBGR8888 names a compressed buffer.
 */
static const u64 gs_decon_modifiers[] = {
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				AFBC_FORMAT_MOD_SPARSE),
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

static bool gs_decon_format_mod_supported(struct drm_plane *plane, u32 format,
					  u64 modifier)
{
	if (modifier == DRM_FORMAT_MOD_LINEAR)
		return true;

	return format == DRM_FORMAT_XBGR8888;
}

static const struct drm_plane_funcs gs_decon_afbc_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.format_mod_supported = gs_decon_format_mod_supported,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static const u32 gs_decon_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_XRGB2101010,
	DRM_FORMAT_ARGB2101010,
};

static int gs_decon_crtc_atomic_check(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old = drm_atomic_get_old_crtc_state(state, crtc);
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	unsigned int hz;

	if (new->color_mgmt_changed &&
	    (gs_dqe_check_lut(new->degamma_lut, true) ||
	     gs_dqe_check_lut(new->gamma_lut, false)))
		return -EINVAL;

	if (new->enable) {
		hz = gs_decon_mode_hz(dc, &new->mode);
		if (!hz)
			return -EINVAL;
		/* e.g. gs_dsim_cmd.allow_tx turned off */
		if (dc->dsim && hz != dc->hz &&
		    !gs_dsim_can_set_refresh_rate(dc->dsim, hz))
			return -EINVAL;

		/*
		 * The modes differ only in the rate, which the panel switches
		 * while running (atomic_begin): no modeset needed.
		 */
		if (new->mode_changed && old->enable && !new->connectors_changed)
			new->mode_changed = false;
	}

	/*
	 * Only a CRTC that scans out needs the primary plane. Compositors
	 * turn the screen off (DPMS) by detaching the plane together with
	 * ACTIVE=0, and closing a client's framebuffers detaches it too.
	 */
	if (!new->active)
		return 0;

	return drm_atomic_helper_check_crtc_primary_plane(new);
}

static void gs_decon_crtc_atomic_begin(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	unsigned int hz = drm_mode_vrefresh(&new->mode);
	unsigned long flags;

	/* the floors stay up until atomic_flush has requested the update */
	spin_lock_irqsave(&dc->lock, flags);
	dc->committing = true;
	spin_unlock_irqrestore(&dc->lock, flags);
	gs_decon_floors_busy(dc, max(hz, dc->hz));

	/* only called for an active CRTC (DRM_PLANE_COMMIT_ACTIVE_ONLY) */
	gs_decon_set_rate(dc, hz);
	gs_dqe_prepare(&dc->dqe, drm_atomic_get_old_crtc_state(state, crtc), new);
}

static void gs_decon_crtc_atomic_flush(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	struct drm_plane_state *plane = drm_atomic_get_new_plane_state(state, crtc->primary);
	unsigned long flags;

	/* LUT-only commits can omit the primary plane. */
	spin_lock_irqsave(&dc->lock, flags);
	if (!plane && gs_dqe_update(&dc->dqe, crtc->state, dc->dqe.ten_bit))
		gs_decon_request_locked(dc, true);
	dc->committing = false;
	dc->last_busy = ktime_get();

	if (!event)
		goto out;
	crtc->state->event = NULL;
	if (crtc->state->active && dc->flip_pending &&
	    !drm_crtc_vblank_get(crtc)) {
		/* completed by the frame start that takes the new address */
		WARN_ON(dc->event);
		dc->event = event;
		dc->flip_armed = ktime_get();
		mod_delayed_work(system_wq, &dc->flip_timeout,
				 msecs_to_jiffies(GS_DECON_FLIP_TIMEOUT_MS));
	} else {
		spin_lock(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, event);
		spin_unlock(&crtc->dev->event_lock);
	}
out:
	spin_unlock_irqrestore(&dc->lock, flags);
}

static void gs_decon_crtc_atomic_enable(struct drm_crtc *crtc,
					struct drm_atomic_commit *state)
{
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	int off_ms = READ_ONCE(vblank_off_ms);

	gs_decon_screen_on(dc, false);
	WRITE_ONCE(dc->active, true);
	/* vblank on may start frames (frames=1), before atomic_begin */
	if (dc->soc->frames_on_change)
		gs_decon_floors_busy(dc, dc->hz);

	/*
	 * With frames on change a vblank user costs TE interrupts only, but
	 * DRM's default keeps them for 5 s after each flip. No immediate
	 * disable: without a hardware counter that would lose vblanks.
	 */
	if (dc->soc->frames_on_change && off_ms > 0) {
		const struct drm_vblank_crtc_config config = {
			.offdelay_ms = off_ms,
		};

		drm_crtc_vblank_on_config(crtc, &config);
	} else {
		drm_crtc_vblank_on(crtc);
	}
}

static void gs_decon_crtc_atomic_disable(struct drm_crtc *crtc,
					 struct drm_atomic_commit *state)
{
	struct gs_decon *dc = drm_to_decon(crtc->dev);

	/*
	 * DECON keeps running: stopping it needs the full init to restart,
	 * which this driver does not have. Scan out black instead, at 60 Hz
	 * to halve the memory traffic of the black frames. The panel itself
	 * is switched off through its backlight's bl_power, or here with
	 * screen_off=2.
	 */
	scoped_guard(spinlock_irqsave, &dc->lock)
		dc->wake = WAKE_IDLE;
	gs_decon_park(dc);
	gs_decon_set_rate(dc, GS_DECON_BOOT_HZ);
	drm_crtc_vblank_off(crtc);
	WRITE_ONCE(dc->active, false);
	gs_decon_screen_off(dc);
	if (dc->soc->frames_on_change)
		mod_delayed_work(system_wq, &dc->floor_work, 0);

	/* no atomic_flush for an inactive CRTC: complete the commit here */
	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

/*
 * Called under DRM's vbl_lock. The frame start interrupt stays on while
 * the driver is bound; with frames on change vblank needs the TE interrupt,
 * or, as a fallback, frames on every TE until vblank goes off again.
 */
static int gs_decon_enable_vblank(struct drm_crtc *crtc)
{
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	unsigned int mode = gs_decon_frames(dc);
	unsigned long flags;

	spin_lock_irqsave(&dc->trig_lock, flags);
	dc->vblank_on = true;
	if (mode == GS_DECON_FRAMES_CHANGE) {
		gs_decon_set_te_irq(dc, true);
		WRITE_ONCE(dc->te_vblank, true);
	} else if (dc->soc->frames_on_change && dc->trigger_masked) {
		gs_decon_set_trigger(dc, true);
		/* the floors as soon as possible; this can't sleep */
		mod_delayed_work(system_wq, &dc->floor_work, 0);
	}
	spin_unlock_irqrestore(&dc->trig_lock, flags);

	return 0;
}

/* The next frame start masks the trigger, if nothing else wants frames. */
static void gs_decon_disable_vblank(struct drm_crtc *crtc)
{
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	unsigned long flags;

	spin_lock_irqsave(&dc->trig_lock, flags);
	dc->vblank_on = false;
	if (dc->te_vblank) {
		gs_decon_set_te_irq(dc, false);
		WRITE_ONCE(dc->te_vblank, false);
	}
	spin_unlock_irqrestore(&dc->trig_lock, flags);
}

static const struct drm_crtc_helper_funcs gs_decon_crtc_helper_funcs = {
	.atomic_check = gs_decon_crtc_atomic_check,
	.atomic_begin = gs_decon_crtc_atomic_begin,
	.atomic_flush = gs_decon_crtc_atomic_flush,
	.atomic_enable = gs_decon_crtc_atomic_enable,
	.atomic_disable = gs_decon_crtc_atomic_disable,
};

static void gs_crtc_destroy_state(struct drm_crtc *crtc, struct drm_crtc_state *base)
{
	struct gs_crtc_state *state = gs_state(base);

	drm_property_blob_put(state->gamma_matrix);
	drm_property_blob_put(state->cgc);
	__drm_atomic_helper_crtc_destroy_state(base);
	kfree(state);
}

static struct drm_crtc_state *gs_crtc_create_state(struct drm_crtc *crtc)
{
	struct gs_crtc_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_crtc_state_init(&state->base, crtc);
	return &state->base;
}

static struct drm_crtc_state *gs_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct gs_crtc_state *copy;

	copy = kmemdup(gs_state(crtc->state), sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return NULL;
	__drm_atomic_helper_crtc_duplicate_state(crtc, &copy->base);
	if (copy->gamma_matrix)
		drm_property_blob_get(copy->gamma_matrix);
	if (copy->cgc)
		drm_property_blob_get(copy->cgc);
	return &copy->base;
}

static int gs_crtc_set_prop(struct drm_crtc *crtc, struct drm_crtc_state *base,
			    struct drm_property *prop, u64 value)
{
	struct gs_dqe *q = &drm_to_decon(crtc->dev)->dqe;
	struct gs_crtc_state *state = gs_state(base);
	struct drm_property_blob **dst;
	bool changed = false;
	size_t size;
	int ret;

	if (prop == q->gamma_matrix) {
		dst = &state->gamma_matrix;
		size = sizeof(struct drm_color_ctm);
	} else if (prop == q->cgc) {
		dst = &state->cgc;
		size = GS_CGC_POINTS * sizeof(struct drm_color_lut);
	} else {
		return -EINVAL;
	}

	ret = drm_property_replace_blob_from_id(crtc->dev, dst, value, size,
						-1, -1, &changed);
	base->color_mgmt_changed |= changed;
	return ret;
}

static int gs_crtc_get_prop(struct drm_crtc *crtc, const struct drm_crtc_state *base,
			    struct drm_property *prop, u64 *value)
{
	struct gs_dqe *q = &drm_to_decon(crtc->dev)->dqe;
	const struct gs_crtc_state *state = gs_state(base);
	const struct drm_property_blob *blob;

	if (prop == q->gamma_matrix)
		blob = state->gamma_matrix;
	else if (prop == q->cgc)
		blob = state->cgc;
	else
		return -EINVAL;

	*value = blob ? blob->base.id : 0;
	return 0;
}

/* Frame checksums, debugfs dri/N/crtc-0/crc: "auto" or "none" */

static int gs_decon_crc_source(const char *source, bool *on)
{
	*on = source && !strcmp(source, "auto");

	return !source || *on || !strcmp(source, "none") ? 0 : -EINVAL;
}

static int gs_decon_verify_crc_source(struct drm_crtc *crtc, const char *source,
				      size_t *values_cnt)
{
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	bool on;

	*values_cnt = 3;

	return dc->dsimif ? gs_decon_crc_source(source, &on) : -ENODEV;
}

static int gs_decon_set_crc_source(struct drm_crtc *crtc, const char *source)
{
	struct gs_decon *dc = drm_to_decon(crtc->dev);
	unsigned long flags;
	bool on;
	int ret;

	if (!dc->dsimif)
		return -ENODEV;
	ret = gs_decon_crc_source(source, &on);
	if (ret)
		return ret;

	spin_lock_irqsave(&dc->lock, flags);
	writel(on ? CRC_START : 0, dc->dsimif + DSIMIF_CRC_CON);
	dc->crc_on = on;
	spin_unlock_irqrestore(&dc->lock, flags);

	return 0;
}

static const struct drm_crtc_funcs gs_decon_crtc_funcs = {
	.atomic_create_state = gs_crtc_create_state,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = gs_crtc_duplicate_state,
	.atomic_destroy_state = gs_crtc_destroy_state,
	.atomic_get_property = gs_crtc_get_prop,
	.atomic_set_property = gs_crtc_set_prop,
	.enable_vblank = gs_decon_enable_vblank,
	.disable_vblank = gs_decon_disable_vblank,
	.set_crc_source = gs_decon_set_crc_source,
	.verify_crc_source = gs_decon_verify_crc_source,
};

static int gs_decon_connector_get_modes(struct drm_connector *connector)
{
	struct gs_decon *dc = drm_to_decon(connector->dev);
	int i, count = 0;

	for (i = 0; i < dc->soc->num_modes; i++) {
		unsigned int hz = drm_mode_vrefresh(&dc->soc->modes[i]);
		struct drm_display_mode *mode;

		if (hz > dc->max_hz)
			continue;
		mode = drm_mode_duplicate(connector->dev, &dc->soc->modes[i]);
		if (!mode)
			break;
		if (hz == dc->max_hz)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}
	connector->display_info.width_mm = dc->soc->modes[0].width_mm;
	connector->display_info.height_mm = dc->soc->modes[0].height_mm;

	return count;
}

static const struct drm_connector_helper_funcs gs_decon_connector_helper_funcs = {
	.get_modes = gs_decon_connector_get_modes,
};

static const struct drm_connector_funcs gs_decon_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_encoder_funcs gs_decon_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static const struct drm_mode_config_funcs gs_decon_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * With frames on change, a write into a scanout buffer shows only with a
 * commit. Dirty framebuffers give the fbdev console a shadow buffer whose
 * damage the fbdev helper turns into commits (DIRTYFB, at most 20 a
 * second); clients that commit their flips are not affected.
 */
static const struct drm_mode_config_funcs gs_decon_dirty_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Planes only on an active CRTC, so a CRTC turned off keeps scanning the
 * black frame; and the commit is done when its flip is, which the frame
 * start interrupt (or the flip timeout) signals.
 */
static void gs_decon_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs gs_decon_mode_config_helpers = {
	.atomic_commit_tail = gs_decon_commit_tail,
};

DEFINE_DRM_GEM_DMA_FOPS(gs_decon_fops);

static const struct drm_driver gs_decon_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &gs_decon_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "gs-decon",
	.desc = "Google gs201 DECON (flip only)",
	.major = 0,
	.minor = 1,
};

static void gs_decon_release_pool(struct drm_device *drm, void *data)
{
	/* after the last scanout buffer is gone */
	of_reserved_mem_device_release(data);
}

static int gs_decon_kms_init(struct gs_decon *dc)
{
	struct drm_device *drm = &dc->drm;
	unsigned int num_formats = 1;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = dc->width;
	drm->mode_config.max_width = dc->width;
	drm->mode_config.min_height = dc->height;
	drm->mode_config.max_height = dc->height;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = dc->soc->frames_on_change ?
				 &gs_decon_dirty_mode_config_funcs :
				 &gs_decon_mode_config_funcs;
	drm->mode_config.helper_private = &gs_decon_mode_config_helpers;

	if (dc->dqe.mode == GS_DQE_10BIT)
		num_formats = ARRAY_SIZE(gs_decon_formats);
	else if (dc->soc->afbc)
		num_formats = 2;
	ret = drm_universal_plane_init(drm, &dc->plane, 1,
				       dc->soc->afbc ? &gs_decon_afbc_plane_funcs :
						       &gs_decon_plane_funcs,
				       gs_decon_formats, num_formats,
				       dc->soc->afbc ? gs_decon_modifiers : NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	if (dc->dqe.mode == GS_DQE_10BIT) {
		/* Even AR30 is opaque on the only plane. */
		ret = drm_plane_create_blend_mode_property(&dc->plane,
							   BIT(DRM_MODE_BLEND_PIXEL_NONE));
		if (ret)
			return ret;
	}
	drm_plane_helper_add(&dc->plane, &gs_decon_plane_helper_funcs);

	ret = drm_crtc_init_with_planes(drm, &dc->crtc, &dc->plane, NULL,
					&gs_decon_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&dc->crtc, &gs_decon_crtc_helper_funcs);
	if (dc->dqe.mode >= GS_DQE_LUT) {
		ret = gs_dqe_init(&dc->dqe, &dc->crtc);
		if (ret)
			return ret;
	}

	ret = drm_encoder_init(drm, &dc->encoder, &gs_decon_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	dc->encoder.possible_crtcs = drm_crtc_mask(&dc->crtc);

	ret = drmm_connector_init(drm, &dc->connector, &gs_decon_connector_funcs,
				  DRM_MODE_CONNECTOR_DSI, NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&dc->connector, &gs_decon_connector_helper_funcs);

	ret = drm_connector_attach_encoder(&dc->connector, &dc->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	return 0;
}

/* sysfs */

/* A sleeping poller needs no MMIO, timer or vblank while the panel is on. */
static ssize_t panel_asleep_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct gs_decon *dc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(dc->panel_asleep));
}
static DEVICE_ATTR_RO(panel_asleep);

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct gs_decon *dc = dev_get_drvdata(dev);
	u64 fs, fd, flips, timeouts, late, lat_sum, lat_n, underruns;
	u64 te, arms, errors, afbc_errors;
	bool vblank_on, te_vblank;
	u32 lat_max;
	unsigned long flags;
	s64 ms;
	u32 count;
	int len;

	spin_lock_irqsave(&dc->lock, flags);
	fs = dc->fs_count;
	fd = dc->fd_count;
	flips = dc->flips;
	timeouts = dc->flip_timeouts;
	late = dc->flips_late;
	lat_sum = dc->flip_latency_us_sum;
	lat_n = dc->flip_latency_n;
	lat_max = dc->flip_latency_us_max;
	underruns = dc->underruns;
	afbc_errors = dc->afbc_errors;
	spin_lock(&dc->trig_lock);
	te = dc->te_count;
	arms = dc->arms;
	errors = dc->decon_errors;
	vblank_on = dc->vblank_on;
	te_vblank = dc->te_vblank;
	spin_unlock(&dc->trig_lock);
	ms = ktime_ms_delta(ktime_get(), dc->start);
	spin_unlock_irqrestore(&dc->lock, flags);
	count = readl(dc->regs + DECON_FRAME_COUNT) - dc->frame_count_start;

	len = sysfs_emit(buf,
			 "elapsed_ms %lld\nframe_start %llu\nframe_done %llu\n"
			 "frame_start_mhz %llu\nframe_count %u\nhw_te_cnt 0x%08x\n"
			 "flips %llu\nflip_timeouts %llu\nrefresh_hz %u\n"
			 "trigger_masked %d\npanel_asleep %d\n"
			 "flips_late %llu\nflip_latency_us_avg %llu\nflip_latency_us_max %u\n",
			 ms, fs, fd, ms > 0 ? div64_u64(fs * 1000000, ms) : 0,
			 count, readl(dc->regs + DECON_HW_TE_CNT), flips,
			 timeouts, READ_ONCE(dc->hz), READ_ONCE(dc->trigger_masked),
			 READ_ONCE(dc->panel_asleep), late,
			 lat_n ? div64_u64(lat_sum, lat_n) : 0, lat_max);

	return len + sysfs_emit_at(buf, len,
				   "frames %u\nte_ok %d\nvblank_on %d\nte_vblank %d\n"
				   "te_irqs %llu\narms %llu\nunderruns %llu\n"
				   "decon_errors %llu\nfloors_hz %u\n"
				   "afbc %d\nafbc_errors %llu\n",
				   gs_decon_frames(dc), READ_ONCE(dc->te_ok),
				   vblank_on, te_vblank, te, arms,
				   underruns, errors, READ_ONCE(dc->floor_hz),
				   !!(READ_ONCE(dc->dma_ctrl) & IDMA_AFBC_EN),
				   afbc_errors);
}
static DEVICE_ATTR_RO(stats);

static struct attribute *gs_decon_attrs[] = {
	&dev_attr_stats.attr,
	&dev_attr_panel_asleep.attr,
	NULL
};
ATTRIBUTE_GROUPS(gs_decon);

/* probe */

static int gs_decon_irqs_on(struct gs_decon *dc)
{
	struct platform_device *pdev = to_platform_device(dc->dev);
	int ret;

	dc->irq_fs = platform_get_irq_byname(pdev, "frame_start");
	if (dc->irq_fs < 0)
		return dc->irq_fs;
	dc->irq_fd = platform_get_irq_byname(pdev, "frame_done");
	if (dc->irq_fd < 0)
		return dc->irq_fd;

	ret = devm_request_irq(dc->dev, dc->irq_fs, gs_decon_fs_irq, 0,
			       "gs-decon-fs", dc);
	if (ret)
		return ret;
	ret = devm_request_irq(dc->dev, dc->irq_fd, gs_decon_fd_irq, 0,
			       "gs-decon-fd", dc);
	if (ret)
		return ret;

	dc->int_en_boot = readl(dc->regs + DECON_INT_EN);
	dc->int_en_extra_boot = readl(dc->regs + DECON_INT_EN_EXTRA);
	if (dc->soc->frames_on_change && stage >= GS_DECON_STAGE_KMS) {
		dc->irq_extra = platform_get_irq_byname_optional(pdev, "extra");
		if (dc->irq_extra > 0) {
			ret = devm_request_irq(dc->dev, dc->irq_extra,
					       gs_decon_extra_irq, 0,
					       "gs-decon-te", dc);
			if (ret)
				return ret;
		}
	}
	dc->start = ktime_get();
	dc->storm_start = dc->start;
	dc->frame_count_start = readl(dc->regs + DECON_FRAME_COUNT);
	dc->fs_count = 0;
	dc->fd_count = 0;

	dev_info(dc->dev, "enabling frame start/done interrupts (INT_EN 0x%08x)\n",
		 dc->int_en_boot);
	writel(INT_PEND_FRAME_START | INT_PEND_FRAME_DONE,
	       dc->regs + DECON_INT_PEND);
	writel(dc->int_en_boot | INT_EN | INT_EN_FRAME_START | INT_EN_FRAME_DONE,
	       dc->regs + DECON_INT_EN);
	dc->irqs_on = true;

	return 0;
}

static void gs_decon_irqs_off(struct gs_decon *dc)
{
	if (!dc->irqs_on)
		return;

	spin_lock_irq(&dc->trig_lock);
	WRITE_ONCE(dc->te_vblank, false);
	writel(dc->int_en_extra_boot, dc->regs + DECON_INT_EN_EXTRA);
	spin_unlock_irq(&dc->trig_lock);
	writel(dc->int_en_boot, dc->regs + DECON_INT_EN);
	writel(INT_PEND_FRAME_START | INT_PEND_FRAME_DONE,
	       dc->regs + DECON_INT_PEND);
	dc->irqs_on = false;
}

/*
 * Frames on change need vblanks without frames: check that DECON's TE
 * interrupt comes with the trigger masked too, at probe, before anything
 * else uses the display. The panel keeps showing its last frame meanwhile.
 * Without it, vblank falls back to frame start (frames=1).
 */
static void gs_decon_te_test(struct gs_decon *dc)
{
	u64 running, masked;
	bool was_masked;

	if (!dc->soc->frames_on_change || dc->irq_extra <= 0)
		return;

	spin_lock_irq(&dc->trig_lock);
	was_masked = dc->trigger_masked;
	gs_decon_set_te_irq(dc, true);
	spin_unlock_irq(&dc->trig_lock);
	msleep(GS_DECON_TE_TEST_MS);
	running = READ_ONCE(dc->te_count);

	gs_decon_run_trigger(dc, false);
	msleep(GS_DECON_TE_TEST_MS);
	masked = READ_ONCE(dc->te_count) - running;

	spin_lock_irq(&dc->trig_lock);
	gs_decon_set_te_irq(dc, false);
	if (!was_masked)
		gs_decon_set_trigger(dc, true);
	spin_unlock_irq(&dc->trig_lock);

	WRITE_ONCE(dc->te_ok, masked >= 2);
	dev_info(dc->dev, "TE interrupts in %u ms: %llu, %llu with the trigger masked%s\n",
		 GS_DECON_TE_TEST_MS, running, masked,
		 dc->te_ok ? "" : ": vblank from frame start");
}

static void gs_decon_put_dsim(void *data)
{
	gs_dsim_put(data);
}

/*
 * The DSIM on the output port switches the link and the panel between
 * rates. Without a port, the driver offers the bootloader's 60 Hz only.
 */
static int gs_decon_get_dsim(struct gs_decon *dc)
{
	struct device_node *np;
	unsigned int hz;
	int ret;

	np = of_graph_get_remote_node(dc->dev->of_node, 0, 0);
	if (!np) {
		dev_info(dc->dev, "no DSIM on the output port: 60 Hz only\n");
		return 0;
	}
	dc->dsim = gs_dsim_get(dc->dev, np);
	of_node_put(np);
	if (IS_ERR(dc->dsim)) {
		ret = PTR_ERR(dc->dsim);
		dc->dsim = NULL;
		return dev_err_probe(dc->dev, ret, "DSIM and panel\n");
	}
	ret = devm_add_action_or_reset(dc->dev, gs_decon_put_dsim, dc->dsim);
	if (ret) {
		dc->dsim = NULL;
		return ret;
	}

	hz = gs_dsim_refresh_rate(dc->dsim);
	if (!hz) {
		/* timers we have no table for: leave the link alone */
		dc->dsim = NULL;
		dev_warn(dc->dev, "unknown DSIM timers: 60 Hz only\n");
		return 0;
	}
	dc->hz = hz;

	if (max_refresh >= 120 && (dc->mif || dc->soc->floors_optional) &&
	    gs_dsim_can_set_refresh_rate(dc->dsim, 120))
		dc->max_hz = 120;
	else if (max_refresh >= 120)
		dev_info(dc->dev, "120 Hz needs the mif clock, gs_dsim_cmd.allow_tx and the panel\n");
	if (dc->hz > dc->max_hz)
		dc->max_hz = dc->hz;
	return 0;
}

static int gs_decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs_decon *dc;
	u32 val;
	int ret;

	dc = devm_drm_dev_alloc(dev, &gs_decon_driver, struct gs_decon, drm);
	if (IS_ERR(dc))
		return PTR_ERR(dc);

	dc->dev = dev;
	dc->soc = device_get_match_data(dev);
	if (!dc->soc)
		return -ENODEV;
	dc->hz = GS_DECON_BOOT_HZ;
	dc->max_hz = GS_DECON_BOOT_HZ;
	spin_lock_init(&dc->lock);
	spin_lock_init(&dc->trig_lock);
	init_waitqueue_head(&dc->frame_wq);
	INIT_DELAYED_WORK(&dc->flip_timeout, gs_decon_flip_timeout);
	INIT_DELAYED_WORK(&dc->floor_work, gs_decon_floor_work);
	ret = devm_mutex_init(dev, &dc->floor_lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, dc);

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node,
							"boot-framebuffer",
							&dc->boot_fb);
	if (ret)
		return dev_err_probe(dev, ret, "no boot-framebuffer region\n");

	/*
	 * Mapping the registers of an unpowered block and reading them hangs
	 * the SoC. Nothing in Linux powers the display down (no gs201 power
	 * domain driver, pd_ignore_unused), and the bootloader leaves it on
	 * and scanning out, which simpledrm relies on too.
	 */
	dc->regs = devm_platform_ioremap_resource_byname(pdev, "main");
	if (IS_ERR(dc->regs))
		return PTR_ERR(dc->regs);
	dc->dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(dc->dma))
		return PTR_ERR(dc->dma);
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "dsimif")) {
		dc->dsimif = devm_platform_ioremap_resource_byname(pdev, "dsimif");
		if (IS_ERR(dc->dsimif))
			return PTR_ERR(dc->dsimif);
	}

	/* the full dump for the debug stages; probe may be deferred often */
	if (stage < GS_DECON_STAGE_KMS) {
		dev_info(dev, "stage %d, bootloader state:\n", stage);
		gs_decon_dump(dc);
	} else {
		dev_dbg(dev, "GLOBAL_CON 0x%08x TRIG_CON 0x%08x RDMA_IN_CTRL_0 0x%08x RDMA_BASEADDR 0x%08x\n",
			readl(dc->regs + DECON_GLOBAL_CON),
			readl(dc->regs + DECON_TRIG_CON),
			readl(dc->dma + RDMA_IN_CTRL_0),
			readl(dc->dma + RDMA_BASEADDR_Y8));
	}
	dc->start = ktime_get();
	dc->frame_count_start = readl(dc->regs + DECON_FRAME_COUNT);

	if (stage < GS_DECON_STAGE_MEASURE && !gs_dqe_requested())
		return 0;

	ret = gs_decon_check_boot_state(dc);
	if (ret)
		return ret;

	if (gs_dqe_requested() && dc->soc == &gs201_decon_data) {
		ret = gs_dqe_probe(pdev, &dc->dqe, dc->regs);
		if (ret)
			return ret;
	}
	if (stage < GS_DECON_STAGE_MEASURE)
		return 0;

	/*
	 * Frames, and so frame start interrupts, only come while the
	 * hardware trigger is enabled and unmasked (TRIG_CON 0x3061, written
	 * by our init). The bootloader leaves it masked (0x3070).
	 */
	val = readl(dc->regs + DECON_TRIG_CON);
	if (!dc->soc->start_hw_trigger &&
	    (!(val & TRIG_CON_HW_TRIG_EN) || (val & TRIG_CON_HW_TRIG_MASK_DECON)))
		dev_warn(dev, "TE trigger is off (TRIG_CON 0x%08x): no frames will be sent\n",
			 val);
	dc->trigger_masked = !!(val & TRIG_CON_HW_TRIG_MASK_DECON);

	dc->mif = devm_clk_get_optional(dev, "mif");
	if (IS_ERR(dc->mif))
		return dev_err_probe(dev, PTR_ERR(dc->mif), "mif clock\n");
	dc->disp = devm_clk_get_optional(dev, "disp");
	if (IS_ERR(dc->disp))
		return dev_err_probe(dev, PTR_ERR(dc->disp), "disp clock\n");
	if (dc->mif) {
		dc->mif_rest = clk_get_rate(dc->mif);
		dev_info(dev, "MIF at %lu Hz\n", dc->mif_rest);
	}
	if (dc->disp) {
		dc->disp_boot = clk_get_rate(dc->disp);
		dev_info(dev, "DISP at %lu Hz\n", dc->disp_boot);
	}

	if (stage >= GS_DECON_STAGE_KMS) {
		u32 format = FIELD_GET(IDMA_IMG_FORMAT,
				       readl(dc->dma + RDMA_IN_CTRL_0));

		if (format > IDMA_IMG_FORMAT_LAST_8888)
			return dev_err_probe(dev, -ENODEV,
					     "DPP0 format %u is not 32-bit RGB\n",
					     format);
		dc->dma_ctrl = FIELD_PREP(IDMA_IMG_FORMAT, format);

		ret = gs_decon_get_dsim(dc);
		if (ret)
			return ret;
		/* frames run at probe; a kexec may have left 120 Hz */
		gs_decon_floors_up(dc);

		ret = of_reserved_mem_device_init_by_name(dev, dev->of_node, "pool");
		if (ret)
			return dev_err_probe(dev, ret, "no scanout pool\n");
		ret = drmm_add_action_or_reset(&dc->drm, gs_decon_release_pool, dev);
		if (ret)
			return ret;
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;

		dc->scanout = dc->boot_fb.start;
		ret = gs_decon_kms_init(dc);
		if (ret)
			return ret;
	}

	ret = gs_decon_irqs_on(dc);
	if (ret)
		return ret;

	gs_decon_start_boot_trigger(dc);

	if (stage < GS_DECON_STAGE_KMS)
		return 0;

	gs_decon_te_test(dc);

	/* simpledrm scans the same buffer: take the display from it */
	ret = aperture_remove_conflicting_devices(dc->boot_fb.start,
						  resource_size(&dc->boot_fb),
						  gs_decon_driver.name);
	if (ret)
		goto err_irqs;
	/*
	 * and keep it: on raven simpledrm probed 30 ms after us, found the
	 * aperture free and stayed as a second, phantom output. Holding the
	 * range makes its own acquire fail with -EBUSY.
	 */
	if (dc->soc->hold_boot_fb) {
		ret = devm_aperture_acquire_for_platform_device(pdev, dc->boot_fb.start,
								resource_size(&dc->boot_fb));
		if (ret)
			goto err_irqs;
	}

	dc->kms = true;
	ret = drm_dev_register(&dc->drm, 0);
	if (ret)
		goto err_kms;
	/* the first frame start masks the trigger: drop the floors after */
	if (dc->soc->frames_on_change)
		queue_delayed_work(system_wq, &dc->floor_work,
				   msecs_to_jiffies(READ_ONCE(floor_hold_ms)));

	/*
	 * Without an fbdev console nothing draws until a client (Plymouth,
	 * the compositor) commits, so the boot splash stays on screen, and
	 * nothing restores a console when the last client exits.
	 */
	if (fbdev)
		drm_client_setup(&dc->drm, NULL);

	/*
	 * Without an fbdev console, a VT switch around system sleep has
	 * nothing to show, and it costs the compositor its input devices:
	 * logind takes the session away and gives it back, and the key press
	 * that woke the phone is lost with the device it was queued on.
	 */
	if (dc->soc->vt_switch_fbdev_only)
		pm_vt_switch_required(dev, fbdev);
	dev_info(dev, "flip-only KMS on DECON0, %ux%u, up to %u Hz (at %u Hz)\n",
		 dc->width, dc->height, dc->max_hz, dc->hz);

	return 0;

err_kms:
	dc->kms = false;
	/* a frame start may have masked the trigger: leave it running, as at boot */
	gs_decon_run_trigger(dc, true);
err_irqs:
	gs_decon_irqs_off(dc);
	gs_decon_restore_boot_trigger(dc);
	return ret;
}

static void gs_decon_remove(struct platform_device *pdev)
{
	struct gs_decon *dc = platform_get_drvdata(pdev);

	if (dc->kms) {
		if (dc->soc->vt_switch_fbdev_only)
			pm_vt_switch_unregister(&pdev->dev);
		dc->going_down = true;
		drm_dev_unplug(&dc->drm);
		drm_atomic_helper_shutdown(&dc->drm);
		/* no DRM buffer may still be scanned out once they are freed */
		gs_decon_park(dc);
		cancel_delayed_work_sync(&dc->flip_timeout);
		/* leave the panel lit and the frames running, as at boot */
		gs_decon_screen_on(dc, true);
		disable_delayed_work_sync(&dc->floor_work);
		gs_decon_floors_up(dc);
	}
	gs_decon_irqs_off(dc);
	if (!dc->kms)
		gs_decon_restore_boot_trigger(dc);
}

static void gs_decon_shutdown(struct platform_device *pdev)
{
	struct gs_decon *dc = platform_get_drvdata(pdev);

	if (dc->kms) {
		dc->going_down = true;
		drm_atomic_helper_shutdown(&dc->drm);
		/* a kexec'd kernel expects the boot state: panel lit, frames running */
		gs_decon_screen_on(dc, true);
		disable_delayed_work_sync(&dc->floor_work);
		gs_decon_floors_up(dc);
	} else if (dc->trigger_started) {
		gs_decon_irqs_off(dc);
		gs_decon_restore_boot_trigger(dc);
	}
}

static const struct of_device_id gs_decon_of_match[] = {
	{ .compatible = "google,gs101-decon", .data = &gs101_decon_data },
	{ .compatible = "google,gs201-decon", .data = &gs201_decon_data },
	{ .compatible = "google,zuma-decon", .data = &zuma_decon_data },
	{ .compatible = "google,zumapro-decon", .data = &zumapro_decon_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gs_decon_of_match);

/* The bootloader pipeline has no independent save/restore for live scanout. */
static int gs_decon_prepare_sleep(struct device *dev)
{
	struct gs_decon *dc = dev_get_drvdata(dev);
	unsigned long flags;
	bool idle;

	if (pm_suspend_target_state != PM_SUSPEND_MEM ||
	    !of_machine_is_compatible("google,gs201-cheetah"))
		return 0;
	if (!dc || dc->soc != &gs201_decon_data || !READ_ONCE(dc->panel_asleep))
		return -EBUSY;

	spin_lock_irqsave(&dc->lock, flags);
	idle = !dc->active && READ_ONCE(dc->trigger_masked) &&
	       !dc->in_flight && !dc->flip_pending;
	spin_unlock_irqrestore(&dc->lock, flags);
	return idle ? 0 : -EBUSY;
}

static const struct dev_pm_ops gs_decon_pm = {
	.prepare = gs_decon_prepare_sleep,
};

static struct platform_driver gs_decon_platform_driver = {
	.probe = gs_decon_probe,
	.remove = gs_decon_remove,
	.shutdown = gs_decon_shutdown,
	.driver = {
		.name = "gs-decon",
		.of_match_table = gs_decon_of_match,
		.pm = pm_sleep_ptr(&gs_decon_pm),
		.dev_groups = gs_decon_groups,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(gs_decon_platform_driver);

MODULE_DESCRIPTION("Flip-only KMS driver for the Google Tensor DECON");
MODULE_LICENSE("GPL");
