/*
 * drivers/amlogic/media/enhancement/amdolby_vision/amdolby_vision.c
 *
 * Copyright (C) 2017 Amlogic, Inc. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */

#include <asm/unaligned.h>

#include <linux/types.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/io.h>
#include <linux/errno.h>
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <linux/amlogic/media/vfm/vframe.h>
#include <linux/amlogic/media/video_sink/video.h>
#include <linux/amlogic/media/video_sink/video_signal_notify.h>
#include <linux/amlogic/media/amvecm/amvecm.h>
#include <linux/amlogic/media/vout/vout_notify.h>
#include <linux/amlogic/media/vfm/vframe_provider.h>
#include <linux/amlogic/media/vfm/vframe_receiver.h>
#include <linux/amlogic/media/utils/amstream.h>
#include "../amvecm/arch/vpp_regs.h"
#include "../amvecm/arch/vpp_hdr_regs.h"
#include "../amvecm/arch/vpp_dolbyvision_regs.h"
#include "../amvecm/amcsc.h"
#include "../amvecm/reg_helper.h"
#include <linux/amlogic/media/registers/regs/viu_regs.h>
#include <linux/amlogic/media/amdolbyvision/dolby_vision.h>
#include <linux/cma.h>
#include <linux/amlogic/media/codec_mm/codec_mm.h>
#include <linux/amlogic/media/vpu/vpu.h>
#include <linux/dma-contiguous.h>
#include <linux/amlogic/iomap.h>
#include <linux/poll.h>
#include <linux/workqueue.h>
#include "amdolby_vision.h"
#include "dv5_compat_abi.h"

#include <linux/device.h>
#include <linux/cdev.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/stat.h>
#include <linux/ctype.h>/* for parse_para_pq */
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <linux/arm-smccc.h>
#include <linux/amlogic/media/vout/lcd/lcd_notify.h>
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_tx_module.h>
#include "../../common/vfm/vfm.h"
#include "../../common/vfm/vframe_aux.h"

DEFINE_SPINLOCK(dovi_lock);

static unsigned int dolby_vision_probe_ok;
static const struct dolby_vision_func_s *p_funcs_stb;
#define DV5_MD_CAPACITY 4096
#define DV5_COMP_CAPACITY 32784
static const struct dolby_vision_func_s *p_funcs_new;
static struct module *dv_legacy_owner;
static struct module *dv_new_owner;
static bool dv_new_blob_enable = true;
static int dv_new_signal_range = -1;
static bool xbmc_dv_l11_vsif = true;
static u32 dv_new_blob_max_hz = 60;
static bool xbmc_dv_source_native;
static bool xbmc_dv_source_transport;
static bool xbmc_dv_offset_fix = true;
static bool xbmc_dv_source_applied;
static bool xbmc_dv_new_sdr_route;
/* VS10 SDR for every source: SDR, HDR10, HLG, HDR10+ and converted DV
 * (generated RPU) also go to the newer library when the output is SDR,
 * as the 5.15 driver does with the same library. */
static bool xbmc_dv_new_vs10_route;
/* VS10 ->SDR on the newer library: declare a 0-nit source black. Dolby DM maps
 * the declared source black to the target black, so HDR10's mastering min
 * (typically 0.005 nit) and the L1 min Kodi derives from it for the HDR10+ ->
 * DV conversion crush the steps below ~0.02 nit, where native DV (L1 min 0)
 * keeps them. Only the bottom of the core1 curve moves. */
static bool xbmc_dv_new_src_black0;
/* VS10 HDR10->SDR on the newer library: source peak in nits measured on the
 * decoded picture by userspace (0 = off), written live. Clamped to 100..the
 * mastering peak; it takes precedence over the MaxCLL peak. HDR10 carries no
 * per-scene peak, so Dolby DM otherwise tone-maps for the mastering display
 * while the DV grade of the same title states its real scene peak in L1. */
static uint xbmc_dv_new_hdr10_meas_peak;
/* DV (native or converted) to SDR on the newer library: when the metadata
 * carries no 100-nit trim (no L2 for target 2081, no CMv4.0 L8), add the same
 * static L2 trim as Kodi's HDR10 static RPU. Converted HDR10+ and RPUs made
 * without a trim pass then render like HDR10; graded DV keeps its own trims. */
static bool xbmc_dv_new_static_trim;
/* The newer library does no display management for SDR output in video
 * priority (identity core1 tone curve, everything above 100 nits clips);
 * in graphics priority it tone-maps to the metadata like the 5.15 driver,
 * which runs it in graphics priority. */
static bool xbmc_dv_new_sdr_gpr = true;
static uint dv_new_backend_available;
static uint amdv_multi_dv_mode;
static bool dv_pending_new;
static bool dv_context_new;
static bool dv_new_legacy_ref;
static struct dovi_setting_s dv_reset_setting, dv_cp_candidate;
#define ETSI_META_OFFSET 71
static atomic_t dv_transaction_busy = ATOMIC_INIT(0);
static char dv_new_rpu[1024];
static char dv_new_md[DV5_MD_CAPACITY];
static char dv_new_comp[DV5_COMP_CAPACITY];
static int dv_new_md_size;
static int dv_new_comp_size;
static bool dv_new_parser_ready;
static char dv_cp_md[DV5_MD_CAPACITY];
static bool dv_new_runtime_failed;
static u32 dv_display_size;
static struct dv5_vsif_parameter_s dv_pending_vsif, dv_applied_vsif;
static struct dv5_content_info_s dv_pending_ci, dv_applied_ci;
static bool dv_pending_l11, dv_applied_l11;
module_param(dv_new_blob_enable, bool, 0664);
module_param(dv_new_signal_range, int, 0664);
module_param(xbmc_dv_l11_vsif, bool, 0664);
MODULE_PARM_DESC(dv_new_signal_range, "New backend range: -1 auto, 0 limited, 1 full; explicit legacy full/SDI retained in auto");
MODULE_PARM_DESC(xbmc_dv_l11_vsif, "Permit applied newer-backend L11 metadata in LL VSIF");
module_param(dv_new_blob_max_hz, uint, 0664);
module_param(xbmc_dv_source_native, bool, 0664);
module_param(xbmc_dv_source_transport, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_source_transport, "Send display-led native DV in the film's own colour format");
module_param(xbmc_dv_source_applied, bool, 0444);
MODULE_PARM_DESC(xbmc_dv_source_applied, "The film's own colour format is on the output now");
module_param(xbmc_dv_offset_fix, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_offset_fix, "Correct the fixed code offset of display-led DV and player-led YCC");
module_param(xbmc_dv_new_sdr_route, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_new_sdr_route, "Experimental: also permit the newer backend for native DV to SDR output");
module_param(xbmc_dv_new_vs10_route, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_new_vs10_route, "Experimental: newer backend for every source to SDR output (needs xbmc_dv_new_sdr_route)");
module_param(xbmc_dv_new_src_black0, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_new_src_black0, "Newer backend, to SDR: 0-nit source black for HDR10 (mastering min) and converted HDR10+ (L1 min)");
module_param(xbmc_dv_new_hdr10_meas_peak, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_new_hdr10_meas_peak, "Newer backend, HDR10 to SDR: measured source peak in nits from userspace (0 off, clamped 100..mastering)");
module_param(xbmc_dv_new_static_trim, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_new_static_trim, "Newer backend, DV to SDR: add a static 100-nit L2 trim when the metadata has none");
module_param(xbmc_dv_new_sdr_gpr, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_new_sdr_gpr, "Run the newer backend in graphics priority for SDR output");
module_param(dv_new_backend_available, uint, 0444);
module_param(amdv_multi_dv_mode, uint, 0444);
MODULE_PARM_DESC(amdv_multi_dv_mode, "Applied backend: 0 legacy, 1 newer native DV");
MODULE_PARM_DESC(dv_new_blob_enable, "Permit the newer backend for eligible native DV routes");
MODULE_PARM_DESC(dv_new_blob_max_hz, "Maximum newer-backend output refresh; default and max 60 Hz");
MODULE_PARM_DESC(xbmc_dv_source_native, "Kodi source provenance: false for generated/converted RPU");

/*
 * cb1: per-picture L1 computed ahead of display by the HEVC decoder (vh265
 * cb1_meas, temporal per-shot L1 with ~0.4-1 s of lookahead), keyed by the
 * 90 kHz vf->pts. The table lives here (built in) so the decoder module only
 * calls in: a decoder that never calls dv_cb1_put_l1() leaves this inert.
 * Read when a converted RPU (static L1) is parsed for SDR output on the newer
 * library; no entry for the pts = keep the last L1 for up to xbmc_dv_cb1_hold_ms
 * of pts (end of file: the decoder has no lookahead left), else the RPU's own
 * static L1 (start, seek). Writers: decoder thread; reader: vsync irq.
 */
#define DV_CB1_SLOTS 64
struct dv_cb1_l1 {
	u32 pts;
	u16 min, avg, max;
	bool valid;
};
static struct dv_cb1_l1 dv_cb1_ring[DV_CB1_SLOTS];
static struct dv_cb1_l1 dv_cb1_last;
static u32 dv_cb1_head;
static DEFINE_SPINLOCK(dv_cb1_lock);
static bool xbmc_dv_cb1_l1;
static uint xbmc_dv_cb1_hold_ms = 2000;
static uint dv_cb1_puts, dv_cb1_hits, dv_cb1_holds, dv_cb1_misses;
/* Last lookup gave a per-picture L1 (hit or hold); cleared by a flush or a
 * write of xbmc_dv_cb1_l1, so a new playback starts as not active. */
static bool dv_cb1_used;

static int dv_cb1_l1_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	WRITE_ONCE(dv_cb1_used, false);
	return ret;
}

static const struct kernel_param_ops dv_cb1_l1_ops = {
	.set = dv_cb1_l1_set,
	.get = param_get_bool,
};

/* Read-only: Y while the per-picture L1 reaches the converted RPU (for the player). */
static int dv_cb1_active_get(char *buffer, const struct kernel_param *kp)
{
	return sprintf(buffer, "%c\n",
		       READ_ONCE(xbmc_dv_cb1_l1) && READ_ONCE(dv_cb1_used) ?
		       'Y' : 'N');
}

static const struct kernel_param_ops dv_cb1_active_ops = {
	.get = dv_cb1_active_get,
};
module_param_cb(dv_cb1_active, &dv_cb1_active_ops, NULL, 0444);

/*
 * Read-only: the per-picture L1 last applied, "min max avg" in 12-bit PQ, or
 * "-" while none is (the player then shows the RPU's own static L1).
 */
static int dv_cb1_l1_cur_get(char *buffer, const struct kernel_param *kp)
{
	unsigned long flags;
	struct dv_cb1_l1 l;
	bool used;

	spin_lock_irqsave(&dv_cb1_lock, flags);
	l = dv_cb1_last;
	used = dv_cb1_used;
	spin_unlock_irqrestore(&dv_cb1_lock, flags);
	if (!READ_ONCE(xbmc_dv_cb1_l1) || !used || !l.valid)
		return sprintf(buffer, "-\n");
	return sprintf(buffer, "%u %u %u\n", l.min, l.max, l.avg);
}

static const struct kernel_param_ops dv_cb1_l1_cur_ops = {
	.get = dv_cb1_l1_cur_get,
};
module_param_cb(dv_cb1_l1_cur, &dv_cb1_l1_cur_ops, NULL, 0444);
MODULE_PARM_DESC(dv_cb1_active, "cb1: Y while the decoder's per-picture L1 is used");
module_param_cb(xbmc_dv_cb1_l1, &dv_cb1_l1_ops, &xbmc_dv_cb1_l1, 0664);
MODULE_PARM_DESC(xbmc_dv_cb1_l1, "Newer backend, converted DV to SDR: replace the static L1 by the decoder's per-picture L1 (cb1)");
module_param(xbmc_dv_cb1_hold_ms, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_cb1_hold_ms, "cb1: keep the last L1 this long (pts) when a picture has none, then the static L1");
module_param(dv_cb1_puts, uint, 0444);
module_param(dv_cb1_hits, uint, 0444);
module_param(dv_cb1_holds, uint, 0444);
module_param(dv_cb1_misses, uint, 0444);

void dv_cb1_put_l1(u32 pts, u16 min, u16 avg, u16 max)
{
	struct dv_cb1_l1 *e;
	unsigned long flags;

	if (!pts || max > 4095 || min > avg || avg > max)
		return;
	spin_lock_irqsave(&dv_cb1_lock, flags);
	e = &dv_cb1_ring[dv_cb1_head++ % DV_CB1_SLOTS];
	e->pts = pts;
	e->min = min;
	e->avg = avg;
	e->max = max;
	e->valid = true;
	dv_cb1_puts++;
	spin_unlock_irqrestore(&dv_cb1_lock, flags);
}
EXPORT_SYMBOL(dv_cb1_put_l1);

/* Decoder reset (seek, pts going back, release): forget every entry. */
void dv_cb1_flush(void)
{
	unsigned long flags;

	spin_lock_irqsave(&dv_cb1_lock, flags);
	memset(dv_cb1_ring, 0, sizeof(dv_cb1_ring));
	dv_cb1_last.valid = false;
	dv_cb1_used = false;
	spin_unlock_irqrestore(&dv_cb1_lock, flags);
}
EXPORT_SYMBOL(dv_cb1_flush);

/* 1 = entry for pts, 2 = held last L1, 0 = none (keep the static L1). */
static int dv_cb1_get_l1(u32 pts, struct dv_cb1_l1 *out)
{
	unsigned long flags;
	int i, ret = 0;
	u32 hold = READ_ONCE(xbmc_dv_cb1_hold_ms) * 90;

	if (!pts)
		return 0;
	spin_lock_irqsave(&dv_cb1_lock, flags);
	for (i = 1; i <= DV_CB1_SLOTS; i++) {
		struct dv_cb1_l1 *e =
			&dv_cb1_ring[(dv_cb1_head - i) % DV_CB1_SLOTS];

		if (e->valid && e->pts == pts) {
			*out = *e;
			dv_cb1_last = *e;
			ret = 1;
			break;
		}
	}
	if (!ret && dv_cb1_last.valid && pts > dv_cb1_last.pts &&
	    pts - dv_cb1_last.pts <= hold) {
		*out = dv_cb1_last;
		ret = 2;
	}
	dv_cb1_used = ret != 0;
	if (ret == 1)
		dv_cb1_hits++;
	else if (ret == 2)
		dv_cb1_holds++;
	else
		dv_cb1_misses++;
	spin_unlock_irqrestore(&dv_cb1_lock, flags);
	return ret;
}


/* Module registration is sleepable. Wait for the whole producer/presenter
 * transaction, including metadata forwarding and pending/applied publication;
 * callback-lock quiescence alone would permit an unload between CP and apply. */
static void dv_wait_transaction(void)
{
	while (atomic_cmpxchg(&dv_transaction_busy, 0, 1))
		cond_resched();
}

static void dv_finish_transaction(void)
{
	atomic_set_release(&dv_transaction_busy, 0);
}

static void dv_legacy_release(void);
static void dv_retire_new(void);

#define AMDOLBY_VISION_NAME               "amdolby_vision"
#define AMDOLBY_VISION_CLASS_NAME         "amdolby_vision"

struct amdolby_vision_dev_s {
	dev_t                       devt;
	struct cdev                 cdev;
	dev_t                       devno;
	struct device               *dev;
	struct class                *clsp;
	wait_queue_head_t	dv_queue;
};
static struct amdolby_vision_dev_s amdolby_vision_dev;
struct dv_device_data_s dv_meson_dev;
static unsigned int dolby_vision_request_mode = 0xff;

static unsigned int dolby_vision_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
module_param(dolby_vision_mode, uint, 0664);
MODULE_PARM_DESC(dolby_vision_mode, "\n dolby_vision_mode\n");

static unsigned int dolby_vision_target_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
module_param(dolby_vision_target_mode, uint, 0444);
MODULE_PARM_DESC(dolby_vision_target_mode, "\n dolby_vision_target_mode\n");

static unsigned int dolby_vision_profile = 0xff;
module_param(dolby_vision_profile, uint, 0664);
MODULE_PARM_DESC(dolby_vision_profile, "\n dolby_vision_profile\n");

static unsigned int dolby_vision_level = 0xff;
module_param(dolby_vision_level, uint, 0664);
MODULE_PARM_DESC(dolby_vision_level, "\n dolby_vision_level\n");

static unsigned int primary_debug;
module_param(primary_debug, uint, 0664);
MODULE_PARM_DESC(primary_debug, "\n primary_debug\n");
/* STB: if sink support DV, always output DV*/
/*		else always output SDR/HDR */
/* #define DOLBY_VISION_FOLLOW_SINK		0 */

/* STB: output DV only if source is DV*/
/*		and sink support DV*/
/*		else always output SDR/HDR */
/* #define DOLBY_VISION_FOLLOW_SOURCE		1 */

/* STB: always follow dolby_vision_mode */
/* #define DOLBY_VISION_FORCE_OUTPUT_MODE	2 */

static unsigned int dolby_vision_policy = DOLBY_VISION_FOLLOW_SOURCE;
module_param(dolby_vision_policy, uint, 0664);
MODULE_PARM_DESC(dolby_vision_policy, "\n dolby_vision_policy\n");
static unsigned int last_dolby_vision_policy;

/* === HDR10 === */
/* bit0: follow sink 0: bypass hdr10 to vpp 1: process hdr10 by dolby core */
/* bit1: follow source 0: bypass hdr10 to vpp 1: process hdr10 by dolby core */
/* === HDR10+ === */
/* bit2: 0: bypass hdr10+ to vpp, 1: process hdr10+ as hdr10 by dolby core */
/* === SDR === */
/* bit5: follow sink 0: bypass SDR to vpp, 1: process SDR by dolby core */
/* bit6: follow source 0: bypass SDR to vpp, 1: process SDR by dolby core */
#define HDR_BY_DV_F_SINK 0x1
#define HDR_BY_DV_F_SRC 0x2
#define HDRP_BY_DV 0x4
#define HLG_BY_DV_F_SINK 0x8
#define HLG_BY_DV_F_SRC 0x10
#define SDR_BY_DV_F_SINK 0x20
#define SDR_BY_DV_F_SRC 0x40

static unsigned int dolby_vision_hdr10_policy = (HDR_BY_DV_F_SRC | HLG_BY_DV_F_SRC | SDR_BY_DV_F_SRC);
module_param(dolby_vision_hdr10_policy, uint, 0664);
MODULE_PARM_DESC(dolby_vision_hdr10_policy, "\n dolby_vision_hdr10_policy\n");
static unsigned int last_dolby_vision_hdr10_policy;

static bool dolby_vision_enable;
module_param(dolby_vision_enable, bool, 0664);
MODULE_PARM_DESC(dolby_vision_enable, "\n dolby_vision_enable\n");

static bool dolby_vision_efuse_bypass;
module_param(dolby_vision_efuse_bypass, bool, 0664);
MODULE_PARM_DESC(dolby_vision_efuse_bypass, "\n dolby_vision_efuse_bypass\n");
static bool efuse_mode;

static bool el_mode;

static uint dolby_vision_mask = 7;
module_param(dolby_vision_mask, uint, 0664);
MODULE_PARM_DESC(dolby_vision_mask, "\n dolby_vision_mask\n");

#define BYPASS_PROCESS 0
#define SDR_PROCESS 1
#define HDR_PROCESS 2
#define DV_PROCESS 3

static uint dolby_vision_status;
module_param(dolby_vision_status, uint, 0664);
MODULE_PARM_DESC(dolby_vision_status, "\n dolby_vision_status\n");

/* delay before first frame toggle when core off->on */
static uint dolby_vision_wait_delay = 2;
module_param(dolby_vision_wait_delay, uint, 0664);
MODULE_PARM_DESC(dolby_vision_wait_delay, "\n dolby_vision_wait_delay\n");
static int dolby_vision_wait_count;

/* EL stall detection for FEL EOS freeze.
 *
 * When the EL decoder runs out of frames (EL track ends), every subsequent
 * BL vframe is held in dolby_vision_wait_metadata() indefinitely (ret=1).
 * To break this freeze we count vsync cycles spent waiting for EL on a given
 * BL PTS.  After EL_STALL_MAX_WAIT cycles we allow the frame to proceed
 * without EL.  After EL_ABSENT_THRESHOLD distinct BL frames have each timed
 * out we conclude the EL track is exhausted and set el_track_ended=true,
 * which makes every subsequent BL frame return 2 immediately (no per-frame
 * wait) so playback resumes at full speed for the remainder. */
#define EL_STALL_MAX_WAIT    1   /* vsync cycles before a single frame times out */
#define EL_ABSENT_THRESHOLD  2   /* distinct timed-out frames before fast path */
static u64  el_stall_pts_us64;
static int  el_stall_count;
static int  el_absent_frames;
static bool el_track_ended;

/* reset 1st fake frame (bit 0)*/
/*   and other fake frames (bit 1)*/
/*   and other toggle frames (bit 2) */
static uint dolby_vision_reset = (1 << 1) | (1 << 0);
module_param(dolby_vision_reset, uint, 0664);
MODULE_PARM_DESC(dolby_vision_reset, "\n dolby_vision_reset\n");

/* force run mode */
static uint dolby_vision_run_mode = 0xff; /* not force */
module_param(dolby_vision_run_mode, uint, 0664);
MODULE_PARM_DESC(dolby_vision_run_mode, "\n dolby_vision_run_mode\n");

/* number of fake frame (run mode = 1) */
#define RUN_MODE_DELAY 2
#define RUN_MODE_DELAY_GXM 3

static uint dolby_vision_run_mode_delay = RUN_MODE_DELAY;
module_param(dolby_vision_run_mode_delay, uint, 0664);
MODULE_PARM_DESC(dolby_vision_run_mode_delay, "\n dolby_vision_run_mode_delay\n");

/* reset control -- end << 8 | start */
static uint dolby_vision_reset_delay =
	(RUN_MODE_DELAY << 8) | RUN_MODE_DELAY;
module_param(dolby_vision_reset_delay, uint, 0664);
MODULE_PARM_DESC(dolby_vision_reset_delay, "\n dolby_vision_reset_delay\n");

static unsigned int dv_ll_output_mode = DOLBY_VISION_OUTPUT_MODE_HDR10;
module_param(dv_ll_output_mode, uint, 0664);
MODULE_PARM_DESC(dv_ll_output_mode, "\n dv_ll_output_mode\n");

#define DOLBY_VISION_LL_DISABLE		0
#define DOLBY_VISION_LL_YUV422				1
#define DOLBY_VISION_LL_RGB444				2
static u32 dolby_vision_ll_policy = DOLBY_VISION_LL_DISABLE;
module_param(dolby_vision_ll_policy, uint, 0664);
MODULE_PARM_DESC(dolby_vision_ll_policy, "\n dolby_vision_ll_policy\n");
static u32 last_dolby_vision_ll_policy = DOLBY_VISION_LL_DISABLE;

static unsigned int dolby_vision_src_format;
module_param(dolby_vision_src_format, uint, 0664);
MODULE_PARM_DESC(dolby_vision_src_format, "\n dolby_vision_src_format\n");

static unsigned int force_mel;
module_param(force_mel, uint, 0664);
MODULE_PARM_DESC(force_mel, "\n force_mel\n");

/*bit0: 0-> efuse, 1->no efuse; */
/*bit1: 1->ko loaded*/
/*bit2: 1-> value updated*/
static int support_info;
int get_dv_support_info(void)
{
	return support_info;
}
EXPORT_SYMBOL(get_dv_support_info);

static uint dolby_vision_on_count;
static bool dolby_vision_el_disable;

#define FLAG_FORCE_CVM				0x01
#define FLAG_BYPASS_CVM				0x02
#define FLAG_BYPASS_VPP				0x04
#define FLAG_USE_SINK_MIN_MAX		0x08
#define FLAG_CLKGATE_WHEN_LOAD_LUT	0x10
#define FLAG_SINGLE_STEP			0x20
#define FLAG_CERTIFICAION			0x40
#define FLAG_CHANGE_SEQ_HEAD		0x80
#define FLAG_DISABLE_COMPOSER		0x100
#define FLAG_BYPASS_CSC				0x200
#define FLAG_CHECK_ES_PTS			0x400
#define FLAG_DISABE_CORE_SETTING	0x800
#define FLAG_DISABLE_DMA_UPDATE		0x1000
#define FLAG_DISABLE_DOVI_OUT		0x2000
#define FLAG_FORCE_DOVI_LL			0x4000
#define FLAG_FORCE_RGB_OUTPUT		0x8000
#define FLAG_DOVI2HDR10_NOMAPPING	0x100000
#define FLAG_PRIORITY_GRAPHIC		0x200000
#define FLAG_DISABLE_LOAD_VSVDB		0x400000    // Not used
#define FLAG_DISABLE_CRC			0x800000
#define FLAG_ENABLE_EL				0x1000000   // Not used
#define FLAG_COPY_CORE1S0			0x2000000
#define FLAG_MUTE					0x4000000
#define FLAG_FORCE_HDMI_PKT			0x8000000
#define FLAG_RX_EMP_VSEM			0x20000000  // Not used
#define FLAG_TOGGLE_FRAME			0x80000000

#define FLAG_FRAME_DELAY_MASK	0xf
#define FLAG_FRAME_DELAY_SHIFT	16

static unsigned int dolby_vision_flags = FLAG_BYPASS_VPP | FLAG_FORCE_CVM;
module_param(dolby_vision_flags, uint, 0664);
MODULE_PARM_DESC(dolby_vision_flags, "\n dolby_vision_flags\n");

static bool xbmc_dv_vsvdb_inject = false;
module_param(xbmc_dv_vsvdb_inject, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_vsvdb_inject, "\n xbmc_dv_vsvdb_inject\n");

static unsigned int xbmc_dv_vsvdb_inject_num = 0;
module_param(xbmc_dv_vsvdb_inject_num, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_vsvdb_inject_num, "\n xbmc_dv_vsvdb_inject_num\n");

static char *xbmc_dv_vsvdb_payload = "";
module_param(xbmc_dv_vsvdb_payload, charp, 0664);
MODULE_PARM_DESC(xbmc_dv_vsvdb_payload, "\n xbmc_dv_vsvdb_payload\n");

// 0 - no change
// 1 - limit min and max
// 2 - limit max only
// 3 - post limit min and max (do not do again unless Dolby VSVDB is changed)
// 4 - post limit max only (do not do again unless Dolby VSVDB is changed)
static unsigned int dolby_vision_dolby_vsvdb_source_lum_limit = 0;
module_param(dolby_vision_dolby_vsvdb_source_lum_limit, uint, 0664);
MODULE_PARM_DESC(dolby_vision_dolby_vsvdb_source_lum_limit, "\n dolby_vision_dolby_vsvdb_source_lum_limit\n");

static bool dolby_vision_hdr_for_lldv = false;
module_param(dolby_vision_hdr_for_lldv, bool, 0664);
MODULE_PARM_DESC(dolby_vision_hdr_for_lldv, "\n dolby_vision_hdr_for_lldv\n");

static unsigned int dolby_vision_hdr_inject = 0;
module_param(dolby_vision_hdr_inject, uint, 0664);
MODULE_PARM_DESC(dolby_vision_hdr_inject, "\n dolby_vision_hdr_inject\n");

static char *dolby_vision_hdr_payload = "";
module_param(dolby_vision_hdr_payload, charp, 0664);
MODULE_PARM_DESC(dolby_vision_hdr_payload, "\n dolby_vision_hdr_payload\n");

static bool dolby_vision_use_source_meta_levels = false;
module_param(dolby_vision_use_source_meta_levels, bool, 0664);
MODULE_PARM_DESC(dolby_vision_use_source_meta_levels, "\n dolby_vision_use_source_meta_levels\n");

static unsigned int xbmc_dv_profile = 0;
module_param(xbmc_dv_profile, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_profile, "\n xbmc_dv_profile\n");

static bool xbmc_dv_hdr10plus_conv = false;
module_param(xbmc_dv_hdr10plus_conv, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_hdr10plus_conv, "\n xbmc_dv_hdr10plus_conv\n");

static unsigned int xbmc_dv_type = 0;
module_param(xbmc_dv_type, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_type, "\n xbmc_dv_type\n");

static bool xbmc_meta_level_5 = false;
module_param(xbmc_meta_level_5, bool, 0664);
MODULE_PARM_DESC(xbmc_meta_level_5, "\n xbmc_meta_level_5\n");

// "osdst" originally gated both OSD and subtitles, now OSD only.
// Name kept for sysfs compatibility. Subtitle gating moved to subt.
static bool xbmc_meta_level_5_osdst = false;
module_param(xbmc_meta_level_5_osdst, bool, 0664);
MODULE_PARM_DESC(xbmc_meta_level_5_osdst, "\n xbmc_meta_level_5_osdst\n");

// Subtitle L5 gating, independent of OSD (split from osdst)
static bool xbmc_meta_level_5_subt = false;
module_param(xbmc_meta_level_5_subt, bool, 0664);
MODULE_PARM_DESC(xbmc_meta_level_5_subt, "\n xbmc_meta_level_5_subt\n");

// 0 (integer value for false) - subtitles OFF
// 1 (integer value for true) - subtitles ON
static unsigned int dolby_vision_subtitles = 0;
module_param(dolby_vision_subtitles, uint, 0664);
MODULE_PARM_DESC(dolby_vision_subtitles, "\n dolby_vision_subtitles\n");

// 0 (integer value for false) - xbmc OSD OFF
// 1 (integer value for true) - xbmc OSD ON
static unsigned int dolby_vision_xbmc_osd = 0;
module_param(dolby_vision_xbmc_osd, uint, 0664);
MODULE_PARM_DESC(dolby_vision_xbmc_osd, "\n dolby_vision_xbmc_osd\n");

static unsigned int dolby_vision_chroma = 0;
module_param(dolby_vision_chroma, uint, 0664);
MODULE_PARM_DESC(dolby_vision_chroma, "\n dolby_vision_chroma\n");

// SIGNAL_RANGE_SMPTE = 0
// SIGNAL_RANGE_FULL  = 1
// SIGNAL_RANGE_SDI   = 2
static unsigned int dolby_vision_signal_range = 0;
module_param(dolby_vision_signal_range, uint, 0664);
MODULE_PARM_DESC(dolby_vision_signal_range, "\n dolby_vision_signal_range\n");

/* xbmc DV video processor mode (0=off, 1=HDR, 2=HDR2, etc.) */
static unsigned int xbmc_dv_vp_tm;
module_param(xbmc_dv_vp_tm, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_vp_tm, "\n xbmc_dv_vp_tm\n");

unsigned int xbmc_dv_vp; // extern
module_param(xbmc_dv_vp, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_vp, "\n xbmc_dv_vp\n");

bool xbmc_aml_linux_force_422; // extern
module_param(xbmc_aml_linux_force_422, bool, 0664);
MODULE_PARM_DESC(xbmc_aml_linux_force_422, "\n xbmc_aml_linux_force_422\n");

/* Keep 12-bit precision through the VPP DV pipeline (DAT_CONV + DOLBY_CTRL).
 * For VS10 non-IPT output the HDMI TX 12->10 dither bit is additionally
 * enabled so the kernel dithers instead of plain-truncating; for DV tunnel
 * modes (IPT/IPT_TUNNEL) that bit is skipped and only the VPP precision
 * change applies. */
static bool xbmc_dv_deep_color;
module_param(xbmc_dv_deep_color, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_deep_color, "\n xbmc_dv_deep_color\n");

bool xbmc_dv_non_ipt; // extern
module_param(xbmc_dv_non_ipt, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_non_ipt, "\n xbmc_dv_non_ipt\n");

static bool xbmc_dv_hdr10_for_dv_ll = false;
module_param(xbmc_dv_hdr10_for_dv_ll, bool, 0664);
MODULE_PARM_DESC(xbmc_dv_hdr10_for_dv_ll, "\n xbmc_dv_hdr10_for_dv_ll\n");

static unsigned int xbmc_dv_hdr10_for_dv_ll_inject_num = 0;
module_param(xbmc_dv_hdr10_for_dv_ll_inject_num, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_hdr10_for_dv_ll_inject_num, "\n xbmc_dv_hdr10_for_dv_ll_inject_num\n");

static unsigned int xbmc_dv_el_type = 0;
module_param(xbmc_dv_el_type, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_el_type, "\n xbmc_dv_el_type\n");

static unsigned int xbmc_dv_vsvdb_source_lum_limit_num = 0;
module_param(xbmc_dv_vsvdb_source_lum_limit_num, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_vsvdb_source_lum_limit_num, "\n xbmc_dv_vsvdb_source_lum_limit_num\n");

static u16 xbmc_dv_md_source_max_pq = 0;
module_param(xbmc_dv_md_source_max_pq, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_md_source_max_pq, "\n xbmc_dv_md_source_max_pq\n");

static u16 xbmc_dv_md_source_min_pq = 0;
module_param(xbmc_dv_md_source_min_pq, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_md_source_min_pq, "\n xbmc_dv_md_source_min_pq\n");

static u16 xbmc_dv_md_level_6_max_lum = 0;
module_param(xbmc_dv_md_level_6_max_lum, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_md_level_6_max_lum, "\n xbmc_dv_md_level_6_max_lum\n");

static u16 xbmc_dv_md_level_6_min_lum = 0;
module_param(xbmc_dv_md_level_6_min_lum, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_md_level_6_min_lum, "\n xbmc_dv_md_level_6_min_lum\n");

static u16 xbmc_dv_md_level_6_max_cll = 0;
module_param(xbmc_dv_md_level_6_max_cll, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_md_level_6_max_cll, "\n xbmc_dv_md_level_6_max_cll\n");

static u16 xbmc_dv_md_level_6_max_fall = 0;
module_param(xbmc_dv_md_level_6_max_fall, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_md_level_6_max_fall, "\n xbmc_dv_md_level_6_max_fall\n");

static u32 xbmc_dv_hdr10_max_lum = 0;
module_param(xbmc_dv_hdr10_max_lum, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_hdr10_max_lum, "\n xbmc_dv_hdr10_max_lum\n");

static u32 xbmc_dv_hdr10_min_lum = 0;
module_param(xbmc_dv_hdr10_min_lum, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_hdr10_min_lum, "\n xbmc_dv_hdr10_min_lum\n");

/* VS10 ->SDR brightness boost: cap the source's declared peak luminance
 * (DV source_max_pq / HDR10 mastering peak) before control_path so the
 * DV library tone-maps for a dimmer source and lifts the SDR output.
 * 0 = off, 1 = auto (cap at the content's MaxCLL - brightness without
 * clipping), >= 100 = manual assumed source peak in nits. The *->SDR
 * column of dolby_vision_target_lum_max is ignored by the library
 * (proven on-device), so this is the working lever.
 */
static u32 xbmc_dv_sdr_src_max_nits = 0;
module_param(xbmc_dv_sdr_src_max_nits, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_sdr_src_max_nits, "\n xbmc_dv_sdr_src_max_nits\n");

/* VS10 DV->SDR: keep the source's ETSI extension metadata (L1 per-shot
 * anchors + L2 creative SDR trims) instead of stripping it before
 * control_path. 0 = strip (avdvplus R8 behavior, static tone curve),
 * 1 = keep (per-frame Dolby display management, default). */
static u32 xbmc_dv_sdr_keep_ext = 1;
module_param(xbmc_dv_sdr_keep_ext, uint, 0664);
MODULE_PARM_DESC(xbmc_dv_sdr_keep_ext, "\n xbmc_dv_sdr_keep_ext\n");

static u16 xbmc_dv_hdr10_max_cll = 0;
module_param(xbmc_dv_hdr10_max_cll, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_hdr10_max_cll, "\n xbmc_dv_hdr10_max_cll\n");

static u16 xbmc_dv_hdr10_max_fall = 0;
module_param(xbmc_dv_hdr10_max_fall, ushort, 0664);
MODULE_PARM_DESC(xbmc_dv_hdr10_max_fall, "\n xbmc_dv_hdr10_max_fall\n");

/* Active area detection: Kodi detects black borders via FFmpeg software
 * decode and writes the detected offsets here. The kernel injects them
 * as L5 metadata when the source L5 is absent or all-zero. */
static bool xbmc_detect_active_area;
module_param(xbmc_detect_active_area, bool, 0664);
MODULE_PARM_DESC(xbmc_detect_active_area, "\n xbmc_detect_active_area\n");

static bool xbmc_live_frame_l5 = true;
module_param(xbmc_live_frame_l5, bool, 0644);
MODULE_PARM_DESC(xbmc_live_frame_l5, "Allow same-picture native P8.1 L5 measurements");

static bool xbmc_clamp_l5;
module_param(xbmc_clamp_l5, bool, 0664);
MODULE_PARM_DESC(xbmc_clamp_l5, "Reduce oversized authored L5 borders using live P8.1 measurements");

static bool xbmc_live_frame_l5_trace;
module_param(xbmc_live_frame_l5_trace, bool, 0644);

static u16 xbmc_detected_l5_top;
module_param(xbmc_detected_l5_top, ushort, 0664);
MODULE_PARM_DESC(xbmc_detected_l5_top, "\n xbmc_detected_l5_top\n");

static u16 xbmc_detected_l5_bottom;
module_param(xbmc_detected_l5_bottom, ushort, 0664);
MODULE_PARM_DESC(xbmc_detected_l5_bottom, "\n xbmc_detected_l5_bottom\n");

static u16 xbmc_detected_l5_left;
module_param(xbmc_detected_l5_left, ushort, 0664);
MODULE_PARM_DESC(xbmc_detected_l5_left, "\n xbmc_detected_l5_left\n");

static u16 xbmc_detected_l5_right;
module_param(xbmc_detected_l5_right, ushort, 0664);
MODULE_PARM_DESC(xbmc_detected_l5_right, "\n xbmc_detected_l5_right\n");

/* L5 active-area override (Kodi service.p3i.override addon). Independent
 * namespace from xbmc_detected_l5_* so the detect and override paths can
 * coexist without one zeroing the other's values during teardown. When
 * xbmc_force_l5_override is true, the L5 substitution and append paths
 * use these xbmc_override_l5_* values regardless of source RPU L5 state.
 * "0,0,0,0" is a legitimate override meaning "treat the stream as having
 * no bars / full active frame".
 * With xbmc_l5_override_additive also set, the override offsets are ADDED
 * to each frame's source L5 instead of replacing it (Kodi auto-letterbox
 * for cropped encodes: the override carries the player-added padding, the
 * RPU carries the per-scene baked bars — the sink needs the sum). Frames
 * without a source L5 block emit the override values alone. */
static bool xbmc_force_l5_override = false;
module_param(xbmc_force_l5_override, bool, 0664);
MODULE_PARM_DESC(xbmc_force_l5_override, "\n xbmc_force_l5_override - replace source L5 with xbmc_override_l5_* even when source L5 is non-zero\n");

static bool xbmc_l5_override_additive = false;
module_param(xbmc_l5_override_additive, bool, 0664);
MODULE_PARM_DESC(xbmc_l5_override_additive, "\n xbmc_l5_override_additive - add xbmc_override_l5_* to the source frame L5 instead of replacing it\n");

static u16 xbmc_override_l5_top;
module_param(xbmc_override_l5_top, ushort, 0664);
MODULE_PARM_DESC(xbmc_override_l5_top, "\n xbmc_override_l5_top\n");

static u16 xbmc_override_l5_bottom;
module_param(xbmc_override_l5_bottom, ushort, 0664);
MODULE_PARM_DESC(xbmc_override_l5_bottom, "\n xbmc_override_l5_bottom\n");

static u16 xbmc_override_l5_left;
module_param(xbmc_override_l5_left, ushort, 0664);
MODULE_PARM_DESC(xbmc_override_l5_left, "\n xbmc_override_l5_left\n");

static u16 xbmc_override_l5_right;
module_param(xbmc_override_l5_right, ushort, 0664);
MODULE_PARM_DESC(xbmc_override_l5_right, "\n xbmc_override_l5_right\n");

/*bit0:reset core1 reg; bit1:reset core2 reg;bit2:reset core3 reg*/
/*bit3: reset core1 lut; bit4: reset core2 lut*/
static unsigned int force_update_reg;
module_param(force_update_reg, uint, 0664);
MODULE_PARM_DESC(force_update_reg, "\n force_update_reg\n");

#define DV_NAME_LEN_MAX 32

static unsigned int htotal_add = 0x140;
static unsigned int vtotal_add = 0x40;
static unsigned int vsize_add;
static unsigned int vwidth = 0x8;
static unsigned int hwidth = 0x8;
static unsigned int vpotch = 0x10;
static unsigned int hpotch = 0x8;
static unsigned int g_htotal_add = 0x40;
static unsigned int g_vtotal_add = 0x80;
static unsigned int g_vsize_add;
static unsigned int g_vwidth = 0x18;
static unsigned int g_hwidth = 0x10;
static unsigned int g_vpotch = 0x10;
static unsigned int g_hpotch = 0x10;

/*dma size:1877x2x64 bit = 30032 byte*/
static unsigned int dma_size = 30032;
static dma_addr_t dma_paddr;
static void *dma_vaddr;
static unsigned int dma_start_line = 0x400;

#define CRC_BUFF_SIZE (256 * 1024)
static char *crc_output_buf;
static u32 crc_output_buff_off;
static u32 crc_count;
static u32 crc_bypass_count;
static u32 setting_update_count;
static s32 crc_read_delay;

static u32 core1_disp_hsize;
static u32 core1_disp_vsize;
static u32 vsync_count;
#define FLAG_VSYNC_CNT 10
#define MAX_TRANSITION_DELAY 5
#define MIN_TRANSITION_DELAY 2
#define MAX_CORE3_MD_SIZE 128 /*512byte*/

static bool is_osd_off;
static bool force_reset_core2;
static int core1_switch;
static int core3_switch;
static bool force_set_lut;

/*core reg must be set at first time. bit0 is for core2, bit1 is for core3*/
static u32 first_reseted;
static char *ko_info;

module_param(vtotal_add, uint, 0664);
MODULE_PARM_DESC(vtotal_add, "\n vtotal_add\n");
module_param(vpotch, uint, 0664);
MODULE_PARM_DESC(vpotch, "\n vpotch\n");

/* for core2 timing setup tuning */
/* g_vtotal_add << 24 | g_vsize_add << 16 */
/* | g_vwidth << 8 | g_vpotch */
static unsigned int g_vtiming;
module_param(g_vtiming, uint, 0664);
MODULE_PARM_DESC(g_vtiming, "\n vpotch\n");

/* Target display min luminance handed to the DV control path, in
 * 0.0001 nit units. The stock 50 (0.005 nits) makes every VS10
 * mapping floor video black at PQ code ~77 (10-bit), visible as
 * black crush below code ~80 on PQ output (github CoreELEC #83).
 * 1 (0.0001 nits) keeps the floor at PQ code ~65, one step above
 * reference black.
 */
static unsigned int dolby_vision_target_min = 1;
module_param(dolby_vision_target_min, uint, 0664);
MODULE_PARM_DESC(dolby_vision_target_min, "\n dolby_vision_target_min\n");

static unsigned int dolby_vision_target_lum_max[9] = { 
	4000, 1000, 100,  // DOVI => DOVI/HDR/SDR
	1000, 1000, 100,  // HDR  => DOVI/HDR/SDR
	600,  1000, 100   // SDR  => DOVI/HDR/SDR
};
module_param_array(dolby_vision_target_lum_max, int, NULL, 0664);
MODULE_PARM_DESC(dolby_vision_target_lum_max, "\n dolby_vision_target_lum_max\n");

static unsigned int (*dolby_vision_target_max)[3] = (unsigned int (*)[3])dolby_vision_target_lum_max;

static unsigned int dolby_vision_default_max[3][3] = {
	{ 4000, 4000, 100 }, /* DOVI => DOVI/HDR/SDR */
	{ 1000, 1000, 100 }, /* HDR =>  DOVI/HDR/SDR */
	{ 600, 1000, 100 },  /* SDR =>  DOVI/HDR/SDR */
};

/* dolby_vision_target_max only has rows for DOVI/HDR10/SDR; map the
 * extended source formats onto the matching row so e.g. HLG input uses
 * the HDR row (incl. the *->SDR target luminance) instead of reading
 * past the table.
 */
static int target_lum_src(int src_format)
{
	switch (src_format) {
	case FORMAT_DOVI:
	case FORMAT_DOVI_LL:
		return FORMAT_DOVI;
	case FORMAT_HDR10:
	case FORMAT_HLG:
	case FORMAT_HDR10PLUS:
	case FORMAT_CUVA:
		return FORMAT_HDR10;
	default:
		return FORMAT_SDR;
	}
}

/* 12-bit PQ codes for 100..10000 nits in 100-nit steps (SMPTE ST 2084
 * inverse EOTF, code = round(4095 * PQ(nits / 10000))). Matches the
 * anchors used by the DV output packet code (1000->3079, 2000->3388,
 * 4000->3696, 10000->4095).
 */
static const u16 nits_to_pq12_tbl[100] = {
	2081, 2372, 2547, 2672, 2771, 2851, 2920, 2979, 3032, 3079,
	3121, 3160, 3196, 3229, 3260, 3289, 3316, 3341, 3365, 3388,
	3410, 3431, 3451, 3470, 3488, 3505, 3522, 3538, 3554, 3569,
	3583, 3597, 3611, 3624, 3637, 3649, 3662, 3673, 3685, 3696,
	3707, 3718, 3728, 3738, 3748, 3758, 3767, 3776, 3785, 3794,
	3803, 3811, 3820, 3828, 3836, 3844, 3852, 3859, 3867, 3874,
	3881, 3888, 3895, 3902, 3909, 3916, 3922, 3929, 3935, 3941,
	3947, 3953, 3959, 3965, 3971, 3977, 3982, 3988, 3994, 3999,
	4004, 4010, 4015, 4020, 4025, 4030, 4035, 4040, 4045, 4050,
	4055, 4059, 4064, 4068, 4073, 4077, 4082, 4086, 4091, 4095,
};

static u16 sdr_src_nits_to_pq12(u32 nits)
{
	u32 idx;

	if (nits < 100)
		nits = 100;
	if (nits > 10000)
		nits = 10000;
	idx = (nits - 100 + 50) / 100; /* nearest 100-nit step */
	if (idx > 99)
		idx = 99;
	return nits_to_pq12_tbl[idx];
}

/* Resolve xbmc_dv_sdr_src_max_nits to effective nits: 0 = off,
 * 1 = auto (use the content's MaxCLL when sane), >= 100 = manual
 * ceiling: titles with a sane MaxCLL below it get the full auto
 * treatment (no clipping), brighter titles are treated as peaking at
 * the ceiling (content above it clips). The ceiling doubles as the
 * assumed peak when MaxCLL is missing (and for HLG, which has none).
 */
static u32 sdr_src_boost_nits(u32 max_cll)
{
	u32 cll = (max_cll >= 100 && max_cll <= 10000) ? max_cll : 0;

	if (xbmc_dv_sdr_src_max_nits >= 100)
		return (cll && cll < xbmc_dv_sdr_src_max_nits) ?
			cll : xbmc_dv_sdr_src_max_nits;
	if (xbmc_dv_sdr_src_max_nits == 1)
		return cll;
	return 0;
}

static unsigned int dolby_vision_graphic_min = 50; /* 0.0001 */
static unsigned int dolby_vision_graphic_max; /* 100 */
static unsigned int old_dolby_vision_graphic_max;
module_param(dolby_vision_graphic_min, uint, 0664);
MODULE_PARM_DESC(dolby_vision_graphic_min, "\n dolby_vision_graphic_min\n");
module_param(dolby_vision_graphic_max, uint, 0664);
MODULE_PARM_DESC(dolby_vision_graphic_max, "\n dolby_vision_graphic_max\n");

/* 1: the player writes BT.2020 PQ RGB into the OSD plane (it composites its
 * own GUI), so core2 is told the graphics are HDR RGB instead of SDR RGB.
 */
static unsigned int dolby_vision_graphic_pq;
module_param(dolby_vision_graphic_pq, uint, 0664);
MODULE_PARM_DESC(dolby_vision_graphic_pq, "\n osd graphics are bt2020 pq\n");

/* PQ graphics for core2: declared by the player, never in VP mode */
static unsigned int graphic_pq_active(void)
{
	return READ_ONCE(dolby_vision_graphic_pq) && !READ_ONCE(xbmc_dv_vp);
}

/* The PQ graphics state core2 was last configured with: recorded only when
 * control_path accepted a setting built with it (parse_metadata), so a
 * change that lands on a vsync whose parse fails is not taken as applied.
 * is_graphic_changed asks for a re-parse at most GRAPHIC_PQ_TRIES times per
 * new state.
 */
#define GRAPHIC_PQ_TRIES 8
static unsigned int applied_graphic_pq;
static unsigned int parsed_graphic_pq;
static unsigned int graphic_pq_target;
static unsigned int graphic_pq_tries;

static unsigned int dv_HDR10_graphics_max = 300;
module_param(dv_HDR10_graphics_max, uint, 0664);
MODULE_PARM_DESC(dv_HDR10_graphics_max, "\n dv_HDR10_graphics_max\n");
static unsigned int dv_graphic_blend_test;
module_param(dv_graphic_blend_test, uint, 0664);
MODULE_PARM_DESC(dv_graphic_blend_test, "\n dv_graphic_blend_test\n");

static unsigned int dv_target_graphics_max[3][3] = {
	{ 300, 316, 380 }, /* DOVI => DOVI/HDR/SDR */
	{ 300, 316, 100 }, /* HDR =>  DOVI/HDR/SDR */
	{ 300, 316, 100 }, /* SDR =>  DOVI/HDR/SDR */
};
static unsigned int dv_target_graphics_LL_max[3][3] = {
	{ 300, 316, 100 }, /* DOVI => DOVI/HDR/SDR */
	{ 210, 316, 100 }, /* HDR =>  DOVI/HDR/SDR */
	{ 300, 316, 100 }, /* SDR =>  DOVI/HDR/SDR */
};

/*these two parameters form OSD*/
static unsigned int osd_graphic_width = 1920;
static unsigned int osd_graphic_height = 1080;
/* OSD mode changes can publish new dimensions while vsync consumes them. */
static u32 pending_osd_graphic_size = (1920U << 16) | 1080;

static unsigned int dv_cert_graphic_width = 1920;
static unsigned int dv_cert_graphic_height = 1080;
module_param(dv_cert_graphic_width, uint, 0664);
MODULE_PARM_DESC(dv_cert_graphic_width, "\n dv_cert_graphic_width\n");
module_param(dv_cert_graphic_height, uint, 0664);
MODULE_PARM_DESC(dv_cert_graphic_height, "\n dv_cert_graphic_height\n");

static unsigned int enable_tunnel;
static u32 vpp_data_422T0444_backup;

/* 0: video priority 1: graphic priority */
static unsigned int dolby_vision_graphics_priority;
module_param(dolby_vision_graphics_priority, uint, 0664);
MODULE_PARM_DESC(dolby_vision_graphics_priority, "\n dolby_vision_graphics_priority\n");

static unsigned int atsc_sei = 1;

module_param(atsc_sei, uint, 0664);
MODULE_PARM_DESC(atsc_sei, "\n atsc_sei\n");

static struct dv_atsc p_atsc_md;

unsigned int debug_dolby;
module_param(debug_dolby, uint, 0664);
MODULE_PARM_DESC(debug_dolby, "\n debug_dolby\n");

static unsigned int debug_dolby_frame = 0xffff;
module_param(debug_dolby_frame, uint, 0664);
MODULE_PARM_DESC(debug_dolby_frame, "\n debug_dolby_frame\n");

#define pr_dolby_dbg(fmt, args...)\
	do {\
		if (debug_dolby)\
			pr_info("DOLBY: " fmt, ## args);\
	} while (0)
#define pr_dolby_error(fmt, args...)\
	pr_info("DOLBY ERROR: " fmt, ## args)
#define dump_enable \
	((debug_dolby_frame >= 0xffff) || \
	(debug_dolby_frame + 1 == frame_count))

#define single_step_enable \
	(((debug_dolby_frame >= 0xffff) || \
	((debug_dolby_frame + 1) == frame_count)) && \
	(debug_dolby & 0x80))

#define DV_CORE1_RECONFIG_CNT 2
#define DV_CORE2_RECONFIG_CNT 120

static bool dolby_vision_on;
static bool dolby_vision_core1_on;
static u32 dolby_vision_core1_on_cnt;
static bool dolby_vision_wait_on;
static u32 dolby_vision_core2_on_cnt;

module_param(dolby_vision_wait_on, bool, 0664);
MODULE_PARM_DESC(dolby_vision_wait_on, "\n dolby_vision_wait_on\n");
static bool dolby_vision_on_in_uboot;
static bool dolby_vision_wait_init;
static unsigned int frame_count;
static struct hdr10_parameter hdr10_param;
static struct master_display_info_s hdr10_data;

static char *md_buf[2];
static char *comp_buf[2];
static char *drop_md_buf[2];
static char *drop_comp_buf[2];

static int current_id = 1;

static int backup_comp_size;
static int backup_md_size;
static struct dovi_setting_s dovi_setting;
static struct dovi_setting_s new_dovi_setting;

static bool tv_dovi_setting_update_flag;
static bool dovi_setting_video_flag;
static struct platform_device *dovi_pdev;
static bool vsvdb_config_set_flag;

#define CP_FLAG_CHANGE_TC       0x000010
#define CP_FLAG_CHANGE_TC2      0x000020
#define CP_FLAG_CONST_TC2       0x200000
#define CP_FLAG_CHANGE_ALL         0xffffffff
/* update all core */
static u32 stb_core_setting_update_flag = CP_FLAG_CHANGE_ALL;
static bool stb_core2_const_flag;

/* 256+(256*4+256*2)*4/8 64bit */
#define STB_DMA_TBL_SIZE (256+(256*4+256*2)*4/8)
static u64 stb_core1_lut[STB_DMA_TBL_SIZE];

static bool mel_mode;
static bool osd_update;
static bool enable_fel;
static bool bypass_all_vpp_pq;

/*0: not debug mode; 1:force bypass vpp pq; 2:force enable vpp pq*/
/*3: force do nothing*/
static u32 debug_bypass_vpp_pq;

static bool module_installed;

#define MAX_PARAM   8
static inline bool is_dv_ll(void)
{
	return (dolby_vision_flags & FLAG_FORCE_DOVI_LL) || (dolby_vision_ll_policy >= DOLBY_VISION_LL_YUV422);
}
static inline bool is_meson_gxm(void)
{
	return (dv_meson_dev.cpu_id == _CPU_MAJOR_ID_GXM);
}

static inline bool is_meson_g12(void)
{
	return (dv_meson_dev.cpu_id == _CPU_MAJOR_ID_G12);
}

static inline bool is_meson_sc2(void)
{
	return (dv_meson_dev.cpu_id == _CPU_MAJOR_ID_SC2);
}

static inline bool is_meson_box(void)
{
	return (is_meson_g12() || is_meson_gxm() || is_meson_sc2());
}

static inline bool is_meson_txlx(void)
{
	return (dv_meson_dev.cpu_id == _CPU_MAJOR_ID_TXLX);
}

static inline bool is_meson_txlx_stbmode(void)
{
	return is_meson_txlx();
}

static inline bool is_meson_tm2(void)
{
	return ((dv_meson_dev.cpu_id == _CPU_MAJOR_ID_TM2) || (dv_meson_dev.cpu_id == _CPU_MAJOR_ID_TM2_REVB));
}

static inline bool is_meson_tm2_stbmode(void)
{
	return is_meson_tm2();
}

static inline bool is_meson_box2(void)
{
	return (is_meson_g12() || is_meson_tm2_stbmode() || is_meson_sc2());
}

static inline int is_graphics_output_off(void)
{
	if (is_meson_box2())
		return !(READ_VPP_REG(OSD1_BLEND_SRC_CTRL) & (0xf << 8)) &&
			   !(READ_VPP_REG(OSD2_BLEND_SRC_CTRL) & (0xf << 8));
	else
		return (!(READ_VPP_REG(VPP_MISC) & (1 << 12)));
}

static u32 CORE1_BASE;
static u32 CORE1_1_BASE;
static u32 CORE2A_BASE;
static u32 CORE3_BASE;
static u32 CORETV_BASE;

static void dolby_vision_addr(void)
{
	if (is_meson_gxm() || is_meson_g12()) {
		CORE1_BASE = 0x3300;
		CORE2A_BASE = 0x3400;
		CORE3_BASE = 0x3600;
	} else if (is_meson_txlx()) {
		CORE2A_BASE = 0x3400;
		CORE3_BASE = 0x3600;
		CORETV_BASE = 0x3300;
	} else if (is_meson_tm2()) {
		CORE1_BASE = 0x3300;
		CORE1_1_BASE = 0x4400;
		CORE2A_BASE = 0x3400;
		CORE3_BASE = 0x3600;
		CORETV_BASE = 0x4300;
	} else if (is_meson_sc2()) {
		CORE1_BASE = 0x3300;
		CORE2A_BASE = 0x3400;
		CORE3_BASE = 0x3600;
	}
}

static inline u32 addr_map(u32 adr)
{

	if (adr & CORE1_OFFSET)
		adr = (adr & 0xffff) + CORE1_BASE;
	else if (adr & CORE1_1_OFFSET)
		adr = (adr & 0xffff) + CORE1_1_BASE;
	else if (adr & CORE2A_OFFSET)
		adr = (adr & 0xffff) + CORE2A_BASE;
	else if (adr & CORE3_OFFSET)
		adr = (adr & 0xffff) + CORE3_BASE;
	else if (adr & CORETV_OFFSET)
		adr = (adr & 0xffff) + CORETV_BASE;

	return adr;
}

static inline u32 VSYNC_RD_DV_REG(u32 adr)
{
	adr = addr_map(adr);
	return VSYNC_RD_MPEG_REG(adr);
}

static inline void VSYNC_WR_DV_REG(u32 adr, u32 val)
{
	adr = addr_map(adr);
	VSYNC_WR_MPEG_REG(adr, val);
}

static inline void VSYNC_WR_DV_REG_BITS(u32 adr, u32 val, u32 start, u32 len)
{
	adr = addr_map(adr);
	VSYNC_WR_MPEG_REG_BITS(adr, val, start, len);
}

static inline u32 READ_VPP_DV_REG(u32 adr)
{
	adr = addr_map(adr);
	return READ_VPP_REG(adr);
}

static inline void WRITE_VPP_DV_REG(u32 adr, const u32 val)
{
	adr = addr_map(adr);
	WRITE_VPP_REG(adr, val);
}

static unsigned int amdolby_vision_poll(struct file *file, poll_table *wait)
{
	struct amdolby_vision_dev_s *devp = file->private_data;
	unsigned int mask = 0;

	poll_wait(file, &devp->dv_queue, wait);
	mask = (POLLIN | POLLRDNORM);

	return mask;
}

static void dump_buffer(const char *prefix, const unsigned char *buffer, const size_t size)
{
  size_t i;
  if (!debug_dolby)
    return;
  if (!buffer) {
    pr_info("%s: null buffer\n", prefix);
    return;
  }

  pr_info("%s (%zu):\n", prefix, size);
  for (i = 0; i < size; i += 16) {
    size_t remaining = size - i;
    if (remaining >= 16) {
      pr_info("%02x %02x %02x %02x  %02x %02x %02x %02x  %02x %02x %02x %02x  %02x %02x %02x %02x\n",
              buffer[i],    buffer[i+1],  buffer[i+2],  buffer[i+3],
              buffer[i+4],  buffer[i+5],  buffer[i+6],  buffer[i+7],
              buffer[i+8],  buffer[i+9],  buffer[i+10], buffer[i+11],
              buffer[i+12], buffer[i+13], buffer[i+14], buffer[i+15]);
    } else {
      char line[64] = {0};
      char *ptr = line;
      size_t j;

      for (j = 0; j < remaining; j++) {
        ptr += sprintf(ptr, "%02x%s", buffer[i + j], (j + 1) % 4 == 0 ? "  " : " ");
      }
      pr_info("%s\n", line);
    }
  }
}

static void dump_u32_buffer(const char *prefix, const u32 *buffer, const size_t size, const bool reverse_4)
{
  size_t i;
  if (!buffer) {
    pr_info("%s: null buffer\n", prefix);
    return;
  }

  pr_info("%s (%zu):\n", prefix, size);
  for (i = 0; i < size; i += 4) {
    size_t remaining = size - i;
    if (remaining >= 4) {
      if (reverse_4) {
        pr_info("%08x %08x %08x %08x\n",
                buffer[i+3], buffer[i+2], buffer[i+1], buffer[i]);
      } else {
        pr_info("%08x %08x %08x %08x\n",
                buffer[i], buffer[i+1], buffer[i+2], buffer[i+3]);
      }
    } else {
      char line[64] = {0};
      char *ptr = line;
      size_t j;

      for (j = 0; j < remaining; j++) {
        if (reverse_4) {
          ptr += sprintf(ptr, "%08x%s", buffer[i + (remaining-1-j)], " ");
        } else {
          ptr += sprintf(ptr, "%08x%s", buffer[i + j], " ");
        }
      }
      pr_info("%s\n", line);
    }
  }
}

static void dump_reg_range(const char *prefix, const u32 start_reg, const u32 end_reg)
{
  u32 i;
  pr_info("%s\n", prefix);
  for (i = start_reg; i <= end_reg; i += 4) {
    pr_info("[%4x] = %08x %08x %08x %08x\n",
            i,
            READ_VPP_DV_REG(i),
            READ_VPP_DV_REG(i+1),
            READ_VPP_DV_REG(i+2),
            READ_VPP_DV_REG(i+3));
  }
}

static int prepare_stb_dolby_core1_reg
	(u32 run_mode,
	 u32 *p_core1_dm_regs,
	 u32 *p_core1_comp_regs)
{
	int index = 0;
	int i;

	/* 4 */
	stb_core1_lut[index++] = ((u64)4 << 32) | 4;
	stb_core1_lut[index++] = ((u64)4 << 32) | 4;
	stb_core1_lut[index++] = ((u64)3 << 32) | 1;
	stb_core1_lut[index++] = ((u64)2 << 32) | 1;

	/* 1 + 14 + 10 + 1 */
	stb_core1_lut[index++] = ((u64)1 << 32) | run_mode;
  
	for (i = 0; i < 14; i++)
		stb_core1_lut[index++] = ((u64)(6 + i) << 32) | p_core1_dm_regs[i];
  
	for (i = 17; i < 27; i++)
		stb_core1_lut[index++] = ((u64)(6 + i) << 32) | p_core1_dm_regs[i - 3];
  
	stb_core1_lut[index++] = ((u64)(6 + 27) << 32) | 0;

	/* 173 + 1 */
	for (i = 0; i < 173; i++)
		stb_core1_lut[index++] = ((u64)(6 + 44 + i) << 32) | p_core1_comp_regs[i];
  
	stb_core1_lut[index++] = ((u64)3 << 32) | 1;

	if (index & 1) {
		pr_dolby_error("stb core1 reg tbl odd size\n");
		stb_core1_lut[index++] = ((u64)3 << 32) | 1;
	}
	return index;
}

static void prepare_stb_dolby_core1_lut(u32 base, u32 *p_core1_lut)
{
	u32 *p_lut;
	int i;

	p_lut = &p_core1_lut[256 * 4]; /* g2l */
	for (i = 0; i < 128; i++) {
		stb_core1_lut[base + i] =
		stb_core1_lut[base + i + 128] = ((u64)p_lut[1] << 32) | ((u64)p_lut[0] & 0xffffffff);
		p_lut += 2;
	}
	p_lut = &p_core1_lut[0]; /* 4 lut */
	for (i = 256; i < 768; i++) {
		stb_core1_lut[base + i] = ((u64)p_lut[1] << 32) | ((u64)p_lut[0] & 0xffffffff);
		p_lut += 2;
	}
}

static bool skip_cvm_tbl[2][2][4][4] = {
	{ /* core1: video */
		{ /* video priority */
			{1, 1, 0, 0}, /* dv in */
			{1, 1, 0, 0}, /* hdr in */
			{0, 0, 1, 0}, /* sdr in */
			{0, 0, 0, 0}  /* only hdmi in */
		},
		{ /* graphic priority */
			{0, 0, 0, 0}, /* dv in */
			{0, 0, 0, 0}, /* hdr in */
			{0, 0, 1, 0}, /* sdr in */
			{0, 0, 0, 0}  /* only hdmi in */
		}
	},
	{ /* core2: graphic */
		{ /* video priority */
			{0, 0, 0, 0}, /* dv in */
			{0, 0, 0, 0}, /* hdr in */
			{0, 0, 1, 0}, /* sdr in */
			{0, 0, 0, 0}  /* only hdmi in */
		},
		{ /* graphic priority */
			{0, 0, 0, 0}, /* dv in */
			{0, 0, 0, 0}, /* hdr in */
			{0, 0, 1, 0}, /* sdr in */
			{0, 0, 0, 0}  /* only hdmi in */
		}
	}
};

static bool need_skip_cvm(unsigned int is_graphic)
{
	unsigned int priority = READ_ONCE(dolby_vision_graphics_priority);
	unsigned int src = new_dovi_setting.src_format == FORMAT_INVALID ?
		FORMAT_SDR : new_dovi_setting.src_format;
	unsigned int dst = new_dovi_setting.dovi_ll_enable ?
		FORMAT_DOVI_LL : new_dovi_setting.dst_format;

	if (dolby_vision_flags & FLAG_CERTIFICAION) return false;
	if (dolby_vision_flags & FLAG_FORCE_CVM) return false;
	/* The newer library builds the core1 matrices around its own LUTs (SDR
	 * read as ~300 nits, mapped back to 100): skipping CVM there keeps the
	 * matrices but drops the mapping and over-exposes SDR->SDR. The skip only
	 * suits the original library, whose SDR->SDR LUTs are identity. */
	if (!is_graphic && dv_pending_new) return false;

	/* Keep CVM enabled for combinations without a bypass policy. */
	if (is_graphic >= ARRAY_SIZE(skip_cvm_tbl) ||
	    priority >= ARRAY_SIZE(skip_cvm_tbl[0]) ||
	    src >= ARRAY_SIZE(skip_cvm_tbl[0][0]) ||
	    dst >= ARRAY_SIZE(skip_cvm_tbl[0][0][0]))
		return false;
	return skip_cvm_tbl[is_graphic][priority][src][dst];
}

static int stb_dolby_core1_set
	(u32 *p_core1_dm_regs,
	 u32 *p_core1_comp_regs,
	 u32 *p_core1_lut,
	 int hsize,
	 int vsize,
	 int bl_enable,
	 int el_enable,
	 int el_41_mode,
	 bool dovi_src,
	 bool reset)
{
  u32 bypass_flag = 0;
  int composer_enable = el_enable;
  u32 run_mode = 0;
  int reg_size = 0;
  bool bypass_core1 = (!hsize || !vsize || !(dolby_vision_mask & 1));

  /* Report skipped settings to the applied-backend observer. */
  if (dolby_vision_on && (dolby_vision_flags & FLAG_DISABE_CORE_SETTING)) return 1;

  WRITE_VPP_DV_REG(DOLBY_TV_CLKGATE_CTRL, 0x2800);
  if (reset) {
    if (!dolby_vision_core1_on) {
      VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 9);
      VSYNC_WR_DV_REG(VIU_SW_RESET, 0);
      VSYNC_WR_DV_REG(DOLBY_TV_CLKGATE_CTRL, 0x2800);
    } else {
      reset = 0;
    }
  }

  if (!bl_enable) VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL5, 0x446);

  VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL0, 0);
  VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL1, ((hsize + 0x80) << 16) | (vsize + 0x40));
  VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL3, (hwidth << 16) | vwidth);
  VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL4, (hpotch << 16) | vpotch);
  VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL2, (hsize << 16) | vsize);
  VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL6, 0xba000000);

  if (dolby_vision_flags & FLAG_DISABLE_COMPOSER) composer_enable = 0;

  /* el dly 3, bl dly 1 after de*/
  VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL0, (el_41_mode ? (0x3 << 4) : (0x1 << 8)) | bl_enable << 0 | composer_enable << 1 | el_41_mode << 2);
  
  if (el_enable && (dolby_vision_mask & 1)) /* vd2 to core1 */
    VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 0, 17, 1);
  else /* vd2 to vpp */
    VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 1, 17, 1);

  if (dolby_vision_core1_on && !bypass_core1) /* enable core 1 */
    VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 0, 16, 1);
  else if (dolby_vision_core1_on && bypass_core1) /* bypass core 1 */
    VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 1, 16, 1);

  /* run mode = bypass, when fake frame */
  if (!bl_enable) bypass_flag |= 1;
  if (dolby_vision_flags & FLAG_BYPASS_CSC) bypass_flag |= 1 << 12; /* bypass CSC */
  if (dolby_vision_flags & FLAG_BYPASS_CVM) bypass_flag |= 1 << 13; /* bypass CVM */
  if (need_skip_cvm(0)) bypass_flag |= 1 << 13; /* bypass CVM when tunnel out */

#ifdef OLD_VERSION
  /* bypass composer to get 12bit when SDR and HDR source */
  if (!dovi_src) bypass_flag |= 1 << 14; /* bypass composer */
#endif

  if (dolby_vision_run_mode != 0xff) {
    run_mode = dolby_vision_run_mode;
  } else {
    run_mode = (0x7 << 6) | ((el_41_mode ? 3 : 1) << 2) | bypass_flag;
    if (dolby_vision_on_count < dolby_vision_run_mode_delay) {
      run_mode |= 1;
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC0, (0x200 << 10) | 0x200);
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC1, (0x200 << 10) | 0x200);
    } else if (dolby_vision_on_count == dolby_vision_run_mode_delay) {
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC0, (0x200 << 10) | 0x200);
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC1, (0x200 << 10) | 0x200);
    } else {
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC0, (0x3ff << 20) | (0x3ff << 10) | 0x3ff);
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC1, 0);
    }
  }

  if (reset) VSYNC_WR_DV_REG(DOLBY_TV_REG_START + 1, run_mode);

  /* 962e work around to fix the uv swap issue when bl:el = 1:1 */
  if (el_41_mode)
    VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL5, 0x6);
  else
    VSYNC_WR_DV_REG(DOLBY_TV_SWAP_CTRL5, 0xa);

  /* axi dma for reg table */
  reg_size = prepare_stb_dolby_core1_reg(run_mode, p_core1_dm_regs, p_core1_comp_regs);

  /* axi dma for lut table */
  prepare_stb_dolby_core1_lut(reg_size, p_core1_lut);

  if (!dolby_vision_on) {	
    /* dma1:11-0 tv_oo+g2l size, dma2:23-12 3d lut size */
    WRITE_VPP_DV_REG(DOLBY_TV_AXI2DMA_CTRL1, 0x00000080 | (reg_size << 23));
    WRITE_VPP_DV_REG(DOLBY_TV_AXI2DMA_CTRL2, (u32)dma_paddr);

    /* dma3:23-12 cvm size */
    WRITE_VPP_DV_REG(DOLBY_TV_AXI2DMA_CTRL3, 0x80100000 | dma_start_line);
    WRITE_VPP_DV_REG(DOLBY_TV_AXI2DMA_CTRL0, 0x01000062);
    WRITE_VPP_DV_REG(DOLBY_TV_AXI2DMA_CTRL0, 0x80400042);
  }

  if (reset) {
    /* dma1:11-0 tv_oo+g2l size, dma2:23-12 3d lut size */
    VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL1, 0x00000080 | (reg_size << 23));
    VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL2, (u32)dma_paddr);

    /* dma3:23-12 cvm size */
    VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL3, 0x80100000 | dma_start_line);
    VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL0, 0x01000062);
    VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL0, 0x80400042);
  }

  tv_dovi_setting_update_flag = true;
  return 0;
}

static void adjust_vpotch(void)
{
  const struct vinfo_s *vinfo = get_current_vinfo();
  int sync_duration_num = 60;

  if (is_meson_txlx_stbmode()) {

    if (vinfo && vinfo->width >= 1920 && vinfo->height >= 1080 && vinfo->field_height >= 1080)
      dma_start_line = 0x400;
    else
      dma_start_line = 0x180;

    /* adjust core2 setting to work around - fixing with 1080p24hz and 480p60hz */
    if (vinfo && vinfo->width < 1280 && vinfo->height < 720 && vinfo->field_height < 720)
      g_vpotch = 0x60;
    else
      g_vpotch = 0x20;

  } else if (is_meson_g12()) {

    if (vinfo) {
  
      if (vinfo->sync_duration_den)
        sync_duration_num = vinfo->sync_duration_num / vinfo->sync_duration_den;
      
      if (debug_dolby & 2)
        pr_dolby_dbg("vinfo %d %d %d %d %d %d\n",
               vinfo->width, vinfo->height, vinfo->field_height,
               vinfo->sync_duration_num, vinfo->sync_duration_den, sync_duration_num);

      if (vinfo->width < 1280 && vinfo->height < 720 && vinfo->field_height < 720)
        g_vpotch = 0x60;
      else if (vinfo->width == 1280 && vinfo->height == 720)
        g_vpotch = 0x38;
      else if (vinfo->width == 1280 && vinfo->height == 720 && vinfo->field_height < 720)
        g_vpotch = 0x60;
      else if (vinfo->width == 1920 && vinfo->height == 1080 && sync_duration_num < 30)
        g_vpotch = 0x60;
      else if (vinfo->width == 1920 && vinfo->height == 1080 && vinfo->field_height < 1080)
        g_vpotch = 0x60;
      else
        g_vpotch = 0x20;

      if (vinfo->width > 1920)
        htotal_add = 0xc0;
      else
        htotal_add = 0x140;

    } else {
      g_vpotch = 0x20;
    }

  } else if (is_meson_tm2_stbmode()) {

    if (vinfo) {

      if (debug_dolby & 2)
        pr_dolby_dbg("vinfo %d %d %d\n", vinfo->width, vinfo->height, vinfo->field_height);

      if ((vinfo->width < 1280) && (vinfo->height < 720) && (vinfo->field_height < 720))
        g_vpotch = 0x60;
      else if ((vinfo->width <= 1920) && (vinfo->height <= 1080) && (vinfo->field_height <= 1080))
        g_vpotch = 0x50;
      else
        g_vpotch = 0x20;
    } else {
      g_vpotch = 0x20;
    }
      
  } else if (is_meson_sc2()) {

    if (vinfo) {

      if (debug_dolby & 2)
        pr_dolby_dbg("vinfo %d %d %d\n", vinfo->width, vinfo->height, vinfo->field_height);

      if (vinfo->width < 1280 && vinfo->height < 720 && vinfo->field_height < 720)
        g_vpotch = 0x60;
      else if (vinfo->width <= 1920 && vinfo->height <= 1080 && vinfo->field_height <= 1080)
        g_vpotch = 0x50;
      else
        g_vpotch = 0x20;

      if (vinfo->width > 1920)
        htotal_add = 0xc0;
      else
        htotal_add = 0x140;

    } else {
      g_vpotch = 0x20;
    }
  }
}

static void adjust_vpotch_tv(void)
{
  const struct vinfo_s *vinfo = get_current_vinfo();

  if (is_meson_tm2()) {
    if (vinfo) {
      if (vinfo && vinfo->width >= 1920 && vinfo->height >= 1080 && vinfo->field_height >= 1080)
        dma_start_line = 0x400;
      else
        dma_start_line = 0x180;
    }
  }
}

static void dolby_core_reset(enum core_type type)
{
  switch (type) {

    case DOLBY_TVCORE:
      if (is_meson_txlx())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 9);
      else if (is_meson_tm2())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 1);

      VSYNC_WR_DV_REG(VIU_SW_RESET, 0);
      break;

    case DOLBY_CORE1A:
      if (is_meson_txlx())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 10);
      else if (is_meson_g12())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 2);
      else if (is_meson_tm2() || is_meson_sc2())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 30);

      VSYNC_WR_DV_REG(VIU_SW_RESET, 0);
      break;

    case DOLBY_CORE1B:
      if (is_meson_txlx())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 10);
      else if (is_meson_g12())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 3);
      else if (is_meson_tm2() || is_meson_sc2())
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 31);

      VSYNC_WR_DV_REG(VIU_SW_RESET, 0);
      break;

    case DOLBY_CORE2A:
      if (is_meson_tm2() || is_meson_sc2()) {
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 2);
        VSYNC_WR_DV_REG(VIU_SW_RESET, 0);
      }
      break;

    case DOLBY_CORE2B:
      if (is_meson_tm2() || is_meson_sc2()) {
        VSYNC_WR_DV_REG(VIU_SW_RESET, 1 << 3);
        VSYNC_WR_DV_REG(VIU_SW_RESET, 0);
      }
      break;

    default:      
      break;
  }
}

int dolby_vision_update_setting(void)
{
	u64 *dma_data;
	u32 size = 0;
	int i;
	u64 *p;

	if (!p_funcs_stb)
		return -1;
	if (!tv_dovi_setting_update_flag)
		return 0;
	if (dolby_vision_flags &
		FLAG_DISABLE_DMA_UPDATE) {
		tv_dovi_setting_update_flag = false;
		setting_update_count++;
		return -1;
	}
	if (!dma_vaddr)
		return -1;
	if (efuse_mode == 1) {
		tv_dovi_setting_update_flag = false;
		setting_update_count++;
		return -1;
	}
	if (is_meson_txlx_stbmode()) {
		dma_data = stb_core1_lut;
		size = 8 * STB_DMA_TBL_SIZE;
		memcpy(dma_vaddr, dma_data, size);
	}
	if (size && (debug_dolby & 0x800)) {
		p = (u64 *)dma_vaddr;
		pr_info("dma size = %d\n", STB_DMA_TBL_SIZE);
		for (i = 0; i < size / 8; i += 2)
			pr_info("%016llx, %016llx\n", p[i], p[i+1]);
	}
	tv_dovi_setting_update_flag = false;
	setting_update_count = frame_count;
	return -1;
}
EXPORT_SYMBOL(dolby_vision_update_setting);

#include "dv_lib_output.h"

static int dolby_core1_set
  (u32 *p_core1_dm_regs,
   u32 *p_core1_comp_regs,
   u32 *p_core1_lut,
   int hsize,
   int vsize,
   int bl_enable,
   int el_enable,
   int el_41_mode,
   bool dovi_src,
   bool reset)
{
  u32 bypass_flag = 0;
  int composer_enable = bl_enable && el_enable && (dolby_vision_mask & 1);
  int i;
  bool set_lut = false;
  u32 *last_dm = (u32 *)&dovi_setting.dm_reg1;
  u32 *last_comp = (u32 *)&dovi_setting.comp_reg;
  bool bypass_core1 = (!hsize || !vsize || !(dolby_vision_mask & 1));
  int dolby_copy_core1s0 = (dolby_vision_flags & FLAG_COPY_CORE1S0) && is_meson_tm2_stbmode();

  /* G12A: make sure the BL is enable for the very 1st frame*/
  /* Register: dolby_path_ctrl[0] = 0 to enable BL*/
  /*           dolby_path_ctrl[1] = 0 to enable EL*/
  /*           dolby_path_ctrl[2] = 0 to enable OSD*/
  if (is_meson_box2() && frame_count == 1 && dolby_vision_core1_on == 0) {

    pr_dolby_dbg("((%s %d, register DOLBY_PATH_CTRL: %x))\n", __func__, __LINE__, VSYNC_RD_DV_REG(DOLBY_PATH_CTRL));

    if ((VSYNC_RD_DV_REG(DOLBY_PATH_CTRL) & 0x1) != 0) {
      pr_dolby_dbg("BL is disable for 1st frame. Re-enable BL\n");
      VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 0, 1);
      pr_dolby_dbg("((%s %d, enable_bl, DOLBY_PATH_CTRL: %x))\n", __func__, __LINE__, VSYNC_RD_DV_REG(DOLBY_PATH_CTRL));
    }
    if (el_enable) {
      if ((VSYNC_RD_DV_REG(DOLBY_PATH_CTRL) & 0x10) != 0) {
        pr_dolby_dbg("((%s %d enable el))\n", __func__, __LINE__);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 1, 1);
        pr_dolby_dbg("((%s %d, enable_el, DOLBY_PATH_CTRL: %x))\n", __func__, __LINE__, VSYNC_RD_DV_REG(DOLBY_PATH_CTRL));
      }
    }
  }

  /* Report skipped settings to the applied-backend observer. */
  if (dolby_vision_on && (dolby_vision_flags & FLAG_DISABE_CORE_SETTING)) return 1;

  if (dolby_vision_flags & FLAG_DISABLE_COMPOSER) composer_enable = 0;

  if (force_update_reg & 8) set_lut = true;

  if (force_update_reg & 1) reset = true;

  if (dolby_vision_on_count == dolby_vision_run_mode_delay) reset = true;

  if ((!dolby_vision_on || reset) && bl_enable) {
    dolby_core_reset(DOLBY_CORE1A);
    reset = true;
  }

  if (dolby_vision_flags & FLAG_CERTIFICAION) reset = true;
  
  if (dolby_vision_core1_on && dolby_vision_core1_on_cnt < DV_CORE1_RECONFIG_CNT) {
    reset = true;
    dolby_vision_core1_on_cnt++;
  }

  if (stb_core_setting_update_flag & CP_FLAG_CHANGE_TC) set_lut = true;

  if ((bl_enable && el_enable && (dolby_vision_mask & 1)) || dolby_copy_core1s0) {

    if (is_meson_box2()) /* vd2 to core1 */
      VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 1, 1);
    else /* vd2 to core1 */
      VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 0, 17, 1);

  } else {

    if (is_meson_box2()) /* vd2 to vpp */
      VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 1, 1, 1);
    else /* vd2 to vpp */
      VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 1, 17, 1);
  }

  if ((is_meson_box2()) && bl_enable) {

    if (get_vpu_mem_pd_vmod(VPU_DOLBY1A) == VPU_MEM_POWER_DOWN || 
        get_dv_mem_power_flag(VPU_DOLBY1A) == VPU_MEM_POWER_DOWN)
      dv_mem_power_on(VPU_DOLBY1A);

    if (get_vpu_mem_pd_vmod(VPU_PRIME_DOLBY_RAM) == VPU_MEM_POWER_DOWN || 
        get_dv_mem_power_flag(VPU_PRIME_DOLBY_RAM) == VPU_MEM_POWER_DOWN)
      dv_mem_power_on(VPU_PRIME_DOLBY_RAM);
  }

  VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0);	
  VSYNC_WR_DV_REG(DOLBY_CORE1_SWAP_CTRL1, ((hsize + 0x80) << 16) | (vsize + 0x40));
  VSYNC_WR_DV_REG(DOLBY_CORE1_SWAP_CTRL3, (hwidth << 16) | vwidth);
  VSYNC_WR_DV_REG(DOLBY_CORE1_SWAP_CTRL4, (hpotch << 16) | vpotch);
  VSYNC_WR_DV_REG(DOLBY_CORE1_SWAP_CTRL2, (hsize << 16) | vsize);
  VSYNC_WR_DV_REG(DOLBY_CORE1_SWAP_CTRL5, 0xa);

  VSYNC_WR_DV_REG(DOLBY_CORE1_DMA_CTRL, 0x0);
  VSYNC_WR_DV_REG(DOLBY_CORE1_REG_START + 4, 4);
  VSYNC_WR_DV_REG(DOLBY_CORE1_REG_START + 2, 1);

  if (dolby_copy_core1s0) {

    if (get_vpu_mem_pd_vmod(VPU_DOLBY1B) == VPU_MEM_POWER_DOWN ||
        get_dv_mem_power_flag(VPU_DOLBY1B) == VPU_MEM_POWER_DOWN)
      dv_mem_power_on(VPU_DOLBY1B);

    VSYNC_WR_DV_REG(DOLBY_CORE1_1_CLKGATE_CTRL, 0);		
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_SWAP_CTRL1, ((hsize + 0x80) << 16) | (vsize + 0x40));
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_SWAP_CTRL3, (hwidth << 16) | vwidth);
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_SWAP_CTRL4, (hpotch << 16) | vpotch);
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_SWAP_CTRL2, (hsize << 16) | vsize);
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_SWAP_CTRL5, 0xa);

    VSYNC_WR_DV_REG(DOLBY_CORE1_1_DMA_CTRL, 0x0);
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_REG_START + 4, 4);
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_REG_START + 2, 1);
  }

#ifdef OLD_VERSION
  /* bypass composer to get 12bit when SDR and HDR source */
  if (!dovi_src) bypass_flag |= 1 << 0;
#endif

  if (dolby_vision_flags & FLAG_BYPASS_CSC) bypass_flag |= 1 << 1;
  if (dolby_vision_flags & FLAG_BYPASS_CVM) bypass_flag |= 1 << 2;
  /* The offset fix is in the CVM curves, so they have to run for it. */
  if (need_skip_cvm(0) && dv_pending_output != DV_OUT_CORRECTED) bypass_flag |= 1 << 2;
  if (el_41_mode) bypass_flag |= 1 << 3;
  /* VP: bypass CSC at TM>2, but keep CSC active at TM>3 — Core3 mode 0x02
   * needs proper IPT input for the OSD color fix (g_2_l degamma).
   * CVM bypass is always active at TM>1 (skips tone mapping LUTs). */
  if (xbmc_dv_vp != 0 && xbmc_dv_vp_tm > 2 && xbmc_dv_vp_tm <= 3) bypass_flag |= 1 << 1;
  if (xbmc_dv_vp != 0 && xbmc_dv_vp_tm > 1) bypass_flag |= 1 << 2; /* VP: bypass CVM */
  if (dv_pending_output == DV_OUT_FILM) bypass_flag |= (1 << 1) | (1 << 2); /* the film's own format */

  VSYNC_WR_DV_REG(DOLBY_CORE1_REG_START + 1, 0x70 | bypass_flag); /* bypass CVM and/or CSC */
  VSYNC_WR_DV_REG(DOLBY_CORE1_REG_START + 1, 0x70 | bypass_flag); /* for delay */
 
  if (dolby_copy_core1s0) {
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_REG_START + 1, 0x70 | bypass_flag); /* bypass CVM and/or CSC */
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_REG_START + 1, 0x70 | bypass_flag); /* for delay */
  }

  for (i = 0; i < 27; i++)
    if (reset || (p_core1_dm_regs[i] != last_dm[i])) 
    {    
      VSYNC_WR_DV_REG(DOLBY_CORE1_REG_START + 6 + i, p_core1_dm_regs[i]);
      if (dolby_copy_core1s0)
        VSYNC_WR_DV_REG(DOLBY_CORE1_1_REG_START + 6 + i, p_core1_dm_regs[i]);
    }

  for (i = 0; i < 173; i++)
    if (reset || p_core1_comp_regs[i] != last_comp[i]) 
    {
      VSYNC_WR_DV_REG(DOLBY_CORE1_REG_START + 6 + 44 + i, p_core1_comp_regs[i]);
      if (dolby_copy_core1s0)
        VSYNC_WR_DV_REG(DOLBY_CORE1_1_REG_START + 6 + 44 + i,p_core1_comp_regs[i]);
    }

  /* metadata program done */
  VSYNC_WR_DV_REG(DOLBY_CORE1_REG_START + 3, 1);
  if (dolby_copy_core1s0)
    VSYNC_WR_DV_REG(DOLBY_CORE1_1_REG_START + 3, 1);

  if (dv_pending_new && set_lut && !reset &&
      !memcmp(p_core1_lut, &dovi_setting.dm_lut1, sizeof(dovi_setting.dm_lut1)))
    set_lut = false;
  /* The library does not announce the curve dv_lib_patch() put in. */
  if (dv_pending_output != dv_applied_output) set_lut = true;

  if (set_lut || reset) {
    if (is_meson_gxm() && (dolby_vision_flags & FLAG_CLKGATE_WHEN_LOAD_LUT)) 
    {
      VSYNC_WR_DV_REG_BITS(DOLBY_CORE1_CLKGATE_CTRL, 2, 2, 2);
      if (dolby_copy_core1s0)
        VSYNC_WR_DV_REG_BITS(DOLBY_CORE1_1_CLKGATE_CTRL, 2, 2, 2);
    }

    VSYNC_WR_DV_REG(DOLBY_CORE1_DMA_CTRL, 0x1401);
    if (dolby_copy_core1s0)
      VSYNC_WR_DV_REG(DOLBY_CORE1_1_DMA_CTRL, 0x1401);

    for (i = 0; i < (256 * 5); i += 4) {
      VSYNC_WR_DV_REG(DOLBY_CORE1_DMA_PORT, p_core1_lut[i+3]);
      VSYNC_WR_DV_REG(DOLBY_CORE1_DMA_PORT, p_core1_lut[i+2]);
      VSYNC_WR_DV_REG(DOLBY_CORE1_DMA_PORT, p_core1_lut[i+1]);
      VSYNC_WR_DV_REG(DOLBY_CORE1_DMA_PORT, p_core1_lut[i]);
      if (dolby_copy_core1s0) {
        VSYNC_WR_DV_REG(DOLBY_CORE1_1_DMA_PORT, p_core1_lut[i+3]);
        VSYNC_WR_DV_REG(DOLBY_CORE1_1_DMA_PORT, p_core1_lut[i+2]);
        VSYNC_WR_DV_REG(DOLBY_CORE1_1_DMA_PORT, p_core1_lut[i+1]);
        VSYNC_WR_DV_REG(DOLBY_CORE1_1_DMA_PORT, p_core1_lut[i]);
      }
    }

    if (is_meson_gxm() && (dolby_vision_flags & FLAG_CLKGATE_WHEN_LOAD_LUT)) {
      VSYNC_WR_DV_REG_BITS(DOLBY_CORE1_CLKGATE_CTRL, 0, 2, 2);
      if (dolby_copy_core1s0)
        VSYNC_WR_DV_REG_BITS(DOLBY_CORE1_1_CLKGATE_CTRL, 0, 2, 2);
    }
  }

  if (dolby_vision_on_count < dolby_vision_run_mode_delay) {
      
    VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC0, (0x200 << 10) | 0x200);
    VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC1, (0x200 << 10) | 0x200);

    if (is_meson_g12())
      VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 1, 0, 1);
    else
      VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 1, 16, 1);
      
  } else {

    if (dolby_vision_on_count > dolby_vision_run_mode_delay) {
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC0, (0x3ff << 20) | (0x3ff << 10) | 0x3ff);
      VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC1, 0);
    }

    if (dolby_vision_core1_on && !bypass_core1) {

      if (is_meson_g12()) {
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 0, 1);
      } else if (is_meson_tm2_stbmode()) {
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 8, 2);

        if (dolby_copy_core1s0)
          VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 3, 10, 2);
        else
          VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 10, 2);

        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 17, 1);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 21, 1);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 24, 2);
        if (dolby_copy_core1s0) {
          VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 1, 19, 1);
          VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 1, 23, 1);
          VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 3, 26, 2);
        }
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 0, 1); /* core1 */

      } else if (is_meson_sc2()) {
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 8, 2);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 10, 2);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 17, 1);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 21, 1);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 24, 2);
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 0, 1); /* core1 */
      } else
        VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 0, 16, 1); /* enable core 1 */

    } else if (dolby_vision_core1_on && bypass_core1) {
      if (is_meson_g12())
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 1, 0, 1);
      else if (is_meson_tm2_stbmode())
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 3, 0, 2); /* core1 */
      else if (is_meson_sc2())
        VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 3, 0, 2); /* core1 */
      else
        VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 1, 16, 1); /* bypass core 1 */
    }
  }

  if (is_meson_box2()) {

    VSYNC_WR_DV_REG(DOLBY_CORE1_SWAP_CTRL0, (el_41_mode ? (0x3 << 4) : (0x0 << 4)) |
                                             bl_enable | composer_enable << 1 | el_41_mode << 2);
    if (dolby_copy_core1s0) {
      VSYNC_WR_DV_REG(DOLBY_CORE1_1_SWAP_CTRL0, (el_41_mode ? (0x3 << 4) : (0x0 << 4)) |
                                                 bl_enable | composer_enable << 1 | el_41_mode << 2);
    }
  } else
    VSYNC_WR_DV_REG(DOLBY_CORE1_SWAP_CTRL0, bl_enable << 0 | composer_enable << 1 | el_41_mode << 2); /* enable core1 */

  tv_dovi_setting_update_flag = true;
  return 0;
}

/* SDR gamma 2.2 -> linear light, scaled to match the DV library's
 * g_2_l output range (max = 103,813,904).  Core3 mode 0x02 then
 * applies OETF (linear→PQ) and POST matrix (RGB→YCbCr).
 * The library's own g_2_l is a DV-specific tone-map curve that
 * produces pink OSD on non-DV displays; this replaces it with a
 * straightforward gamma 2.2 degamma so the standard pipeline
 * converts SDR OSD to correct HDR10 output.
 * Values: round((i/255)^2.2 * 103813904) for i=0..255. */
static const u32 sdr_degamma[256] = {
	         0,        527,       2422,       5909,      11128,      18180,      27152,      38114,
	     51129,      66252,      83535,     103022,     124757,     148779,     175125,     203830,
	    234926,     268445,     304415,     342866,     383825,     427316,     473366,     521997,
	    573234,     627098,     683610,     742792,     804664,     869246,     936556,    1006614,
	   1079436,    1155042,    1233448,    1314670,    1398726,    1485631,    1575401,    1668051,
	   1763596,    1862051,    1963431,    2067749,    2175019,    2285255,    2398470,    2514678,
	   2633891,    2756122,    2881384,    3009688,    3141047,    3275473,    3412977,    3553571,
	   3697267,    3844075,    3994006,    4147072,    4303283,    4462649,    4625182,    4790891,
	   4959787,    5131880,    5307180,    5485695,    5667437,    5852415,    6040638,    6232116,
	   6426857,    6624871,    6826167,    7030754,    7238641,    7449836,    7664349,    7882187,
	   8103359,    8327874,    8555740,    8786966,    9021558,    9259526,    9500878,    9745620,
	   9993762,   10245311,   10500274,   10758660,   11020476,   11285729,   11554427,   11826577,
	  12102186,   12381263,   12663813,   12949845,   13239364,   13532379,   13828896,   14128922,
	  14432464,   14739528,   15050122,   15364253,   15681926,   16003148,   16327926,   16656267,
	  16988177,   17323662,   17662729,   18005383,   18351632,   18701482,   19054938,   19412007,
	  19772695,   20137008,   20504952,   20876533,   21251757,   21630629,   22013157,   22399345,
	  22789199,   23182725,   23579929,   23980817,   24385394,   24793665,   25205637,   25621315,
	  26040704,   26463810,   26890639,   27321195,   27755484,   28193512,   28635283,   29080804,
	  29530079,   29983114,   30439913,   30900483,   31364827,   31832952,   32304862,   32780563,
	  33260059,   33743356,   34230458,   34721371,   35216099,   35714647,   36217020,   36723224,
	  37233262,   37747140,   38264863,   38786434,   39311860,   39841144,   40374292,   40911308,
	  41452196,   41996962,   42545610,   43098144,   43654569,   44214890,   44779112,   45347237,
	  45919272,   46495221,   47075087,   47658876,   48246592,   48838238,   49433821,   50033343,
	  50636810,   51244225,   51855593,   52470918,   53090204,   53713456,   54340677,   54971873,
	  55607047,   56246203,   56889345,   57536478,   58187605,   58842731,   59501860,   60164996,
	  60832143,   61503305,   62178485,   62857689,   63540919,   64228181,   64919477,   65614812,
	  66314189,   67017613,   67725087,   68436616,   69152203,   69871852,   70595567,   71323351,
	  72055208,   72791143,   73531159,   74275260,   75023449,   75775730,   76532107,   77292584,
	  78057164,   78825851,   79598648,   80375560,   81156590,   81941741,   82731017,   83524423,
	  84321960,   85123633,   85929446,   86739402,   87553504,   88371757,   89194162,   90020725,
	  90851449,   91686337,   92525392,   93368617,   94216018,   95067596,   95923355,   96783299,
	  97647432,   98515755,   99388273,  100264990,  101145908,  102031030,  102920361,  103813904,
};

#include "dv_graphics_probe.h"
#include "dv_graphics_stability.h"

static int dolby_core2_set
  (u32 *p_core2_dm_regs,
   u32 *p_core2_lut,
   int hsize,
   int vsize,
   u32 current_update_flag)
{
  int i;
  bool set_lut = false;
  bool reset = false;
  u32 *last_dm = (u32 *)&dovi_setting.dm_reg2;
  u32 bypass_flag = 0;
  u32 update_flags = stb_core_setting_update_flag;
  u32 *upload_lut;
  bool upload, probe_held, probe_restoring;
  bool graphics_fresh = dv_graphics_stability_fresh();

  /* The caller accepts a current CHANGE only when current CONST is absent.
   * Do not let previous-frame CONST suppress that curve's transfer and leave
   * the published cache ahead of programming. Keep historical CHANGE retries.
   */
  if ((current_update_flag & CP_FLAG_CHANGE_TC2) &&
      !(current_update_flag & CP_FLAG_CONST_TC2))
    update_flags &= ~CP_FLAG_CONST_TC2;

  /* The receipt carries this CP's flags; update_flags may retain old CONST. */
  if (graphics_fresh)
    update_flags &= ~CP_FLAG_CONST_TC2;

  if (dolby_vision_on && (dolby_vision_flags & FLAG_DISABE_CORE_SETTING)) return 0;

  if (!dolby_vision_on || force_reset_core2) {
    dolby_core_reset(DOLBY_CORE2A);
    force_reset_core2 = false;
    reset = true;
  }
        
  if (dolby_vision_on && dolby_vision_core2_on_cnt < DV_CORE2_RECONFIG_CNT) {
    reset = true;
    dolby_vision_core2_on_cnt++;
  }

  if (dolby_vision_flags & FLAG_CERTIFICAION) reset = true;

  if (is_meson_gxm()) {
    if ((first_reseted & 0x1) == 0) {
      first_reseted = (first_reseted | 0x1);
      reset = true;
    }
  } else {
    if (dolby_vision_on_count == 0) reset = true;
  }

  if (force_update_reg & 0x10) set_lut = true;

  if ((force_update_reg & 2) || dv_cores_behind) reset = true;

  if (is_meson_box2()) {
    if (get_vpu_mem_pd_vmod(VPU_DOLBY2) == VPU_MEM_POWER_DOWN || get_dv_mem_power_flag(VPU_DOLBY2) == VPU_MEM_POWER_DOWN)
      dv_mem_power_on(VPU_DOLBY2);
  }

  VSYNC_WR_DV_REG(DOLBY_CORE2A_CLKGATE_CTRL, 0);
  VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL0, 0);
        
  if (is_meson_box() || is_meson_tm2_stbmode()  || reset) {
    VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL1, ((hsize + g_htotal_add) << 16) | (vsize + ((g_vtiming & 0xff000000) 
                                             ? ((g_vtiming >> 24) & 0xff) 
                                             : g_vtotal_add) + ((g_vtiming & 0xff0000) 
                                             ? ((g_vtiming >> 16) & 0xff) 
                                             : g_vsize_add)));    
    VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL2, (hsize << 16) | (vsize + ((g_vtiming & 0xff0000) 
                                             ? ((g_vtiming >> 16) & 0xff) 
                                             : g_vsize_add)));
  }

  VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL3, (g_hwidth << 16) | ((g_vtiming & 0xff00) 
                                           ? ((g_vtiming >> 8) & 0xff) 
                                           : g_vwidth));

  /* A native 2160p OSD (core2 graphics 3840 wide) jumps for a frame every
   * ~15 s at 2160p60 with the 0x20 vpotch adjust_vpotch() picks above
   * 1080p; 0x10, what the 5.15 driver programs, is clean from 2160p23.98
   * to 2160p60, GUI and DV/HDR10 playback. A 1080 OSD keeps g_vpotch.
   */
  VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL4, (g_hpotch << 16) | ((g_vtiming & 0xff) 
                                           ? (g_vtiming & 0xff)
                                           : (is_meson_g12() && hsize >= 3840)
                                           ? 0x10
                                           : g_vpotch));

  if (is_meson_txlx_stbmode())
    VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL5, 0xf8000000);
  else if (is_meson_box2())
    VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL5,  0xa8000000);
  else
    VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL5, 0x0);

  VSYNC_WR_DV_REG(DOLBY_CORE2A_DMA_CTRL, 0x0);
  VSYNC_WR_DV_REG(DOLBY_CORE2A_REG_START + 2, 1);

  if (need_skip_cvm(1)) bypass_flag |= 1 << 0;
  if (xbmc_dv_vp != 0 && xbmc_dv_vp_tm > 1) bypass_flag |= 1 << 0; /* VP: bypass CVM */

  VSYNC_WR_DV_REG(DOLBY_CORE2A_REG_START + 2, 1);
  VSYNC_WR_DV_REG(DOLBY_CORE2A_REG_START + 1, 2 | bypass_flag);
  VSYNC_WR_DV_REG(DOLBY_CORE2A_REG_START + 1, 2 | bypass_flag);
  VSYNC_WR_DV_REG(DOLBY_CORE2A_CTRL, 0);
  VSYNC_WR_DV_REG(DOLBY_CORE2A_CTRL, 0);

  /* may be set already but .... (from OSMC) TODO: whats at offset 23? */
  p_core2_dm_regs[23] = vsize << 16 | (hsize & 0xffff);

  for (i = 0; i < 24; i++) {
    if (reset || p_core2_dm_regs[i] != last_dm[i]) {
      VSYNC_WR_DV_REG(DOLBY_CORE2A_REG_START + 6 + i, p_core2_dm_regs[i]);
      set_lut = true;
    }
  }

  if (dv_pending_new && !set_lut &&
      memcmp(p_core2_lut, &dovi_setting.dm_lut2, sizeof(dovi_setting.dm_lut2)))
    set_lut = true;
  /* CONST has priority: this frame's LUT is invalid when both bits are set. */
  if (update_flags & CP_FLAG_CONST_TC2)
    set_lut = false;
  else if (update_flags & CP_FLAG_CHANGE_TC2)
    set_lut = true;
  if (dv_pending_new && set_lut && !reset &&
      !memcmp(p_core2_lut, &dovi_setting.dm_lut2, sizeof(dovi_setting.dm_lut2)))
    set_lut = false;

  if (debug_dolby & 2)
    pr_dolby_dbg("core2a g_potch %x %x, reset %d, set_lut %d, flag %x\n",
                 g_hpotch, g_vpotch, reset, set_lut,
                 update_flags);

  /* A fresh accepted graphics request must reach the port loop even if
   * its bytes equal the cache (for example an off/on intent generation). */
  if (graphics_fresh)
    set_lut = true;

  /* core2 metadata program done */

  VSYNC_WR_DV_REG(DOLBY_CORE2A_REG_START + 3, 1);

  upload = set_lut || reset || force_set_lut;
  upload_lut = dv_graphics_probe_select(p_core2_lut, p_core2_dm_regs,
      current_update_flag, reset, &upload, &probe_held, &probe_restoring);
  if (!upload)
    dv_graphics_probe_dma(p_core2_lut, upload_lut, current_update_flag,
        reset, set_lut, force_set_lut, false, probe_held, probe_restoring);
  if (upload) {

    if (is_meson_gxm() && (dolby_vision_flags & FLAG_CLKGATE_WHEN_LOAD_LUT))
      VSYNC_WR_DV_REG_BITS(DOLBY_CORE2A_CLKGATE_CTRL, 2, 2, 2);

    if (xbmc_dv_vp != 0 && xbmc_dv_vp_tm > 3) {
      /* VP: Replace the library's DV tone-map g_2_l with standard
       * gamma 2.2 → linear degamma.  The library's curve causes pink
       * OSD on non-DV displays.  sdr_degamma is pre-scaled to the
       * library's 103.8M output range so a2b/c2d/Core3 work unchanged.
       * Core3 mode 0x02 OETF then applies linear→PQ correctly.
       *
       * Match the library's OSD brightness: read the library's g_2_l
       * peak (entry 255) before overriding — it already reflects the
       * current graphic_max/target_max configuration.  Scale our
       * gamma 2.2 curve to that same peak so VP brightness tracks
       * the DV OSD Brightness slider consistently with Player-led. */
      u32 lib_peak = p_core2_lut[1024 + 255];
      int j;
      if (lib_peak == 0)
        lib_peak = sdr_degamma[255];
      for (j = 0; j < 256; j++)
        p_core2_lut[1024 + j] =
          (u32)((u64)sdr_degamma[j] * lib_peak / sdr_degamma[255]);
    }

    dv_graphics_probe_dma(p_core2_lut, upload_lut, current_update_flag,
        reset, set_lut, force_set_lut, true, probe_held, probe_restoring);
    VSYNC_WR_DV_REG(DOLBY_CORE2A_DMA_CTRL, 0x1401);

    for (i = 0; i < (256 * 5); i += 4) {
      VSYNC_WR_DV_REG(DOLBY_CORE2A_DMA_PORT, upload_lut[i + 3]);
      VSYNC_WR_DV_REG(DOLBY_CORE2A_DMA_PORT, upload_lut[i + 2]);
      VSYNC_WR_DV_REG(DOLBY_CORE2A_DMA_PORT, upload_lut[i + 1]);
      VSYNC_WR_DV_REG(DOLBY_CORE2A_DMA_PORT, upload_lut[i]);
    }

    dv_graphics_probe_requested(probe_held, probe_restoring);
    if (!probe_held && !probe_restoring)
      dv_graphics_stability_requested();

    /* core2 lookup table program done */

    if (is_meson_gxm() && (dolby_vision_flags & FLAG_CLKGATE_WHEN_LOAD_LUT))
      VSYNC_WR_DV_REG_BITS(DOLBY_CORE2A_CLKGATE_CTRL, 0, 2, 2);

  }
  force_set_lut = false;

  /* enable core2 */
  VSYNC_WR_DV_REG(DOLBY_CORE2A_SWAP_CTRL0, 1);

  return 0;
}

bool is_core3_mute_reg(int index)
{
  return (index == 12) ||                  // ipt_scale for ipt
         (index >= 16 && index <= 17) ||   // rgb2yuv scale for yuv 
         (index >= 5 && index <= 9);       // lms2rgb coeff for rgb 
}

static int dolby_core3_set
  (u32 md_count,
   u32 *p_core3_dm_regs,
   u32 *p_core3_md_regs,
   int hsize,
   int vsize,
   int scramble_en,
   u8 pps_state)
{
  int i;
  int vsize_hold = 0x10;
  u32 diag_mode = 0;
  u32 cur_dv_mode = dolby_vision_mode;
  u32 *last_dm = (u32 *)&dovi_setting.dm_reg3;
  bool reset = false;
  u32 diag_enable = 0;
  bool reset_post_table = false;

  if (new_dovi_setting.diagnostic_enable || new_dovi_setting.dovi_ll_enable)
    diag_enable = 1;

  if (dolby_vision_on && (dolby_vision_flags & FLAG_DISABE_CORE_SETTING))
    return 0;

  if (!dolby_vision_on || (dolby_vision_flags & FLAG_CERTIFICAION))
    reset = true;

  if ((force_update_reg & 4) || dv_cores_behind) reset = true;

  if (is_meson_gxm()) {
    if ((first_reseted & 0x2) == 0) {
      first_reseted = (first_reseted | 0x2);
      reset = true;
    }
  } else {
    if (dolby_vision_on_count == 0) reset = true;
  }

  if ((cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL ||
       cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_IPT) && diag_enable) {

    cur_dv_mode = dv_ll_output_mode & 0xff;

    if (is_meson_box2()) {
      diag_mode = (dolby_vision_ll_policy == DOLBY_VISION_LL_YUV422) ? 0x20 : 3;
    } else {
      diag_mode = 3;
    }
  }

  if (dolby_vision_on && (last_dolby_vision_ll_policy != dolby_vision_ll_policy ||
                          new_dovi_setting.mode_changed ||
                          new_dovi_setting.vsvdb_changed ||
                          pps_state)) {

    last_dolby_vision_ll_policy = dolby_vision_ll_policy;
    new_dovi_setting.vsvdb_changed = 0;
    new_dovi_setting.mode_changed = 0;

    if (is_meson_box() || is_meson_tm2_stbmode() || is_meson_sc2()) {

      if ((new_dovi_setting.dovi_ll_enable && new_dovi_setting.diagnostic_enable == 0) ||
          cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_HDR10 ||
          cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_SDR10 ||
          cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_SDR8) {
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 3, 6, 2); /* post matrix */
        VSYNC_WR_DV_REG_BITS(VPP_MATRIX_CTRL, 1, 0, 1); /* post matrix */
      } else {
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 6, 2); /* post matrix */
        VSYNC_WR_DV_REG_BITS(VPP_MATRIX_CTRL, 0, 0, 1); /* post matrix */
      }

    } else if (is_meson_txlx_stbmode()) {

      if (pps_state == 2) {
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 0, 1); /* skip pps/dither/cm */
        VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x08000800);
      } else if (pps_state == 1) {
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 0, 1); /* enable pps/dither/cm */
        VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x20002000);
      }

      if (new_dovi_setting.dovi_ll_enable && new_dovi_setting.diagnostic_enable == 0) {
        /*bypass gainoff to vks */
        /*enable wn tp vks*/
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 2, 1);
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 1, 1);
        VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x8000800);
        VSYNC_WR_DV_REG_BITS(VPP_MATRIX_CTRL, 1, 0, 1); /* post matrix */
      } else {
        /* bypass wm tp vks*/
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 2, 1);
        VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 1, 1);
        VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x20002000);
        VSYNC_WR_DV_REG_BITS(VPP_MATRIX_CTRL, 0, 0, 1);
      }
    }
    reset_post_table = true;
  }

  /* flush post matrix table when ll mode or HDR10/SDR output mode and setting changed */
  /* Core3 HDR10/SDR modes output RGB, needs POST matrix for RGB->YUV conversion */
  if ((new_dovi_setting.dovi_ll_enable ||
       cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_HDR10 ||
       cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_SDR10 ||
       cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_SDR8) &&
      new_dovi_setting.diagnostic_enable == 0 &&
      dolby_vision_on && (reset_post_table || reset || memcmp(&p_core3_dm_regs[18], &last_dm[18], 32)))
    enable_rgb_to_yuv_matrix_for_dvll(1, &p_core3_dm_regs[18], 12);

  if (is_meson_box2()) {
    if (get_vpu_mem_pd_vmod(VPU_DOLBY_CORE3) == VPU_MEM_POWER_DOWN ||
        get_dv_mem_power_flag(VPU_DOLBY_CORE3) == VPU_MEM_POWER_DOWN)
      dv_mem_power_on(VPU_DOLBY_CORE3);
  }

  VSYNC_WR_DV_REG(DOLBY_CORE3_CLKGATE_CTRL, 0);
  VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL1, ((hsize + htotal_add) << 16) | (vsize + vtotal_add + vsize_add + vsize_hold * 2));
  VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL2, (hsize << 16) | (vsize + vsize_add));
  VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL3, (0x80 << 16) | vsize_hold);
  VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL4, (0x04 << 16) | vsize_hold);
  VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL5, 0x0000);

  if (cur_dv_mode != DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL)
    VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL6, 0);
  else
    VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL6, 0x10000000);  /* swap UV */

  VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 5, 7);
  VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 4, 4);
  VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 4, 2);
  VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 2, 1);
      
  /* Control Register, address 0x04 2:0 RW */
  /* Output_operating mode*/
  /*   00- IPT 12 bit 444 bypass Dolby Vision output*/
  /*   01- IPT 12 bit tunnelled over RGB 8 bit 444, dolby vision output*/
  /*   02- HDR10 output, RGB 10 bit 444 PQ*/
  /*   03- Deep color SDR, RGB 10 bit 444 Gamma*/
  /*   04- SDR, RGB 8 bit 444 Gamma*/
  /* The newer display-led output contains YCC rather than legacy IPT; the
   * film's own format needs the mode that packs without converting. */
  if (dv_pending_new && dv_pending_output != DV_OUT_FILM && !new_dovi_setting.dovi_ll_enable &&
      (cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL ||
       cur_dv_mode == DOLBY_VISION_OUTPUT_MODE_IPT))
    cur_dv_mode = 5;
  VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 1, cur_dv_mode);
  VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 1, cur_dv_mode);

  /* for delay */

  for (i = 0; i < 26; i++) {
    if (reset || p_core3_dm_regs[i] != last_dm[i] || is_core3_mute_reg(i)) {
      if ((dolby_vision_flags & FLAG_MUTE) && is_core3_mute_reg(i))
        VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 0x6 + i, 0);
      else
        VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 0x6 + i, p_core3_dm_regs[i]);
    }
  }

  /* from addr 0x18 */

  if (scramble_en) {
    if (md_count > 204) {
      pr_dolby_error("core3 metadata size %d > 204 !\n", md_count);
    } else {
      for (i = 0; i < md_count; i++) {
#ifdef FORCE_HDMI_META
        if (i == 20 && p_core3_md_regs[i] == 0x5140a3e)
          VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 0x24 + i, (p_core3_md_regs[i] & 0xffffff00) | 0x80);
        else
#endif
          VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 0x24 + i, p_core3_md_regs[i]);
      }
      for (; i < (MAX_CORE3_MD_SIZE + 1); i++) 
        VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 0x24 + i, 0);
    }
  }

  /* from addr 0x90 */

  /* core3 metadata program done */

  VSYNC_WR_DV_REG(DOLBY_CORE3_REG_START + 3, 1);

  VSYNC_WR_DV_REG(DOLBY_CORE3_DIAG_CTRL, diag_mode);

  if ((dolby_vision_flags & FLAG_CERTIFICAION) && !(dolby_vision_flags & FLAG_DISABLE_CRC))
    VSYNC_WR_DV_REG(DOLBY_CORE3_CRC_CTRL, 1);

  /* enable core3 */
  VSYNC_WR_DV_REG(DOLBY_CORE3_SWAP_CTRL0, 1);

  return 0;
}

// Used externally
void update_graphic_width_height(unsigned int width,
                                 unsigned int height)
{
  WRITE_ONCE(pending_osd_graphic_size, (width << 16) | (height & 0xffff));
}

void update_graphic_status(void)
{
  osd_update = true;
  pr_dolby_dbg("osd update, need toggle\n");
}

/* When core2 may take a new graphic_pq state: while video runs, or with
 * graphics only once the "Need update core2 first" loop has run out. Not
 * while the DV core starts up without video (a restart at a playlist
 * change): a forced apply there counts as a core2 on and starts that loop,
 * a reset, reprogram and HDMI packet every vsync until video arrives, and
 * even a plain parse of a new graphics format on the first video frame,
 * before core1 is on, was seen to leave the sink (still locking onto the
 * tunnel) at "no signal". False while the DV core is off. If the core is on
 * with no video and that loop never started, a change waits for video or
 * for the core to go off.
 */
static bool graphic_pq_may_change(void)
{
  return dolby_vision_core1_on ||
         (dolby_vision_on &&
          dolby_vision_core2_on_cnt >= DV_CORE2_RECONFIG_CNT);
}

static int is_graphic_changed(void)
{
  const u32 size = READ_ONCE(pending_osd_graphic_size);
  const u32 width = size >> 16;
  const u32 height = size & 0xffff;
  int ret = 0;

  if (is_graphics_output_off()) {
    if (!is_osd_off) {
      pr_dolby_dbg("osd off\n");
      is_osd_off = true;
      ret |= 1;
    }
  } else if (is_osd_off) {
    /* force reset core2 when osd off->on */
    force_reset_core2 = true;
    pr_dolby_dbg("osd on\n");
    is_osd_off = false;
    ret |= 2;
  }

  if (osd_graphic_width != width || osd_graphic_height != height) {

    if (debug_dolby & 0x2)
      pr_dolby_dbg("osd changed %d %d-%d %d\n",
                   osd_graphic_width, osd_graphic_height,
                   width, height);

    /* TODO: g12/tm2/sc2/t7 osd pps is after dolby core2, but */
    /* sometimes osd do crop,should monitor osd size change */
    if (!is_osd_off /*&& !is_meson_tm2() && !is_meson_sc2()*/) {
      osd_graphic_width = width;
      osd_graphic_height = height;
      ret |= 2;
    }
  }

  /* the effective state: VP mode keeps SDR graphics (see g_format) */
  {
    const unsigned int pq = graphic_pq_active();

    if (pq != graphic_pq_target) {
      graphic_pq_target = pq;
      graphic_pq_tries = 0;
    }
    /* Force it only when core2 may take it (a still frame parses
     * nothing). Never while the DV core is off: its next turn-on parses
     * the switch from scratch, and a force left armed there reloads core2
     * in the turn-on vsync.
     */
    if (applied_graphic_pq != pq && graphic_pq_tries < GRAPHIC_PQ_TRIES &&
        graphic_pq_may_change()) {
      if (debug_dolby & 0x2)
        pr_dolby_dbg("graphic pq changed %d-%d\n", applied_graphic_pq, pq);

      if (!is_osd_off) {
        graphic_pq_tries++;
        ret |= 2;

        force_set_lut = true;
      }
    }
  }

  if (old_dolby_vision_graphic_max != dolby_vision_graphic_max) {

    if (debug_dolby & 0x2)
      pr_dolby_dbg("graphic max changed %d-%d\n", old_dolby_vision_graphic_max, dolby_vision_graphic_max);

    if (!is_osd_off) {
      old_dolby_vision_graphic_max = dolby_vision_graphic_max;
      ret |= 2;

      force_set_lut = true;
    }
  }

  return ret;
}

static int cur_mute_type;
static char mute_type_str[4][4] = {
  "NON",
  "YUV",
  "RGB",
  "IPT"
};

int get_mute_type(void)
{
  if (dolby_vision_ll_policy == DOLBY_VISION_LL_RGB444)
    return MUTE_TYPE_RGB;
  else if ((dolby_vision_ll_policy == DOLBY_VISION_LL_YUV422) ||
           (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_SDR8) ||
           (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_SDR10) ||
           (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_HDR10))
    return MUTE_TYPE_YUV;
  else if ((dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT) ||
           (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL))
    return MUTE_TYPE_IPT;
  else
    return MUTE_TYPE_NONE;
}

/* Observation only: a provider lifetime must produce fresh video settings before
 * it can publish an applied backend. Do not reuse the last-programmed mode for
 * kept frames, GUI processing, or a new decoder after provider reset. */
static DEFINE_SPINLOCK(dv_backend_lock);
static u64 dv_backend_epoch = 1;
static u64 dv_backend_pending_epoch;
static int dv_backend_applied = -1;

void dolby_vision_backend_reset(void)
{
	unsigned long flags;

	spin_lock_irqsave(&dv_backend_lock, flags);
	dv_backend_epoch++;
	WRITE_ONCE(dv_graphics_probe, 0);
	dv_backend_applied = -1;
	spin_unlock_irqrestore(&dv_backend_lock, flags);
}
EXPORT_SYMBOL(dolby_vision_backend_reset);

static u64 dv_backend_generation(void)
{
	unsigned long flags;
	u64 epoch;

	spin_lock_irqsave(&dv_backend_lock, flags);
	epoch = dv_backend_epoch;
	spin_unlock_irqrestore(&dv_backend_lock, flags);
	return epoch;
}

static bool dv_graphics_probe_backend(u64 *epoch, bool newer)
{
	unsigned long flags;
	bool valid;

	spin_lock_irqsave(&dv_backend_lock, flags);
	*epoch = dv_backend_epoch;
	valid = dolby_vision_on && dolby_vision_core1_on &&
		dv_backend_applied >= 0 && (!newer || dv_backend_applied == 1) &&
		dv_backend_pending_epoch == dv_backend_epoch;
	spin_unlock_irqrestore(&dv_backend_lock, flags);
	return valid;
}

static void dv_backend_publish(bool video, unsigned int mask, u32 width, u32 height)
{
	unsigned long flags;

	spin_lock_irqsave(&dv_backend_lock, flags);
	if (!video || ((mask & 1) && (!width || !height)))
		dv_backend_applied = -1;
	else if ((mask & 1) && width && height &&
		 dv_backend_pending_epoch == dv_backend_epoch)
		dv_backend_applied = dv_pending_new ? 1 : 0;
	spin_unlock_irqrestore(&dv_backend_lock, flags);
}

static void apply_stb_core_settings
  (int enable,
   unsigned int mask,
   bool reset,
   u32 frame_size,
   u8 pps_state)
{
  const struct vinfo_s *vinfo = get_current_vinfo();
  u32 h_size = (frame_size >> 16) & 0xffff;
  u32 v_size = frame_size & 0xffff;
  u32 graphics_w = osd_graphic_width;
  u32 graphics_h = osd_graphic_height;
  u32 update_bk = stb_core_setting_update_flag;
  static u32 update_flag_more;
  int mute_type;
  u32 video_h_size, video_v_size;
  bool core1_programmed = false;
  bool skipped = dolby_vision_on && (dolby_vision_flags & FLAG_DISABE_CORE_SETTING);

  if (dv_pending_new != !!amdv_multi_dv_mode) {
    /* Never partially combine registers/LUTs from different backends. */
    mask |= 7;
    reset = true;
    force_reset_core2 = true;
    new_dovi_setting.mode_changed = 1;
    stb_core2_const_flag = false;
    stb_core_setting_update_flag = CP_FLAG_CHANGE_ALL;
    update_bk = CP_FLAG_CHANGE_ALL;
    update_flag_more = 0;
  }

  if (dv_pending_output != dv_applied_output || dv_cores_behind) {
    /* Picture, graphics, packing and metadata switch together. */
    mask |= 7;
    force_set_lut = true;
  }
  if (dv_cores_behind)
    reset = true;
  /* The graphics curve from dv_lib_patch() is always valid, and may have
   * changed without the library saying so. */
  if (dv_pending_output != DV_OUT_LIB &&
      memcmp(&new_dovi_setting.dm_lut2, &dovi_setting.dm_lut2, sizeof(dovi_setting.dm_lut2)))
    force_set_lut = true;

  if (h_size == 0xffff) h_size = 0;
  if (v_size == 0xffff) v_size = 0;
  video_h_size = h_size;
  video_v_size = v_size;

  if (stb_core_setting_update_flag != update_flag_more && (debug_dolby & 2))
    pr_dolby_dbg("%s update setting again %x->%x\n", __func__, stb_core_setting_update_flag, update_flag_more);

  stb_core_setting_update_flag |= update_flag_more;

  if (is_dolby_vision_stb_mode() && (dolby_vision_flags & FLAG_CERTIFICAION)) {
    graphics_w = dv_cert_graphic_width;
    graphics_h = dv_cert_graphic_height;
  }

  if (reset || !(mask & 2)) {
    if (READ_ONCE(dv_graphics_probe) == 2)
      dv_graphics_probe_stop("apply_reset_or_mask");
  }

  adjust_vpotch();
  if (mask & 1) {  // Core 1
    if (is_meson_txlx_stbmode()) {
      core1_programmed = stb_dolby_core1_set(
          (u32 *)&new_dovi_setting.dm_reg1,
          (  u32 *)&new_dovi_setting.comp_reg,
          (u32 *)&new_dovi_setting.dm_lut1,
          h_size,
          v_size,
          enable, /* BL enable */
          enable && new_dovi_setting.el_flag, /* EL enable */
          new_dovi_setting.el_halfsize_flag,
          new_dovi_setting.src_format == FORMAT_DOVI,
          reset) == 0;
    } else {
      core1_programmed = dolby_core1_set(
          (u32 *)&new_dovi_setting.dm_reg1,
          (u32 *)&new_dovi_setting.comp_reg,
          (u32 *)&new_dovi_setting.dm_lut1,
          h_size,
          v_size,
          enable, /* BL enable */
          enable && new_dovi_setting.el_flag, /* EL enable */
          new_dovi_setting.el_halfsize_flag,
          new_dovi_setting.src_format == FORMAT_DOVI,
          reset) == 0;
    }
  }

  if (mask & 2) {  // Core 2
    /* Decide const-vs-change from *this* frame's control_path result
     * (update_bk), not from the value after the double-apply OR above.
     * update_flag_more can raise that to CP_FLAG_CHANGE_ALL, which skips the
     * whole block and leaves the library's dm_lut2 in place — but on a frame
     * where the library reported CP_FLAG_CONST_TC2 that LUT is not valid, it
     * is only telling us to keep using the last one. Programming it blacks
     * out the OSD, and on a stream whose opening metadata never changes no
     * later frame reports either TC2 bit, so the dead curve is re-applied
     * until the first real scene change.
     * CONST keeps priority over CHANGE here on purpose: when both bits are
     * set the LUT is still invalid, so reusing the last applied curve is
     * correct (that is also what keeps a seek back to the start working). */
    if (update_bk != CP_FLAG_CHANGE_ALL) {
      // when CP_FLAG_CONST_TC2 is set,
      // set the stb_core_setting_update_flag
      // until only meeting the CP_FLAG_CONST_TC2
      if (update_bk & CP_FLAG_CONST_TC2)
        stb_core2_const_flag = true;
      else if (update_bk & CP_FLAG_CHANGE_TC2)
        stb_core2_const_flag = false;
    }
    /* Only a same-CP fresh graphics receipt can retire historical CONST.
     * Its current CP was validated without CONST by the shim/receipt helper. */
    if (dv_graphics_stability_fresh())
      stb_core2_const_flag = false;

    /* revert the core2 lut as last corret one when const case */
    if (stb_core2_const_flag && dv_pending_output == DV_OUT_LIB &&
        dv_cached_output == DV_OUT_LIB)
      memcpy(&new_dovi_setting.dm_lut2, &dovi_setting.dm_lut2, sizeof(struct dm_lut_ipcore));

    dolby_core2_set(
        (u32 *)&new_dovi_setting.dm_reg2,
        (u32 *)&new_dovi_setting.dm_lut2,
        graphics_w,
        graphics_h,
        update_bk);
  }

  if (mask & 4) { // Core 3

    // TODO: needs deeper review - check later kernel - looking for interlace?
    v_size = vinfo->height;
    if ((vinfo->width == 720  && vinfo->height == 480  && vinfo->height != vinfo->field_height) ||
        (vinfo->width == 720  && vinfo->height == 576  && vinfo->height != vinfo->field_height) ||
        (vinfo->width == 1920 && vinfo->height == 1080 && vinfo->height != vinfo->field_height) ||
        (vinfo->width == 1920 && vinfo->height == 1080 && vinfo->height != vinfo->field_height &&
         vinfo->sync_duration_num / vinfo->sync_duration_den == 50))
      v_size = v_size / 2;

    mute_type = get_mute_type();
    if ((get_video_mute() == VIDEO_MUTE_ON_DV) && (!(dolby_vision_flags & FLAG_MUTE) || cur_mute_type != mute_type)) {
      /* unmute vpp and mute by core3 */
      pr_dolby_dbg("mute %s\n", mute_type_str[mute_type]);
      VSYNC_WR_MPEG_REG(VPP_CLIP_MISC0, (0x3ff << 20) | (0x3ff << 10) | 0x3ff);
      VSYNC_WR_MPEG_REG(VPP_CLIP_MISC1, (0x0 << 20) | (0x0 << 10) | 0x0);
      cur_mute_type = mute_type;
      dolby_vision_flags |= FLAG_MUTE;
    } else if ((get_video_mute() == VIDEO_MUTE_OFF) && (dolby_vision_flags & FLAG_MUTE)) {
      /* vpp unmuted when dv mute */
      /* clean flag to unmute core3 here*/
      pr_dolby_dbg("unmute %s\n", mute_type_str[cur_mute_type]);
      cur_mute_type = MUTE_TYPE_NONE;
      dolby_vision_flags &= ~FLAG_MUTE;
    }

    dolby_core3_set(
        new_dovi_setting.md_reg3.size,
        (u32 *)&new_dovi_setting.dm_reg3,
        new_dovi_setting.md_reg3.raw_metadata,
        vinfo->width, 
        v_size, 
        dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL,
        pps_state);
  }

  stb_core_setting_update_flag = 0;
  update_flag_more = update_bk;
  dv_applied_l11 = dv_pending_new && dv_pending_l11;
  if (dv_applied_l11) {
    dv_applied_vsif = dv_pending_vsif;
    dv_applied_ci = dv_pending_ci;
  }
  WRITE_ONCE(amdv_multi_dv_mode, dv_pending_new);
  dv_cached_output = dv_pending_output;
  dv_cores_behind = skipped;
  if (!skipped) {
    dv_applied_output = dv_pending_output;
    WRITE_ONCE(xbmc_dv_source_applied, dv_applied_output == DV_OUT_FILM);
    dv_apply_black(dv_pending_black);
  }
  dv_backend_publish(enable && (dolby_vision_mask & 1), core1_programmed ? 1 : 0,
                     video_h_size, video_v_size);
}

static void osd_bypass(int bypass)
{
  static u32 osd_backup_ctrl;
  static u32 osd_backup_eotf;
  static u32 osd_backup_mtx;

  if (bypass) {
    osd_backup_ctrl = VSYNC_RD_DV_REG(VIU_OSD1_CTRL_STAT);
    osd_backup_eotf = VSYNC_RD_DV_REG(VIU_OSD1_EOTF_CTL);
    osd_backup_mtx = VSYNC_RD_DV_REG(VPP_MATRIX_CTRL);
    VSYNC_WR_DV_REG_BITS(VIU_OSD1_EOTF_CTL, 0, 31, 1);
    VSYNC_WR_DV_REG_BITS(VIU_OSD1_CTRL_STAT, 0, 3, 1);
    VSYNC_WR_DV_REG_BITS(VPP_MATRIX_CTRL, 0, 7, 1);
  } else {
    VSYNC_WR_DV_REG(VPP_MATRIX_CTRL, osd_backup_mtx);
    VSYNC_WR_DV_REG(VIU_OSD1_CTRL_STAT, osd_backup_ctrl);
    VSYNC_WR_DV_REG(VIU_OSD1_EOTF_CTL, osd_backup_eotf);
  }
}

static u32 viu_eotf_ctrl_backup;
static u32 xvycc_lut_ctrl_backup;
static u32 inv_lut_ctrl_backup;
static u32 vpp_vadj_backup;
static u32 vpp_gainoff_backup;
static u32 vpp_ve_enable_ctrl_backup;
static u32 xvycc_vd1_rgb_ctrst_backup;
static bool is_video_effect_bypass;

static void video_effect_bypass(int bypass)
{
  if (debug_bypass_vpp_pq == 1) {
    if ((dolby_vision_flags & FLAG_CERTIFICAION) || bypass_all_vpp_pq)
      dv_pq_ctl(DV_PQ_CERT);
    else
      dv_pq_ctl(DV_PQ_BYPASS);
    return;
  } else if (debug_bypass_vpp_pq == 2) {
    dv_pq_ctl(DV_PQ_REC);
    return;
  } else if (debug_bypass_vpp_pq == 3) {
    return;
  }

  if (bypass) {
    if (!is_video_effect_bypass) {
      if (is_meson_txlx()) {
        viu_eotf_ctrl_backup = VSYNC_RD_DV_REG(VIU_EOTF_CTL);
        xvycc_lut_ctrl_backup = VSYNC_RD_DV_REG(XVYCC_LUT_CTL);
        inv_lut_ctrl_backup = VSYNC_RD_DV_REG(XVYCC_INV_LUT_CTL);
        vpp_vadj_backup = VSYNC_RD_DV_REG(VPP_VADJ_CTRL);
        xvycc_vd1_rgb_ctrst_backup = VSYNC_RD_DV_REG(XVYCC_VD1_RGB_CTRST);
        vpp_ve_enable_ctrl_backup = VSYNC_RD_DV_REG(VPP_VE_ENABLE_CTRL);
        vpp_gainoff_backup = VSYNC_RD_DV_REG(VPP_GAINOFF_CTRL0);
      }
      is_video_effect_bypass = true;
    }
    if (is_meson_txlx()) {
      VSYNC_WR_DV_REG(VIU_EOTF_CTL, 0);
      VSYNC_WR_DV_REG(XVYCC_LUT_CTL, 0);
      VSYNC_WR_DV_REG(XVYCC_INV_LUT_CTL, 0);
      VSYNC_WR_DV_REG(VPP_VADJ_CTRL, 0);
      VSYNC_WR_DV_REG(XVYCC_VD1_RGB_CTRST, 0);
      VSYNC_WR_DV_REG(VPP_VE_ENABLE_CTRL, 0);
      VSYNC_WR_DV_REG(VPP_GAINOFF_CTRL0, 0);
    } else {
      if ((dolby_vision_flags & FLAG_CERTIFICAION) || bypass_all_vpp_pq)
        dv_pq_ctl(DV_PQ_CERT);
      else
        dv_pq_ctl(DV_PQ_BYPASS);
    }
  } else if (is_video_effect_bypass) {
    if (is_meson_txlx()) {
      VSYNC_WR_DV_REG(VIU_EOTF_CTL, viu_eotf_ctrl_backup);
      VSYNC_WR_DV_REG(XVYCC_LUT_CTL, xvycc_lut_ctrl_backup);
      VSYNC_WR_DV_REG(XVYCC_INV_LUT_CTL, inv_lut_ctrl_backup);
      VSYNC_WR_DV_REG(VPP_VADJ_CTRL, vpp_vadj_backup);
      VSYNC_WR_DV_REG(XVYCC_VD1_RGB_CTRST, xvycc_vd1_rgb_ctrst_backup);
      VSYNC_WR_DV_REG(VPP_VE_ENABLE_CTRL, vpp_ve_enable_ctrl_backup);
      VSYNC_WR_DV_REG(VPP_GAINOFF_CTRL0, vpp_gainoff_backup);
    } else {
      dv_pq_ctl(DV_PQ_REC);
    }
    is_video_effect_bypass = false;
  }
}

static void osd_path_enable(int on)
{
  u32 i = 0;
  u32 addr_port;
  u32 data_port;
  struct hdr_osd_lut_s *lut = &hdr_osd_reg.lut_val;

  if (!on) {
    enable_osd_path(0, 0);
    VSYNC_WR_DV_REG(VIU_OSD1_EOTF_CTL, 0);
    VSYNC_WR_DV_REG(VIU_OSD1_OETF_CTL, 0);

  } else {
    enable_osd_path(1, -1);

    if ((hdr_osd_reg.viu_osd1_eotf_ctl & 0x80000000) != 0) {
      addr_port = VIU_OSD1_EOTF_LUT_ADDR_PORT;
      data_port = VIU_OSD1_EOTF_LUT_DATA_PORT;
      VSYNC_WR_DV_REG(addr_port, 0);

      for (i = 0; i < 16; i++)
        VSYNC_WR_DV_REG(data_port, lut->r_map[i * 2] | (lut->r_map[i * 2 + 1] << 16));

      VSYNC_WR_DV_REG(data_port, lut->r_map[EOTF_LUT_SIZE - 1] | (lut->g_map[0] << 16));

      for (i = 0; i < 16; i++)
        VSYNC_WR_DV_REG(data_port, lut->g_map[i * 2 + 1] | (lut->b_map[i * 2 + 2] << 16));

      for (i = 0; i < 16; i++)
        VSYNC_WR_DV_REG(data_port, lut->b_map[i * 2] | (lut->b_map[i * 2 + 1] << 16));

      VSYNC_WR_DV_REG(data_port, lut->b_map[EOTF_LUT_SIZE - 1]);

      /* load eotf matrix */
      VSYNC_WR_DV_REG(VIU_OSD1_EOTF_COEF00_01, hdr_osd_reg.viu_osd1_eotf_coef00_01);
      VSYNC_WR_DV_REG(VIU_OSD1_EOTF_COEF02_10, hdr_osd_reg.viu_osd1_eotf_coef02_10);
      VSYNC_WR_DV_REG(VIU_OSD1_EOTF_COEF11_12, hdr_osd_reg.viu_osd1_eotf_coef11_12);
      VSYNC_WR_DV_REG(VIU_OSD1_EOTF_COEF20_21, hdr_osd_reg.viu_osd1_eotf_coef20_21);
      VSYNC_WR_DV_REG(VIU_OSD1_EOTF_COEF22_RS, hdr_osd_reg.viu_osd1_eotf_coef22_rs);
      VSYNC_WR_DV_REG(VIU_OSD1_EOTF_CTL, hdr_osd_reg.viu_osd1_eotf_ctl);
    }
        
    /* restore oetf lut */
    if ((hdr_osd_reg.viu_osd1_oetf_ctl & 0xe0000000) != 0) {
      addr_port = VIU_OSD1_OETF_LUT_ADDR_PORT;
      data_port = VIU_OSD1_OETF_LUT_DATA_PORT;

      for (i = 0; i < 20; i++) {
        VSYNC_WR_DV_REG(addr_port, i);
        VSYNC_WR_DV_REG(data_port, lut->or_map[i * 2] | (lut->or_map[i * 2 + 1] << 16));
      }

      VSYNC_WR_DV_REG(addr_port, 20);
      VSYNC_WR_DV_REG(data_port, lut->or_map[41 - 1] | (lut->og_map[0] << 16));

      for (i = 0; i < 20; i++) {
        VSYNC_WR_DV_REG(addr_port, 21 + i);
        VSYNC_WR_DV_REG(data_port, lut->og_map[i * 2 + 1] | (lut->og_map[i * 2 + 2] << 16));
      }

      for (i = 0; i < 20; i++) {
        VSYNC_WR_DV_REG(addr_port, 41 + i);
        VSYNC_WR_DV_REG(data_port, lut->ob_map[i * 2] | (lut->ob_map[i * 2 + 1] << 16));
      }

      VSYNC_WR_DV_REG(addr_port, 61);
      VSYNC_WR_DV_REG(data_port, lut->ob_map[41 - 1]);
      VSYNC_WR_DV_REG(VIU_OSD1_OETF_CTL, hdr_osd_reg.viu_osd1_oetf_ctl);
    }
  }

  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_PRE_OFFSET0_1, hdr_osd_reg.viu_osd1_matrix_pre_offset0_1);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_PRE_OFFSET2, hdr_osd_reg.viu_osd1_matrix_pre_offset2);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COEF00_01, hdr_osd_reg.viu_osd1_matrix_coef00_01);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COEF02_10, hdr_osd_reg.viu_osd1_matrix_coef02_10);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COEF11_12, hdr_osd_reg.viu_osd1_matrix_coef11_12);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COEF20_21, hdr_osd_reg.viu_osd1_matrix_coef20_21);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COEF22_30, hdr_osd_reg.viu_osd1_matrix_coef22_30);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COEF31_32, hdr_osd_reg.viu_osd1_matrix_coef31_32);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COEF40_41, hdr_osd_reg.viu_osd1_matrix_coef40_41);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_COLMOD_COEF42, hdr_osd_reg.viu_osd1_matrix_colmod_coef42);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_OFFSET0_1, hdr_osd_reg.viu_osd1_matrix_offset0_1);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_OFFSET2, hdr_osd_reg.viu_osd1_matrix_offset2);
  VSYNC_WR_DV_REG(VIU_OSD1_MATRIX_CTRL, hdr_osd_reg.viu_osd1_matrix_ctrl);
}

static inline void destroy_context(void)
{
	unsigned long flags;
	spin_lock_irqsave(&dovi_lock, flags);
	if (p_funcs_stb && try_module_get(dv_legacy_owner)) {
		p_funcs_stb->control_path(FORMAT_INVALID, 0,
			comp_buf[current_id], 0, md_buf[current_id], 0,
			0, 0, 0, SIGNAL_RANGE_SMPTE, 0, 0, 0, 0, 0,
			&hdr10_param, &dv_reset_setting);
		module_put(dv_legacy_owner);
	}
	spin_unlock_irqrestore(&dovi_lock, flags);
	dv_retire_new();
}

static u32 dolby_ctrl_backup = 0x22000;
static u32 viu_misc_ctrl_backup;
static u32 vpp_matrix_backup;
static u32 vpp_dummy1_backup;
static u32 vpp_data_conv_para0_backup;
static u32 vpp_data_conv_para1_backup;
void enable_dolby_vision(int enable)
{
	bool core1 = (dolby_vision_mask & 1) && dovi_setting_video_flag;
	bool core2 = (dolby_vision_mask & 2);
	bool core3 = (dolby_vision_mask & 4);

	bool dvll = ((dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL ||
				  dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT) &&
				  dovi_setting.diagnostic_enable == 0 &&
				  dovi_setting.dovi_ll_enable);

	if (!enable)
		dolby_vision_backend_reset();

	if (enable) {
		if (!dolby_vision_on) {

			dolby_vision_wait_on = true;
			dolby_ctrl_backup = VSYNC_RD_DV_REG(VPP_DOLBY_CTRL);
			viu_misc_ctrl_backup = VSYNC_RD_DV_REG(VIU_MISC_CTRL1);
			vpp_matrix_backup = VSYNC_RD_DV_REG(VPP_MATRIX_CTRL);
			vpp_dummy1_backup = VSYNC_RD_DV_REG(VPP_DUMMY_DATA1);

			dolby_vision_core1_on = core1;

			if (is_meson_txlx()) {

				vpp_data_conv_para0_backup = VSYNC_RD_DV_REG(VPP_DAT_CONV_PARA0);
				vpp_data_conv_para1_backup = VSYNC_RD_DV_REG(VPP_DAT_CONV_PARA1);
				setting_update_count = 0;

				if (efuse_mode == 1) memset(dma_vaddr, 0x0, 8 * STB_DMA_TBL_SIZE);
				osd_bypass(1);
				if (core3) VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 3, 1); // core3 enable

				VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, !core1, 16, 1); // core1
				VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, !core1, 16, 1); // core1 (again?)
				VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, !core2, 18, 1); // core2

				if (dolby_vision_flags & FLAG_CERTIFICAION) {
					VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 7, 0, 3);		// bypass dither/PPS/SR/CM/EO/OE/vadj2/mtx/gainoff
					video_effect_bypass(1);
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x08000800);	// u12 to s12 (before vadj1) s12 to u12 (before post blend)
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x20002000);	// 12->10 before vadj2 10->12 after gainoff
				} else {
					if (dolby_vision_flags & FLAG_BYPASS_VPP) video_effect_bypass(1);
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x20002000);	// 12->10 before vadj1 10->12 before post blend
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x20002000);	// 12->10 before vadj2 10->12 after gainoff
				}

				VSYNC_WR_DV_REG(VPP_DUMMY_DATA1, 0x80200);
				VSYNC_WR_DV_REG(VPP_MATRIX_CTRL, 0);

				if (dvll) {
					u32 *reg = (u32 *)&dovi_setting.dm_reg3;
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x8000800);	// input u12 -0x800 to s12
					VSYNC_WR_DV_REG(VPP_VADJ_CTRL, 0); 				// bypass vadj
					VSYNC_WR_DV_REG(VPP_GAINOFF_CTRL0, 0);			// bypass gainoff
					VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 1, 2); 	// enable wm tp vks - bypass gainoff to vks
					enable_rgb_to_yuv_matrix_for_dvll(1, &reg[18], 12);
				} else {
					enable_rgb_to_yuv_matrix_for_dvll(0, NULL, 12);
				}

				last_dolby_vision_ll_policy = dolby_vision_ll_policy;
				pr_info("Dolby Vision STB cores turn on\n");

			} else if (is_meson_box2()) {

				hdr_osd_off();
				hdr_vd1_off();
				set_hdr_module_status(VD1_PATH, HDR_MODULE_BYPASS);

				VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, core3, 3, 1); // Core 3
				VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, !core2, 2, 1); // Core 2

				if (is_meson_g12()) {
					hdr_vd1_off();
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, !core1, 0, 1); // core 1
					if (!core1) {
						dv_mem_power_off(VPU_DOLBY1A);
						dv_mem_power_off(VPU_PRIME_DOLBY_RAM);
						VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0x55555455);
					}
				} else if (is_meson_tm2_stbmode() || is_meson_sc2()) {
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 8, 2);
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 10, 2);
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 24, 2);
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 16, 1);
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 17, 1);
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 20, 1);
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 21, 1);

					if (core1) {
						VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 0, 2); // core 1 on
					} else {
						VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 3, 0, 2); // core 1 off
						dv_mem_power_off(VPU_DOLBY1A);
						dv_mem_power_off(VPU_PRIME_DOLBY_RAM);
						VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0x55555455);
					}
				}

				if (dolby_vision_flags & FLAG_CERTIFICAION) {
					VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 7, 0, 3);		// bypass dither/PPS/SR/CM/EO/OE/vadj2/mtx/gainoff
					video_effect_bypass(1);
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x08000800);	// u12 to s12 (before vadj1) s12 to u12 (before post blend)
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x20002000);	// 12->10 before vadj2 10->12 after gainoff
				} else {
					if (dolby_vision_flags & FLAG_BYPASS_VPP) video_effect_bypass(1);
					if (xbmc_dv_deep_color) {
						/* Preserve 12-bit precision through the VPP
						 * pipeline (skip the internal 12→10→12
						 * truncations around vadj1/vadj2) to reduce
						 * banding in colour gradients.  For VS10
						 * non-IPT output the HDMI TX dither block
						 * below handles the final 12→10 step; for
						 * DV tunnel modes (IPT/IPT_TUNNEL) no 12→10
						 * runs at the HDMI TX (gated off ~40 lines
						 * down), so the extra VPP precision reaches
						 * the DV container pack step. */
						VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x08000800);	// u12↔s12 (preserve 12-bit)
						VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x08000800);	// u12↔s12 (preserve 12-bit)
						VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 12, 1);	// disable VPP 12→10 truncation
					} else {
						VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x20002000);	// 12->10 before vadj1 10->12 before post blend
						VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x20002000);	// 12->10 before vadj2 10->12 after gainoff
					}
				}

				VSYNC_WR_DV_REG(VPP_MATRIX_CTRL, 0);
				VSYNC_WR_DV_REG(VPP_DUMMY_DATA1, 0x80200);

				if (dvll) {
					u32 *reg = (u32 *)&dovi_setting.dm_reg3;
					VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, 0x8000800); // input u12 -0x800 to s12
					VSYNC_WR_DV_REG(VPP_VADJ_CTRL, 0);				// bypass vadj
					VSYNC_WR_DV_REG(VPP_GAINOFF_CTRL0, 0);			// bypass gainoff
					VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 1, 2);	// enable wm tp vks - bypass gainoff to vks
					enable_rgb_to_yuv_matrix_for_dvll(1, &reg[18], (dv_ll_output_mode >> 8) & 0xff);
				} else if (dolby_vision_mode ==
					   DOLBY_VISION_OUTPUT_MODE_HDR10 ||
					   dolby_vision_mode ==
					   DOLBY_VISION_OUTPUT_MODE_SDR10 ||
					   dolby_vision_mode ==
					   DOLBY_VISION_OUTPUT_MODE_SDR8) {
					u32 *reg = (u32 *)&dovi_setting.dm_reg3;
					/* Core3 HDR10/SDR outputs RGB, needs POST matrix */
					VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL,
						3, 6, 2); /* post matrix */
					VSYNC_WR_DV_REG_BITS(VPP_MATRIX_CTRL,
						1, 0, 1); /* post matrix */
					enable_rgb_to_yuv_matrix_for_dvll(
						1, &reg[18], 12);
				} else {
					enable_rgb_to_yuv_matrix_for_dvll(0, NULL, 12);
				}

				if (xbmc_dv_deep_color &&
				    dolby_vision_mode != DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL &&
				    dolby_vision_mode != DOLBY_VISION_OUTPUT_MODE_IPT)
					VSYNC_WR_DV_REG_BITS(VPU_HDMI_FMT_CTRL, 1, 4, 1);

				last_dolby_vision_ll_policy = dolby_vision_ll_policy;
				pr_dolby_dbg("Dolby Vision G12a turn on%s\n", dolby_vision_core1_on ? ", core1 on" : "");

				if (!dolby_vision_core1_on) frame_count = 0;

			} else {
				VSYNC_WR_DV_REG(VPP_DOLBY_CTRL,
					 (0x0 << 21) |  // cm_datx4_mode
					 (0x0 << 20) |  // reg_front_cti_bit_mode
					 (0x0 << 17) |  // vpp_clip_ext_mode 19:17
					 ((core3 ? (1 << 0) : (0 << 0)) << 16) | // vpp_dolby2_en core3
					 (0x0 << 15) |  // mat_xvy_dat_mode
					 (0x1 << 14) |  // vpp_ve_din_mode
					 (0x1 << 12) |  // mat_vd2_dat_mode 13:12
					 (0x3 << 8)  |  // vpp_dpath_sel 10:8
					 0x1f);         // vpp_uns2s_mode 7:0

				VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1,
					 (0 << 2) | // 23-20 ext mode 
					 ((dolby_vision_flags & FLAG_CERTIFICAION) ? (0 << 1) : (1 << 1)) |// 19 osd2 enable
					 (core2 ? 0 : 1), // 18 core2 bypass
					 18, 6);

				VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, !core1, 16, 1); // core1

				if ((dolby_vision_flags & FLAG_BYPASS_VPP) || (dolby_vision_flags & FLAG_CERTIFICAION))
					video_effect_bypass(1);

				VSYNC_WR_DV_REG(VPP_MATRIX_CTRL, 0);
				VSYNC_WR_DV_REG(VPP_DUMMY_DATA1, 0x20000000);

				if (dvll ||
				    dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_HDR10) {
					u32 *reg = (u32 *)&dovi_setting.dm_reg3;
					VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 3, 6, 2); // post matrix
					enable_rgb_to_yuv_matrix_for_dvll(1, &reg[18], 12);
				} else {
					enable_rgb_to_yuv_matrix_for_dvll(0, NULL, 12);
				}

				last_dolby_vision_ll_policy = dolby_vision_ll_policy;

				// disable osd effect and shadow mode
				osd_path_enable(0);
				pr_dolby_dbg("Dolby Vision turn on%s\n", dolby_vision_core1_on ? ", core1 on" : "");
			}

			dolby_vision_core1_on_cnt = 0;

		} else {

			/* DV already on: update POST matrix for mode changes.
			 * Core3 HDR10 mode outputs RGB which needs POST
			 * matrix for RGB->YUV conversion. */
			if (is_meson_box() || is_meson_tm2_stbmode() ||
			    is_meson_sc2()) {
				if (dvll || dolby_vision_mode ==
				    DOLBY_VISION_OUTPUT_MODE_HDR10 ||
				    dolby_vision_mode ==
				    DOLBY_VISION_OUTPUT_MODE_SDR10 ||
				    dolby_vision_mode ==
				    DOLBY_VISION_OUTPUT_MODE_SDR8) {
					VSYNC_WR_DV_REG_BITS(
						VPP_DOLBY_CTRL,
						3, 6, 2); /* post matrix */
					VSYNC_WR_DV_REG_BITS(
						VPP_MATRIX_CTRL,
						1, 0, 1); /* post matrix */
				} else {
					VSYNC_WR_DV_REG_BITS(
						VPP_DOLBY_CTRL,
						0, 6, 2); /* post matrix */
					VSYNC_WR_DV_REG_BITS(
						VPP_MATRIX_CTRL,
						0, 0, 1); /* post matrix */
				}
			}

			if (!dolby_vision_core1_on && core1) {

				if (is_meson_box2()) {
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 0, 0, 2); // enable core1
					hdr_vd1_off();
				} else {
					VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 0, 16, 1); // core1
				}

				dolby_vision_core1_on = true;
				dolby_vision_core1_on_cnt = 0;
				pr_dolby_dbg("Dolby Vision core1 turn on\n");

			} else if (dolby_vision_core1_on && !core1) {

				if (is_meson_box2()) {
					VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL, 3, 0, 2); // core1a
					dv_mem_power_off(VPU_DOLBY1A);
					dv_mem_power_off(VPU_PRIME_DOLBY_RAM);
					VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0x55555455);

					if (is_meson_tm2_stbmode()) {
						dv_mem_power_off(VPU_DOLBY1B);  // core1b
						VSYNC_WR_DV_REG(DOLBY_CORE1_1_CLKGATE_CTRL, 0x55555455);
						VSYNC_WR_DV_REG_BITS(DOLBY_TV_SWAP_CTRL7, 0xf, 4, 4); // coretv
						VSYNC_WR_DV_REG(DOLBY_TV_CLKGATE_CTRL, 0x55555455);
						dv_mem_power_off(VPU_DOLBY0);
						hdr_vd1_off(); // hdr core
					}

				} else {
					VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 1, 16, 1); // core1
				}

				dolby_vision_core1_on = false;
				dolby_vision_core1_on_cnt = 0;
				frame_count = 0;
				pr_dolby_dbg("Dolby Vision core1 turn off\n");

			}
		}

		dolby_vision_on = true;
		dolby_vision_wait_on = false;
		dolby_vision_wait_init = false;
		dolby_vision_wait_count = 0;
		vsync_count = 0;
		el_stall_pts_us64 = 0;
		el_stall_count = 0;
		el_absent_frames = 0;
		el_track_ended = false;

	} else {

		if (dolby_vision_on) {
			if (is_meson_txlx_stbmode()) {

				VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1, 
					(1 << 2) | // core2 bypass
					(1 << 1) | // vd2 connect to vpp
					(1 << 0),  // core1 bl bypass
					16, 3);

				VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 3, 1); // core3 disable

				osd_bypass(0);

				pr_dolby_dbg("Dolby Vision STB cores turn off\n");

			} else if (is_meson_box2()) {

				VSYNC_WR_DV_REG_BITS(DOLBY_PATH_CTRL,
					 (1 << 2) | // core2 bypass
					 (1 << 1) | // vd2 connect to vpp
					 (1 << 0),  // core1 bl bypass
					 0, 3);

				VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 3, 1); // core3 disable
				VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0x55555455); // core1a
				dv_mem_power_off(VPU_DOLBY1A);
				dv_mem_power_off(VPU_PRIME_DOLBY_RAM);

				VSYNC_WR_DV_REG(DOLBY_CORE2A_CLKGATE_CTRL, 0x55555555); // core2
				dv_mem_power_off(VPU_DOLBY2);

				VSYNC_WR_DV_REG(DOLBY_CORE3_CLKGATE_CTRL, 0x55555555); // core3
				dv_mem_power_off(VPU_DOLBY_CORE3);

				if (is_meson_tm2_stbmode()) {
					VSYNC_WR_DV_REG(DOLBY_CORE1_1_CLKGATE_CTRL, 0x55555555); // core1b
					dv_mem_power_off(VPU_DOLBY1B);

					VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL0, 0x01000042); // tv core
					VSYNC_WR_DV_REG_BITS(DOLBY_TV_SWAP_CTRL7, 0xf, 4, 4);
					VSYNC_WR_DV_REG(DOLBY_TV_CLKGATE_CTRL, 0x55555555);
					hdr_vd1_off(); // hdr core
					dv_mem_power_off(VPU_DOLBY0);
				}

				if (xbmc_dv_deep_color) {
					VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 12, 1);
					VSYNC_WR_DV_REG_BITS(VPU_HDMI_FMT_CTRL, 0, 4, 1);
				}

				pr_dolby_dbg("Dolby Vision G12a turn off\n");

			} else {

				VSYNC_WR_DV_REG_BITS(VIU_MISC_CTRL1,
					(1 << 2) | // core2 bypass
					(1 << 1) | // vd2 connect to vpp
					(1 << 0),  // core1 bl bypass
					16, 3);

				VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 16, 1); // core3 disable

				// enable osd effect and use default shadow mode
				osd_path_enable(1);

				pr_dolby_dbg("Dolby Vision turn off\n");
			}

			dv_graphics_probe_disabled();
			dv_graphics_stability_disabled();
			destroy_context();

			last_dolby_vision_ll_policy = DOLBY_VISION_LL_DISABLE;
			stb_core_setting_update_flag = CP_FLAG_CHANGE_ALL;
			stb_core2_const_flag = false;
			memset(&dovi_setting, 0, sizeof(dovi_setting));
			dovi_setting.src_format = FORMAT_SDR;

			VSYNC_WR_DV_REG(VIU_SW_RESET, 3 << 9);
			VSYNC_WR_DV_REG(VIU_SW_RESET, 0);

			if (is_meson_txlx()) {
				VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, vpp_data_conv_para0_backup);
				VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA1, vpp_data_conv_para1_backup);
				VSYNC_WR_DV_REG(DOLBY_TV_CLKGATE_CTRL, 0x2414);
				VSYNC_WR_DV_REG(DOLBY_CORE2A_CLKGATE_CTRL, 0x4);
				VSYNC_WR_DV_REG(DOLBY_CORE3_CLKGATE_CTRL, 0x414);
				VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL0, 0x01000042);
			}

			if (is_meson_gxm()) {
				VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0x55555555);
				VSYNC_WR_DV_REG(DOLBY_CORE2A_CLKGATE_CTRL, 0x55555555);
				VSYNC_WR_DV_REG(DOLBY_CORE3_CLKGATE_CTRL, 0x55555555);
			}

			VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC0, (0x3ff << 20) | (0x3ff << 10) | 0x3ff);
			VSYNC_WR_DV_REG(VPP_VD1_CLIP_MISC1, 0);
			video_effect_bypass(0);

			if (is_meson_gxm()) VSYNC_WR_DV_REG(VPP_DOLBY_CTRL, dolby_ctrl_backup);

			// always vd2 to vpp and bypass core 1
			viu_misc_ctrl_backup |= (VSYNC_RD_DV_REG(VIU_MISC_CTRL1) & 2);
			if (is_meson_gxm()) {
				if ((VSYNC_RD_DV_REG(VIU_MISC_CTRL1) & (0xff << 8)) != 0) {
					// sometimes misc_ctrl_backup didn't record afbc bits, need update afbc bit8~bit15 to 0x90
					viu_misc_ctrl_backup |= ((viu_misc_ctrl_backup & 0xFFFF90FF) | 0x9000);
				}
			}

			VSYNC_WR_DV_REG(VIU_MISC_CTRL1, viu_misc_ctrl_backup | (3 << 16));
			VSYNC_WR_DV_REG(VPP_MATRIX_CTRL, vpp_matrix_backup);
			VSYNC_WR_DV_REG(VPP_DUMMY_DATA1, vpp_dummy1_backup);
		}

		frame_count = 0;
		core1_disp_hsize = 0;
		core1_disp_vsize = 0;
		dolby_vision_on = false;
		force_reset_core2 = true;
		dolby_vision_core2_on_cnt = 0;
		dolby_vision_on_in_uboot = false;
		dolby_vision_core1_on = false;
		dolby_vision_core1_on_cnt = 0;
		dolby_vision_wait_on = false;
		dolby_vision_wait_init = false;
		dolby_vision_wait_count = 0;
		dolby_vision_status = BYPASS_PROCESS;
		el_stall_pts_us64 = 0;
		el_stall_count = 0;
		el_absent_frames = 0;
		el_track_ended = false;
		dolby_vision_target_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
		dolby_vision_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
		dolby_vision_src_format = 0;
		dolby_vision_on_count = 0;
		dolby_vision_enable = 0;
		cur_csc_type[VD1_PATH] = VPP_MATRIX_NULL;

		// clean mute flag for next time dv on
		dolby_vision_flags &= ~FLAG_MUTE;
		dv_output_disabled();

		if (!is_meson_gxm() && !is_meson_txlx()) {
			hdr_osd_off();
			hdr_vd1_off();
		}
	}
}
EXPORT_SYMBOL(enable_dolby_vision);

/*  dolby vision enhanced layer receiver*/

#define DVEL_RECV_NAME "dvel"

static inline void dvel_vf_put(struct vframe_s *vf)
{
	struct vframe_provider_s *vfp = vf_get_provider(DVEL_RECV_NAME);
	int event = 0;

	if (vfp) {
		vf_put(vf, DVEL_RECV_NAME);
		event |= VFRAME_EVENT_RECEIVER_PUT;
		vf_notify_provider(DVEL_RECV_NAME, event, NULL);
	}
}

static inline struct vframe_s *dvel_vf_peek(void)
{
	return vf_peek(DVEL_RECV_NAME);
}

static inline struct vframe_s *dvel_vf_get(void)
{
	int event = 0;
	struct vframe_s *vf = vf_get(DVEL_RECV_NAME);

	if (vf) {
		event |= VFRAME_EVENT_RECEIVER_GET;
		vf_notify_provider(DVEL_RECV_NAME, event, NULL);
	}
	return vf;
}

static struct vframe_s *dv_vf[16][2];
static void *metadata_parser;
static bool metadata_parser_reset_flag;
static char meta_buf[1024];

#include "dv_backend.h"
static bool dv_provider_is_dvbldec = true;
static bool dvel_provider_is_dveldec;

static int dvel_receiver_event_fun(int type, void *data, void *arg)
{
	char *provider_name = (char *)data;
	int i;
	unsigned long flags;

	if (type == VFRAME_EVENT_PROVIDER_UNREG) {
		pr_info("%s, provider %s unregistered\n", __func__, provider_name);
		dvel_provider_is_dveldec = false;
		spin_lock_irqsave(&dovi_lock, flags);
		for (i = 0; i < 16; i++) {
			if (dv_vf[i][0]) {
				if (dv_vf[i][1])
					dvel_vf_put(dv_vf[i][1]);
				dv_vf[i][1] = NULL;
			}
			dv_vf[i][0] = NULL;
		}

		spin_unlock_irqrestore(&dovi_lock, flags);
		if (!xbmc_dv_hdr10_for_dv_ll) memset(&hdr10_data, 0, sizeof(hdr10_data));
		memset(&hdr10_param, 0, sizeof(hdr10_param));
		frame_count = 0;
		setting_update_count = 0;
		crc_count = 0;
		crc_bypass_count = 0;
		dolby_vision_el_disable = false;
		return -1;
	} else if (type == VFRAME_EVENT_PROVIDER_QUREY_STATE) {
		return RECEIVER_ACTIVE;
	} else if (type == VFRAME_EVENT_PROVIDER_REG) {
		pr_info("%s, provider %s registered\n", __func__, provider_name);
		dvel_provider_is_dveldec =
			provider_name && !strcmp(provider_name, "dveldec");
		spin_lock_irqsave(&dovi_lock, flags);
		for (i = 0; i < 16; i++)
			dv_vf[i][0] = dv_vf[i][1] = NULL;
		spin_unlock_irqrestore(&dovi_lock, flags);
		if (!xbmc_dv_hdr10_for_dv_ll) memset(&hdr10_data, 0, sizeof(hdr10_data));
		memset(&hdr10_param, 0, sizeof(hdr10_param));
		frame_count = 0;
		setting_update_count = 0;
		crc_count = 0;
		crc_bypass_count = 0;
		dolby_vision_el_disable = false;
	}
	return 0;
}

static const struct vframe_receiver_op_s dvel_vf_receiver = {
	.event_cb = dvel_receiver_event_fun
};

static struct vframe_receiver_s dvel_vf_recv;

void dolby_vision_init_receiver(void *pdev)
{
	ulong alloc_size;
	int i;

	pr_info("%s(%s)\n", __func__, DVEL_RECV_NAME);
	vf_receiver_init(&dvel_vf_recv, DVEL_RECV_NAME, &dvel_vf_receiver, &dvel_vf_recv);
	vf_reg_receiver(&dvel_vf_recv);
	pr_info("%s: %s\n", __func__, dvel_vf_recv.name);
	dovi_pdev = (struct platform_device *)pdev;
	alloc_size = dma_size;
	alloc_size = (alloc_size + PAGE_SIZE - 1) & ~(PAGE_SIZE - 1);
	dma_vaddr = dma_alloc_coherent(&dovi_pdev->dev,
		alloc_size, &dma_paddr, GFP_KERNEL);
	for (i = 0; i < 2; i++) {
		md_buf[i] = vmalloc(MD_BUF_SIZE);
		if (md_buf[i])
			memset(md_buf[i], 0, MD_BUF_SIZE);
		comp_buf[i] = vmalloc(COMP_BUF_SIZE);
		if (comp_buf[i])
			memset(comp_buf[i], 0, COMP_BUF_SIZE);
		drop_md_buf[i] = vmalloc(MD_BUF_SIZE);
		if (drop_md_buf[i])
			memset(drop_md_buf[i], 0, MD_BUF_SIZE);
		drop_comp_buf[i] = vmalloc(COMP_BUF_SIZE);
		if (drop_comp_buf[i])
			memset(drop_comp_buf[i], 0, COMP_BUF_SIZE);
	}
}

void dolby_vision_clear_buf(void)
{
	int i;
	unsigned long flags;

	spin_lock_irqsave(&dovi_lock, flags);
	for (i = 0; i < 16; i++) {
		dv_vf[i][0] = NULL;
		dv_vf[i][1] = NULL;
	}
	spin_unlock_irqrestore(&dovi_lock, flags);
}
EXPORT_SYMBOL(dolby_vision_clear_buf);

#define MAX_FILENAME_LENGTH 64
static const char comp_file[] = "%s_comp.%04d.reg";
static const char dm_reg_core1_file[] = "%s_dm_core1.%04d.reg";
static const char dm_reg_core2_file[] = "%s_dm_core2.%04d.reg";
static const char dm_reg_core3_file[] = "%s_dm_core3.%04d.reg";
static const char dm_lut_core1_file[] = "%s_dm_core1.%04d.lut";
static const char dm_lut_core2_file[] = "%s_dm_core2.%04d.lut";

static void dump_struct(void *structure,
			int struct_length,
			const char file_string[],
			int frame_nr)
{
	char fn[MAX_FILENAME_LENGTH];
	struct file *fp;
	loff_t pos = 0;
	mm_segment_t old_fs = get_fs();

	if (frame_nr == 0)
		return;
	set_fs(KERNEL_DS);
	snprintf(fn, MAX_FILENAME_LENGTH, file_string,
		 "/data/tmp/tmp", frame_nr - 1);
	fp = filp_open(fn, O_RDWR | O_CREAT, 0666);
	if (!fp) {
		pr_info("Error open file for writing NULL\n");
	} else {
		vfs_write(fp, structure, struct_length, &pos);
		vfs_fsync(fp, 0);
		filp_close(fp, NULL);
	}
	set_fs(old_fs);
}

void dolby_vision_dump_struct(void)
{
  dump_struct(&dovi_setting.dm_reg1, sizeof(dovi_setting.dm_reg1), dm_reg_core1_file, frame_count);

  if (dovi_setting.el_flag)
    dump_struct(&dovi_setting.comp_reg, sizeof(dovi_setting.comp_reg), comp_file, frame_count);

  if (!is_graphics_output_off())
    dump_struct(&dovi_setting.dm_reg2, sizeof(dovi_setting.dm_reg2), dm_reg_core2_file, frame_count);

  dump_struct(&dovi_setting.dm_reg3, sizeof(dovi_setting.dm_reg3), dm_reg_core3_file, frame_count);
  dump_struct(&dovi_setting.dm_lut1, sizeof(dovi_setting.dm_lut1), dm_lut_core1_file, frame_count);

  if (!is_graphics_output_off())
    dump_struct(&dovi_setting.dm_lut2, sizeof(dovi_setting.dm_lut2), dm_lut_core2_file, frame_count);

  pr_dolby_dbg("setting for frame %d dumped\n", frame_count);
}
EXPORT_SYMBOL(dolby_vision_dump_struct);

static void dump_setting
	(struct dovi_setting_s *setting,
	 int frame_cnt, int debug_flag)
{

	if ((debug_flag & 0x10) && dump_enable && 0) {

		dump_u32_buffer("core1",    (u32 *)&setting->dm_reg1, 27, false);
		dump_u32_buffer("composer", (u32 *)&setting->comp_reg, 173, false);

		if (is_meson_gxm()) {

			dump_reg_range("core1 swap", DOLBY_CORE1_CLKGATE_CTRL, DOLBY_CORE1_DMA_PORT);
			dump_reg_range("core1 real reg", DOLBY_CORE1_REG_START, DOLBY_CORE1_REG_START + 5);
			dump_reg_range("core1 composer real reg", DOLBY_CORE1_REG_START + 50, DOLBY_CORE1_REG_START + 50 + 172);

		} else if (is_meson_txlx_stbmode()) {

			dump_reg_range("core1 swap", DOLBY_CORE1_CLKGATE_CTRL, DOLBY_CORE1_DMA_PORT);
			dump_reg_range("core1 real reg", DOLBY_CORE1_REG_START, DOLBY_CORE1_REG_START + 5);

		}
	}

	if ((debug_flag & 0x20) && dump_enable) {

		dump_u32_buffer("core1 lut tm_lut_i", (u32 *)&setting->dm_lut1.tm_lut_i, 256, true);
		dump_u32_buffer("core1 lut tm_lut_s", (u32 *)&setting->dm_lut1.tm_lut_s, 256, true);
		dump_u32_buffer("core1 lut sm_lut_i", (u32 *)&setting->dm_lut1.sm_lut_i, 256, true);
		dump_u32_buffer("core1 lut sm_lut_s", (u32 *)&setting->dm_lut1.sm_lut_s, 256, true);
		dump_u32_buffer("core1 lut g_2_l", (u32 *)&setting->dm_lut1.g_2_l, 256, true);
	}

	if ((debug_flag & 0x10) && dump_enable && !is_graphics_output_off()) {

		dump_u32_buffer("core2", (u32 *)&setting->dm_reg2, 24, false);

		dump_reg_range("core2 swap", DOLBY_CORE2A_CLKGATE_CTRL, DOLBY_CORE2A_DMA_PORT);
		dump_reg_range("core2 real reg", DOLBY_CORE2A_REG_START, DOLBY_CORE2A_REG_START + 5);
	}

	if ((debug_flag & 0x20) && dump_enable && !is_graphics_output_off()) {

		dump_u32_buffer("core2 lut tm_lut_i", (u32 *)&setting->dm_lut2.tm_lut_i, 256, true);
		dump_u32_buffer("core2 lut tm_lut_s", (u32 *)&setting->dm_lut2.tm_lut_s, 256, true);
		dump_u32_buffer("core2 lut sm_lut_i", (u32 *)&setting->dm_lut2.sm_lut_i, 256, true);
		dump_u32_buffer("core2 lut sm_lut_s", (u32 *)&setting->dm_lut2.sm_lut_s, 256, true);
		dump_u32_buffer("core2 lut g_2_l", (u32 *)&setting->dm_lut2.g_2_l, 256, true);

	}

	if ((debug_flag & 0x10) && dump_enable) {

		dump_u32_buffer("core3", (u32 *)&setting->dm_reg3, 26, false);

		dump_reg_range("core3 swap", DOLBY_CORE3_CLKGATE_CTRL, DOLBY_CORE3_OUTPUT_CSC_CRC);
		dump_reg_range("core3 real reg 1", DOLBY_CORE3_REG_START, DOLBY_CORE3_REG_START + 67);
		dump_reg_range("core3 real reg 2", DOLBY_CORE3_REG_START + 0xf8, DOLBY_CORE3_REG_START + 0xfe);
	}

	if ((debug_flag & 0x40) && dump_enable && dolby_vision_mode <= DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL) {

		dump_u32_buffer("core3_meta", setting->md_reg3.raw_metadata, setting->md_reg3.size, false);
	}
}

void dolby_vision_dump_setting(int debug_flag)
{
	pr_dolby_dbg("\n====== setting for frame %d ======\n", frame_count);
	dump_setting(&new_dovi_setting, frame_count, debug_flag);
	pr_dolby_dbg("=== setting for frame %d dumped ===\n\n", frame_count);
}
EXPORT_SYMBOL(dolby_vision_dump_setting);

static const struct dv_info *sink_dv_info(const struct vinfo_s *vinfo)
{
	const struct vout_device_s *vout = vinfo ? READ_ONCE(vinfo->vout_device) : NULL;

	return vout ? READ_ONCE(vout->dv_info) : NULL;
}

static int sink_support_dolby_vision(const struct vinfo_s *vinfo, struct vframe_s *vf)
{
	const struct dv_info *dv_info;

	if (dolby_vision_flags & FLAG_DISABLE_DOVI_OUT)
		return 0;

	if (!((sink_hdr_support(vinfo) & DV_SUPPORT) >> DV_SUPPORT_SHF))
		return 0;

	/* Forced DV support can be reported without an HDMI descriptor. */
	dv_info = sink_dv_info(vinfo);
	if (dv_info && vf && !dv_info->sup_2160p60hz)
	{
		if (vf->width    >= 3840 &&
		    vf->height   == 2160 &&
		    vf->duration <  3200)
			return 0;
	}

	return 1;
}

static int sink_support_hdr(const struct vinfo_s *vinfo)
{
	return sink_hdr_support(vinfo) & HDR_SUPPORT;
}

static int sink_support_hdr10_plus(const struct vinfo_s *vinfo)
{
	return sink_hdr_support(vinfo) & HDRP_SUPPORT;
}

static int current_hdr_cap = -1; /* should set when probe */
static int current_sink_available;

static int is_policy_changed(void)
{
  int ret = 0;

  if (last_dolby_vision_policy != dolby_vision_policy) { // handle policy change
    pr_dolby_dbg("policy changed %d->%d\n", last_dolby_vision_policy, dolby_vision_policy);
    last_dolby_vision_policy = dolby_vision_policy;
    ret |= 1;
  }

  if (last_dolby_vision_ll_policy != dolby_vision_ll_policy) { // handle ll policy change when dolby on
    if (dolby_vision_on) {
      pr_dolby_dbg("ll policy changed %d->%d\n", last_dolby_vision_ll_policy, dolby_vision_ll_policy);
      last_dolby_vision_ll_policy = dolby_vision_ll_policy;
      ret |= 2;
    }
  }

  if (last_dolby_vision_hdr10_policy != dolby_vision_hdr10_policy) { // handle hdr policy change
    pr_dolby_dbg("hdr10 policy changed %d->%d\n", last_dolby_vision_hdr10_policy, dolby_vision_hdr10_policy);
    last_dolby_vision_hdr10_policy = dolby_vision_hdr10_policy;
    ret |= 4;
  }

  return ret;
}

/* Kodi flips dolby_vision_xbmc_osd/dolby_vision_subtitles the moment an
 * OSD or subtitle overlay (dis)appears, but the L5 suppress gate is only
 * evaluated while composing metadata, which normally happens per new
 * frame. Poll for changes each vsync so a paused frame gets its metadata
 * rebuilt too. */
static int is_l5_gate_changed(void)
{
  static unsigned int last_xbmc_osd;
  static unsigned int last_subtitles;
  int ret = 0;

  if (last_xbmc_osd != dolby_vision_xbmc_osd ||
      last_subtitles != dolby_vision_subtitles) {
    if (xbmc_meta_level_5_osdst || xbmc_meta_level_5_subt) {
      pr_dolby_dbg("L5 gate changed: osd %u->%u subs %u->%u\n",
                   last_xbmc_osd, dolby_vision_xbmc_osd,
                   last_subtitles, dolby_vision_subtitles);
      ret = 1;
    }
    last_xbmc_osd = dolby_vision_xbmc_osd;
    last_subtitles = dolby_vision_subtitles;
  }

  return ret;
}

static bool vf_is_hdr10_plus(struct vframe_s *vf);
static bool vf_is_hdr10(struct vframe_s *vf);
static bool vf_is_hlg(struct vframe_s *vf);
static bool is_mvc_frame(struct vframe_s *vf);

static const char *input_str[8] = {
	"NONE",
	"HDR",
	"HDR+",
	"DOVI",
	"PRIME",
	"HLG",
	"SDR",
	"MVC"
};

static void update_src_format
	(enum signal_format_enum src_format, struct vframe_s *vf)
{
	enum signal_format_enum cur_format = dolby_vision_src_format;

	if (src_format == FORMAT_DOVI ||
	    src_format == FORMAT_DOVI_LL) {
		dolby_vision_src_format = 3;
	} else {
		if (vf) {
			if (vf_is_hdr10_plus(vf))
				dolby_vision_src_format = 2;
			else if (vf_is_hdr10(vf))
				dolby_vision_src_format = 1;
			else if (vf_is_hlg(vf))
				dolby_vision_src_format = 5;
			else if (is_mvc_frame(vf))
				dolby_vision_src_format = 7;
			else
				dolby_vision_src_format = 6;
		}
	}
	if (cur_format != dolby_vision_src_format) {
		pr_dolby_dbg("update src fmt: %s => %s, signal_type 0x%x, src fmt %d\n",
		             input_str[cur_format],
		             input_str[dolby_vision_src_format],
		             vf ? vf->signal_type : 0,
		             src_format);
		cur_format = dolby_vision_src_format;
	}
}

int get_dolby_vision_src_format(void)
{
	return dolby_vision_src_format;
}
EXPORT_SYMBOL(get_dolby_vision_src_format);

static enum signal_format_enum get_cur_src_format(void)
{
	int cur_format = dolby_vision_src_format;
	enum signal_format_enum ret = FORMAT_SDR;

	switch (cur_format) {
	case 1: /* HDR10 */
		ret = FORMAT_HDR10;
		break;
	case 2: /* HDR10+ */
		ret = FORMAT_HDR10PLUS;
		break;
	case 3: /* DOVI */
		ret = FORMAT_DOVI;
		break;
	case 5: /* HLG */
		ret = FORMAT_HLG;
		break;
	case 6: /* SDR */
		ret = FORMAT_SDR;
		break;
	case 7: /* MVC */
		ret = FORMAT_MVC;
		break;
	case 8: /* CUVA */
		ret = FORMAT_CUVA;
		break;
	default:
		break;
	}
	return ret;
}

static inline int mode_check(int *mode, unsigned int check_mode, enum signal_format_enum src_format, char* log)
{
  if (dolby_vision_mode != check_mode) {
    if (debug_dolby) {
      char* mode_name = "UNKNOWN";
      switch (check_mode) {
        case DOLBY_VISION_OUTPUT_MODE_IPT:        mode_name = "IPT";        break;
        case DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL: mode_name = "IPT_TUNNEL"; break;
        case DOLBY_VISION_OUTPUT_MODE_HDR10:      mode_name = "HDR10";      break;
        case DOLBY_VISION_OUTPUT_MODE_SDR10:      mode_name = "SDR10";      break;
        case DOLBY_VISION_OUTPUT_MODE_SDR8:       mode_name = "SDR8";       break;
        case DOLBY_VISION_OUTPUT_MODE_BYPASS:     mode_name = "BYPASS";     break;
      }
      char* src_name = "UNKNOWN";
      switch (src_format) {
        case FORMAT_INVALID:   src_name = "INVALID";   break;
        case FORMAT_DOVI:      src_name = "DOVI";      break;
        case FORMAT_HDR10:     src_name = "HDR10";     break;
        case FORMAT_SDR:       src_name = "SDR";       break;
        case FORMAT_DOVI_LL:   src_name = "DOVI_LL";   break;
        case FORMAT_HLG:       src_name = "HLG";       break;
        case FORMAT_HDR10PLUS: src_name = "HDR10PLUS"; break;
        case FORMAT_SDR_2020:  src_name = "SDR_2020";  break;
        case FORMAT_MVC:       src_name = "MVC";       break;
        case FORMAT_CUVA:      src_name = "CUVA";      break;
      }
      pr_dolby_dbg("%s, %s -> %s\n", src_name, log, mode_name);
    }
    *mode = check_mode;
    return 1;
  }
  return 0;
}

static int dolby_vision_policy_process
	(int *mode, enum signal_format_enum src_format, struct vframe_s *vf)
{
	if (!dolby_vision_enable || !p_funcs_stb)
		return 0;

	if (src_format == FORMAT_MVC)
		return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "dovi output");

	if (src_format == FORMAT_CUVA)
		return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "dovi output");

	if (dolby_vision_policy == DOLBY_VISION_FORCE_OUTPUT_MODE)
		return mode_check(mode, *mode, src_format, "dovi output");

	if ((efuse_mode == 1) && !dolby_vision_efuse_bypass) // bypass dv_mode with efuse
		return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "efuse");

	const struct vinfo_s *vinfo;
	vinfo = get_current_vinfo();

	if (dolby_vision_policy == DOLBY_VISION_FOLLOW_SINK) {

		if (src_format == FORMAT_HLG || (src_format == FORMAT_HDR10PLUS && !(dolby_vision_hdr10_policy & HDRP_BY_DV))) 
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "dovi output");

		// if vpp is playing hlg/hdr10+ dolby need bypass at this time
		if (cur_csc_type[VD1_PATH] != 0xffff && (get_hdr_module_status(VD1_PATH) == HDR_MODULE_ON)) 		
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "hdr module on, dovi output");

		if (vinfo && sink_support_dolby_vision(vinfo, vf)) // TV support DOVI, All -> DOVI
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL, src_format, "dovi output");

		if (vinfo && sink_support_hdr(vinfo)) // TV support HDR, All -> HDR
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_HDR10, src_format, "dovi output");

		if (src_format == FORMAT_DOVI || src_format == FORMAT_DOVI_LL) // // TV SDR, DOVI to SDR
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_SDR8, src_format, "dovi output");

		if (src_format == FORMAT_HDR10) {	// TV SDR, HDR Handling
			if (dolby_vision_hdr10_policy & HDR_BY_DV_F_SINK) // HDR10 to SDR
				return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_SDR8, src_format, "dovi output");

			if (dolby_vision_mode != DOLBY_VISION_OUTPUT_MODE_BYPASS) // HDR bypass
				return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "dovi output");
		} 

		if (is_meson_g12b_cpu() || is_meson_g12a_cpu()) // dv cores keep on if in sdr mode :: SDR to SDR
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_SDR8, src_format, "dovi output");

		if (dolby_vision_mode != DOLBY_VISION_OUTPUT_MODE_BYPASS) // All bypass
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "dovi output");

		return 0;
	}

	if (dolby_vision_policy == DOLBY_VISION_FOLLOW_SOURCE) {

		if ((cur_csc_type[VD1_PATH] != 0xffff) && (get_hdr_module_status(VD1_PATH) == HDR_MODULE_ON) &&
		    (!((src_format == FORMAT_DOVI) || (src_format == FORMAT_DOVI_LL)))) // bypass dolby incase VPP is not in sdr mode
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "hdr module on, dovi output");

		if ((src_format == FORMAT_DOVI) || (src_format == FORMAT_DOVI_LL)) { // DOVI source

			if (vinfo && sink_support_dolby_vision(vinfo, vf))  // TV support DOVI, DOVI -> DOVI
				return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL, src_format, "dovi output");

			if (vinfo && sink_support_hdr(vinfo)) // TV support HDR, DOVI -> HDR
				return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_HDR10, src_format, "dovi output");

			// TV not support DOVI and HDR, DOVI -> SDR
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_SDR10, src_format, "dovi output");
		}

		if ((src_format == FORMAT_HDR10) && (dolby_vision_hdr10_policy & HDR_BY_DV_F_SRC)) {

			if (vinfo && sink_support_hdr(vinfo)) // TV support HDR, HDR -> HDR
				return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_HDR10, src_format, "dovi output");

			// HDR10 to SDR
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_SDR8, src_format, "dovi output");
		}

		if (dolby_vision_mode != DOLBY_VISION_OUTPUT_MODE_BYPASS) // All bypass
			return mode_check(mode, DOLBY_VISION_OUTPUT_MODE_BYPASS, src_format, "dovi output");

		return 0;
	}

	return 0;
}

static char dv_provider[32] = "dvbldec";
/* set on provider change, consumed by dolby_vision_parse_metadata: the
 * previous stream's parser context and metadata backups must not leak
 * into the new stream */
static bool dv_provider_changed;

void dolby_vision_set_provider(char *prov_name)
{
	if (prov_name && strlen(prov_name) < 32) {
		if (strcmp(dv_provider, prov_name)) {
			strcpy(dv_provider, prov_name);
			dv_provider_is_dvbldec = !strcmp(prov_name, "dvbldec");
			dv_provider_changed = true;
			pr_dolby_dbg("provider changed to %s\n", dv_provider);
		}
	}
}
EXPORT_SYMBOL(dolby_vision_set_provider);

/* 0: no dv, 1: dv std, 2: dv ll */
int is_dovi_frame(struct vframe_s *vf)
{
	struct provider_aux_req_s req;
	char *p;
	u32 remaining;
	unsigned int size = 0;
	unsigned int type = 0;
	enum vframe_signal_fmt_e fmt;

	if (!vf) return 0;

	fmt = get_vframe_src_fmt(vf);
	if (fmt == VFRAME_SIGNAL_FMT_DOVI) return true;

	if (fmt != VFRAME_SIGNAL_FMT_INVALID) return false;

	req.vf = vf;
	req.bot_flag = 0;
	req.aux_buf = NULL;
	req.aux_size = 0;
	req.dv_enhance_exist = 0;
	req.low_latency = 0;

	if (vf->source_type == VFRAME_SOURCE_TYPE_OTHERS) {
		if (dv_provider_is_dvbldec)
			vf_notify_provider_by_name
				(dv_provider,
				 VFRAME_EVENT_RECEIVER_GET_AUX_DATA,
				 (void *)&req);
		if (req.dv_enhance_exist) return 1;
		if (!req.aux_buf || req.aux_size <= 0) return 0;
		p = req.aux_buf;
		remaining = req.aux_size;
		while (vframe_aux_record(p, remaining, &size, &type)) {
			if (type == DV_SEI ||
			    (type & 0xffff0000) == DV_AV1_SEI)
				return 1;
			p += 8 + size;
			remaining -= 8 + size;
		}
	}
	return 0;
}
EXPORT_SYMBOL(is_dovi_frame);

bool is_dovi_dual_layer_frame(struct vframe_s *vf)
{
	struct provider_aux_req_s req;
	enum vframe_signal_fmt_e fmt;

	if (!vf)
		return false;

	if (is_meson_sc2() && !enable_fel)
		return false;

	fmt = get_vframe_src_fmt(vf);
	/* valid src_fmt = DOVI or invalid src_fmt will check dual layer */
	/* otherwise, it certainly is a non-dv vframe */
	if (fmt != VFRAME_SIGNAL_FMT_DOVI &&
	    fmt != VFRAME_SIGNAL_FMT_INVALID)
		return false;

	req.vf = vf;
	req.bot_flag = 0;
	req.aux_buf = NULL;
	req.aux_size = 0;
	req.dv_enhance_exist = 0;

	if (vf->source_type == VFRAME_SOURCE_TYPE_OTHERS) {
		if (dv_provider_is_dvbldec)
			vf_notify_provider_by_name(dv_provider,
			 VFRAME_EVENT_RECEIVER_GET_AUX_DATA,
			 (void *)&req);
		if (req.dv_enhance_exist)
			return true;
	}
	return false;
}
EXPORT_SYMBOL(is_dovi_dual_layer_frame);

#define signal_color_primaries ((vf->signal_type >> 16) & 0xff)
#define signal_transfer_characteristic ((vf->signal_type >> 8) & 0xff)

static bool vf_is_hlg(struct vframe_s *vf)
{
	return ((signal_transfer_characteristic == 18) &&
	        (signal_color_primaries == 9));
}

static bool vf_is_hdr10(struct vframe_s *vf)
{
	return ((signal_transfer_characteristic == 16) &&
	        ((signal_color_primaries == 9) || 
	         (signal_color_primaries == 2)));
}

static bool vf_is_hdr10_plus(struct vframe_s *vf)
{
	return ((signal_transfer_characteristic == 0x30) &&
	        ((signal_color_primaries == 9) ||
	         (signal_color_primaries == 2)));
}

static bool is_mvc_frame(struct vframe_s *vf)
{
	if (!vf) return false;

	return (vf->type & VIDTYPE_MVC);
}

static bool is_cuva_frame(struct vframe_s *vf)
{
	if (!vf) return false;

	return ((vf->signal_type >> 31) & 1);
}

static bool is_hlg_frame(struct vframe_s *vf)
{
	if (!vf) return false;

	return (((get_dolby_vision_hdr_policy() & HDR_BY_DV_F_SRC) == 0) &&
	         (vf_is_hlg(vf)));
}

static bool is_hdr10plus_frame(struct vframe_s *vf)
{
	if (!vf) return false;

	// Return true if:
	// 1. Content is HDR10+
	// 2. Sink supports HDR10+
	// 3. Not using DV policy to process HDR10+ content
	return (vf_is_hdr10_plus(vf) && 
	        sink_support_hdr10_plus(get_current_vinfo()) &&
	        !(dolby_vision_hdr10_policy & HDRP_BY_DV));
}

static bool is_hdr10_frame(struct vframe_s *vf)
{
	if (!vf) return false;

	// Return true if:
	// 1. Content is native HDR10, OR
	// 2. Content is HDR10+ AND either:
	//    a. Sink doesn't support HDR10+, OR
	//    b. DV policy is set to handle HDR10+ as HDR10
	return (vf_is_hdr10(vf) || 
	        (vf_is_hdr10_plus(vf) && 
	         ((!sink_support_hdr10_plus(get_current_vinfo())) || 
	          (dolby_vision_hdr10_policy & HDRP_BY_DV))));
}

static inline void dolby_vision_set_wait(int mode)
{
	if ((mode != DOLBY_VISION_OUTPUT_MODE_BYPASS) &&
	    (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_BYPASS))
		dolby_vision_wait_on = true;

	dolby_vision_target_mode = mode;
}

int dolby_vision_check_mvc(struct vframe_s *vf)
{
	int mode;

	if (is_mvc_frame(vf) && dolby_vision_on) {
		/* mvc source, but dovi enabled, need bypass dv */
		mode = dolby_vision_mode;
		if (dolby_vision_policy_process(&mode, FORMAT_MVC, vf)) {
			dolby_vision_set_wait(mode);
			return 1;
		}
	}
	return 0;
}
EXPORT_SYMBOL(dolby_vision_check_mvc);

int dolby_vision_check_hlg(struct vframe_s *vf)
{
	int mode;

	if (!is_dovi_frame(vf) && is_hlg_frame(vf) && !dolby_vision_on) {
		/* hlg source, but dovi not enabled */
		mode = dolby_vision_mode;
		if (dolby_vision_policy_process(&mode, FORMAT_HLG, vf)) {
			dolby_vision_set_wait(mode);
			return 1;
		}
	}
	return 0;
}
EXPORT_SYMBOL(dolby_vision_check_hlg);

int dolby_vision_check_hdr10plus(struct vframe_s *vf)
{
	int mode;

	if (!is_dovi_frame(vf) && is_hdr10plus_frame(vf) && !dolby_vision_on) {
		/* hdr10+ source, but dovi not enabled */
		mode = dolby_vision_mode;
		if (dolby_vision_policy_process(&mode, FORMAT_HDR10PLUS, vf)) {
			dolby_vision_set_wait(mode);
			return 1;
		}
	}
	return 0;
}
EXPORT_SYMBOL(dolby_vision_check_hdr10plus);

int dolby_vision_check_cuva(struct vframe_s *vf)
{
	int mode;

	if (is_cuva_frame(vf) && !dolby_vision_on) {
		/* dovi source, but dovi not enabled */
		mode = dolby_vision_mode;
		if (dolby_vision_policy_process(&mode, FORMAT_CUVA, vf)) {
			dolby_vision_set_wait(mode);
			return 1;
		}
	}
	return 0;
}
EXPORT_SYMBOL(dolby_vision_check_cuva);

int dolby_vision_check_hdr10(struct vframe_s *vf)
{
	int mode;

	if (!is_dovi_frame(vf) && is_hdr10_frame(vf) && !dolby_vision_on) {
		/* hdr10 source, but dovi not enabled */
		mode = dolby_vision_mode;
		if (dolby_vision_policy_process(&mode, FORMAT_HDR10, vf)) {
			dolby_vision_set_wait(mode);
			return 1;
		}
	}
	return 0;
}
EXPORT_SYMBOL(dolby_vision_check_hdr10);

void dolby_vision_vf_put(struct vframe_s *vf)
{
	int i;

	if (vf)
		for (i = 0; i < 16; i++) {
			if (dv_vf[i][0] == vf) {
				if (dv_vf[i][1]) {
					if (debug_dolby & 2)
						pr_dolby_dbg
					("put bl(%p-%lld) with el(%p-%lld)\n",
					 vf, vf->pts_us64,
					 dv_vf[i][1],
					 dv_vf[i][1]->pts_us64);
					dvel_vf_put(dv_vf[i][1]);
				} else if (debug_dolby & 2) {
					pr_dolby_dbg("--- put bl(%p-%lld) ---\n",
						vf, vf->pts_us64);
				}
				dv_vf[i][0] = NULL;
				dv_vf[i][1] = NULL;
			}
		}
}
EXPORT_SYMBOL(dolby_vision_vf_put);

struct vframe_s *dolby_vision_vf_peek_el(struct vframe_s *vf)
{
	int i;

	if (dolby_vision_flags && (p_funcs_stb)) {
		for (i = 0; i < 16; i++) {
			if (dv_vf[i][0] == vf) {
				if (dv_vf[i][1] &&
				    dolby_vision_status == BYPASS_PROCESS &&
				    !is_dolby_vision_on())
					dv_vf[i][1]->type |= VIDTYPE_VD2;
				return dv_vf[i][1];
			}
		}
	}
	return NULL;
}
EXPORT_SYMBOL(dolby_vision_vf_peek_el);

static void dolby_vision_vf_add(struct vframe_s *vf, struct vframe_s *el_vf)
{
	int i;

	for (i = 0; i < 16; i++) {
		if (!dv_vf[i][0]) {
			dv_vf[i][0] = vf;
			dv_vf[i][1] = el_vf;
			break;
		}
	}
}

static int dolby_vision_vf_check(struct vframe_s *vf)
{
	int i;

	for (i = 0; i < 16; i++) {
		if (dv_vf[i][0] == vf) {
			if (debug_dolby & 2) {
				if (dv_vf[i][1])
					pr_dolby_dbg("=== bl(%p-%lld) with el(%p-%lld) toggled ===\n",
						     vf,
						     vf->pts_us64,
						     dv_vf[i][1],
						     dv_vf[i][1]->pts_us64);
				else
					pr_dolby_dbg("=== bl(%p-%lld) toggled ===\n",
						     vf,
						     vf->pts_us64);
			}
			return 0;
		}
	}
	return 1;
}

/*return 0: parse ok; 1,2,3: parse err */
int parse_sei_and_meta_ext(struct vframe_s *vf,
	 char *aux_buf,
	 int aux_size,
	 int *total_comp_size,
	 int *total_md_size,
	 void *fmt,
	 int *ret_flags,
	 char *md_buf,
	 char *comp_buf)
{
	int i;
	char *p;
	u32 remaining;
	unsigned int size = 0;
	unsigned int type = 0;
	int md_size = 0;
	int comp_size = 0;
	int parser_ready = 0;
	int ret = 2;
	unsigned long flags;
	bool parser_overflow = false;
	int rpu_ret = 0;
	int reset_flag = 0;
	unsigned int rpu_size = 0;
	enum signal_format_enum *src_format = (enum signal_format_enum *)fmt;
	static int parse_process_count;
	static u32 last_play_id;
	static u32 len_2086_sei;

	if (!aux_buf || aux_size <= 0 || !fmt || !md_buf || !comp_buf ||
	    !total_comp_size || !total_md_size || !ret_flags)
		return 1;

	parse_process_count++;
	if (parse_process_count > 1) {
		pr_err("parser not support multi instance\n");
		ret = 1;
		goto parse_err;
	}

	/* release metadata_parser when new playing */
	if (vf && vf->src_fmt.play_id != last_play_id) {
		len_2086_sei = 0;
		if (metadata_parser) {
			dv_legacy_release();
			metadata_parser = NULL;
			pr_dolby_dbg("new play, release parser\n");
			dolby_vision_clear_buf();
		}
		last_play_id = vf->src_fmt.play_id;
		if (debug_dolby & 2) pr_dolby_dbg("update play id=%d:\n", last_play_id);
	}

	p = aux_buf;
	remaining = aux_size;
	while (remaining) {
		if (!vframe_aux_record(p, remaining, &size, &type))
			goto invalid_record;
		remaining -= 8 + size;
		p += 8;

		if (debug_dolby & 4)
			pr_dolby_dbg("metadata type=%08x, size=%d:\n", type, size);

		if (type == DV_SEI || /* hevc t35 sei */
			(type & 0xffff0000) == DV_AV1_SEI) { /* av1 t35 obu */

			*total_comp_size = 0;
			*total_md_size = 0;

			if ((type & 0xffff0000) == DV_AV1_SEI && size < 10)
				goto invalid_record;
			if ((type & 0xffff0000) == DV_AV1_SEI &&
			    p[0] == 0xb5 &&
			    p[1] == 0x00 &&
			    p[2] == 0x3b &&
			    p[3] == 0x00 &&
			    p[4] == 0x00 &&
			    p[5] == 0x08 &&
			    p[6] == 0x00 &&
			    p[7] == 0x37 &&
			    p[8] == 0xcd &&
			    p[9] == 0x08) {
				/* AV1 dv meta in obu */
				meta_buf[0] = 0;
				meta_buf[1] = 0;
				meta_buf[2] = 0;
				meta_buf[3] = 0x01;
				meta_buf[4] = 0x19;
				if (size < 12)
					goto invalid_record;
				if (p[11] & 0x10) {
					if (size < 13)
						goto invalid_record;
					rpu_size = 0x100;
					rpu_size |= (p[11] & 0x0f) << 4;
					rpu_size |= (p[12] >> 4) & 0x0f;
					if (p[12] & 0x08) {
						pr_dolby_error("rpu exceed 512 bytes\n");
						break;
					}
					if (rpu_size > size - 13 || rpu_size > sizeof(meta_buf) - 5)
						goto invalid_record;
					for (i = 0; i < rpu_size; i++) {
						meta_buf[5 + i]  = (p[12 + i] & 0x07) << 5;
						meta_buf[5 + i] |= (p[13 + i] >> 3) & 0x1f;
					}
					rpu_size += 5;
				} else {
					rpu_size = (p[10] & 0x1f) << 3;
					rpu_size |= (p[11] >> 5) & 0x07;
					if (rpu_size > size - 12 || rpu_size > sizeof(meta_buf) - 5)
						goto invalid_record;
					for (i = 0; i < rpu_size; i++) {
						meta_buf[5 + i]  = (p[11 + i] & 0x0f) << 4;
						meta_buf[5 + i] |= (p[12 + i] >> 4) & 0x0f;
					}
					rpu_size += 5;
				}
			} else {
				/* HEVC dv meta in sei */
				if (size > (sizeof(meta_buf) - 3))
					size = (sizeof(meta_buf) - 3);
				meta_buf[0] = 0;
				meta_buf[1] = 0;
				meta_buf[2] = 0;
				memcpy(&meta_buf[3], p + 1, size - 1);
				rpu_size = size + 2;
			}

			*src_format = FORMAT_DOVI;
			if ((debug_dolby & 4) && dump_enable)
				dump_buffer("DOLBY: RPU metadata", meta_buf, rpu_size);

			if (!p_funcs_stb) {
				ret = 1;
				goto parse_err;
			}

			/* prepare metadata parser */
			spin_lock_irqsave(&dovi_lock, flags);
			if (!p_funcs_stb || !try_module_get(dv_legacy_owner)) {
				spin_unlock_irqrestore(&dovi_lock, flags);
				ret = 1;
				goto parse_err;
			}
			parser_ready = 0;
			if (!metadata_parser) {
				if (p_funcs_stb) {
					metadata_parser =
						p_funcs_stb->metadata_parser_init
							(dolby_vision_flags & FLAG_CHANGE_SEQ_HEAD ? 1 : 0);
					p_funcs_stb->metadata_parser_reset(1);
				} else {
					pr_dolby_dbg("p_funcs_stb is null\n");
				}
				if (metadata_parser) {
					parser_ready = 1;
					if (debug_dolby & 1) pr_dolby_dbg("metadata parser init OK\n");
				}
			} else if (module_installed) {

				if (p_funcs_stb->metadata_parser_reset(metadata_parser_reset_flag) == 0)
					metadata_parser_reset_flag = 0;

				parser_ready = 1;
			}

			if (!parser_ready) {
				module_put(dv_legacy_owner);
				spin_unlock_irqrestore(&dovi_lock, flags);
				pr_dolby_error("meta(%d), pts(%lld) -> parser init fail\n", rpu_size, vf ? vf->pts_us64 : 0);
				*total_comp_size = backup_comp_size;
				*total_md_size = backup_md_size;
				ret = 2;
				goto parse_err;
			}

			md_size = 0;
			comp_size = 0;

			rpu_ret = p_funcs_stb->metadata_parser_process(
						meta_buf, rpu_size,
						comp_buf + *total_comp_size, 
						&comp_size,
						md_buf + *total_md_size,
						&md_size,
						true);

			if (rpu_ret < 0) {
				pr_dolby_error("meta(%d), pts(%lld) -> parser process fail\n", rpu_size, vf ? vf->pts_us64 : 0);
				ret = 3;
			} else {
				if (*total_comp_size + comp_size < COMP_BUF_SIZE)
					*total_comp_size += comp_size;
				else
					parser_overflow = true;

				if (*total_md_size + md_size < MD_BUF_SIZE)
					*total_md_size += md_size;
				else
					parser_overflow = true;

				if (rpu_ret == 1) *ret_flags = 1;

				ret = 0;
			}
			module_put(dv_legacy_owner);
			spin_unlock_irqrestore(&dovi_lock, flags);
			if (parser_overflow) {
				ret = 2;
				break;
			}
			/*dolby type just appears once in metadata
			 *after parsing dolby type,breaking the
			 *circulation directly
			 */
			break;
		}
		p += size;
	}

	/* continue to check atsc/dvb for dv if not found in sei above */
	if (atsc_sei && *src_format != FORMAT_DOVI) {

		struct dv_vui_parameters vui_param;
		u32 len_2094_sei = 0;
		const char *mastering_payload = NULL;
		u32 mastering_size = 0;
		static u8 payload_2086_sei[MAX_LEN_2086_SEI];
		u8 payload_2094_sei[MAX_LEN_2094_SEI];
		unsigned char nal_type;
		unsigned char sei_payload_type = 0;
		unsigned char sei_payload_size = 0;

		if (vf) {
			vui_param.video_fmt_i = (vf->signal_type >> 26) & 7;
			vui_param.video_fullrange_b = (vf->signal_type >> 25) & 1;
			vui_param.color_description_b = (vf->signal_type >> 24) & 1;
			vui_param.color_primaries_i = (vf->signal_type >> 16) & 0xff;
			vui_param.trans_characteristic_i = (vf->signal_type >> 8) & 0xff;
			vui_param.matrix_coeff_i = (vf->signal_type) & 0xff;
			if (debug_dolby & 2)
				pr_dolby_dbg("vui_param %d, %d, %d, %d, %d, %d\n",
					vui_param.video_fmt_i,
					vui_param.video_fullrange_b,
					vui_param.color_description_b,
					vui_param.color_primaries_i,
					vui_param.trans_characteristic_i,
					vui_param.matrix_coeff_i);
		}

		p = aux_buf;

		if ((debug_dolby & 0x200) && dump_enable)
			dump_buffer("DOLBY: aux_buf", p, aux_size);

		remaining = aux_size;
		while (remaining) {
			if (!vframe_aux_record(p, remaining, &size, &type))
				goto invalid_record;
			remaining -= 8 + size;
			p += 8;

			if (debug_dolby & 2)
				pr_dolby_dbg("type: 0x%x\n", type);

			/*4 byte size + 4 byte type*/
			/*1 byte nal_type + 1 byte (layer_id+temporal_id)*/
			/*1 byte payload type + 1 byte size + payload data*/
			if (type == 0x02000000) {
				nal_type = ((*p) & 0x7E) >> 1; /*nal unit type*/
				if (debug_dolby & 2)
					pr_dolby_dbg("nal_type: %d\n", nal_type);

				if (nal_type == PREFIX_SEI_NUT_NAL ||
					nal_type == SUFFIX_SEI_NUT_NAL) {
					if (size < 4)
						goto invalid_record;
					sei_payload_type = *(p + 2);
					sei_payload_size = *(p + 3);
					if (sei_payload_size > size - 4)
						goto invalid_record;
					if (debug_dolby & 2)
						pr_dolby_dbg("type %d, size %d\n",
							     sei_payload_type, sei_payload_size);
					/* Keep the first complete pair, but validate every record. */
					if (!mastering_size || !len_2094_sei) {
						if (sei_payload_type == SEI_TYPE_MASTERING_DISP_COLOUR_VOLUME) {
							mastering_size = sei_payload_size;
							mastering_payload = p + 4;
						} else if (sei_payload_type == SEI_TYPE_USERDATA_REGISTERED_ITUT_T35) {
							len_2094_sei = sei_payload_size;
							memcpy(payload_2094_sei, p + 4, len_2094_sei);
						}
					}
				}
			}
			p += size;
		}
		/* A mastering-only frame can supply the next T.35 payload. */
		if (mastering_payload) {
			len_2086_sei = mastering_size;
			memcpy(payload_2086_sei, mastering_payload, mastering_size);
		}
		if (len_2094_sei > 0) {
			/* source is VS10 */
			*total_comp_size = 0;
			*total_md_size = 0;
			*src_format = FORMAT_DOVI;
			if (vf)
				p_atsc_md.vui_param = vui_param;
			p_atsc_md.len_2086_sei = len_2086_sei;
			memcpy(p_atsc_md.sei_2086, payload_2086_sei, len_2086_sei);
			p_atsc_md.len_2094_sei = len_2094_sei;
			memcpy(p_atsc_md.sei_2094, payload_2094_sei, len_2094_sei);
			size = sizeof(struct dv_atsc);
			if (size > sizeof(meta_buf))
				size = sizeof(meta_buf);
			memcpy(meta_buf, (unsigned char *)(&p_atsc_md), size);
			if ((debug_dolby & 4) && dump_enable) {
				dump_buffer("DOLBY: RPU metadata", meta_buf, size);
			}
			if (!p_funcs_stb) {
				ret = 1;
				goto parse_err;
			}
			/* prepare metadata parser */
			spin_lock_irqsave(&dovi_lock, flags);
			if (!p_funcs_stb || !try_module_get(dv_legacy_owner)) {
				spin_unlock_irqrestore(&dovi_lock, flags);
				ret = 1;
				goto parse_err;
			}
			parser_ready = 0;
			reset_flag = 2; /*flag: bit0 flag, bit1 0->dv, 1->atsc*/

			if (!metadata_parser) {
				metadata_parser =
				p_funcs_stb->metadata_parser_init
					(dolby_vision_flags
					& FLAG_CHANGE_SEQ_HEAD
					? 1 : 0);
				p_funcs_stb->metadata_parser_reset
					(reset_flag | 1);
				
				if (metadata_parser) {
					parser_ready = 1;
					if (debug_dolby & 1)
						pr_dolby_dbg("metadata parser init OK\n");
				}
			} else {

				if (p_funcs_stb->metadata_parser_reset
					  (reset_flag | metadata_parser_reset_flag) == 0)
					metadata_parser_reset_flag = 0;
		
				parser_ready = 1;
			}

			if (!parser_ready) {
				module_put(dv_legacy_owner);
				spin_unlock_irqrestore(&dovi_lock, flags);
				pr_dolby_error("meta(%d), pts(%lld) -> parser init fail\n",
				               size, vf ? vf->pts_us64 : 0);
				/* keep totals at 0 (zeroed at branch entry): a
				 * failed VS10/ATSC T35 probe has no previous
				 * metadata of its own to fall back to, and
				 * restoring the backups here leaks another
				 * stream's metadata into this one */
				ret = 2;
				goto parse_err;
			}

			md_size = 0;
			comp_size = 0;

			rpu_ret = p_funcs_stb->metadata_parser_process(
			            meta_buf, size,
			            comp_buf + *total_comp_size,
			            &comp_size,
			            md_buf + *total_md_size,
			            &md_size,
			            true);

			if (rpu_ret < 0) {
				pr_dolby_error("meta(%d), pts(%lld)->parser process fail\n",
				               size, vf ? vf->pts_us64 : 0);
				/* ret 4, not 3: a failed VS10/ATSC T35 probe is
				 * a false DV detection (e.g. x265 SDR content
				 * with T35 SEI), never a transient RPU error in
				 * a running DV stream. parse_sei_and_meta only
				 * restores the last-good-parse backups for
				 * ret 3, so totals stay 0 and the caller's
				 * false-detection guard resolves the frame to
				 * SDR instead of inheriting stale metadata. */
				ret = 4;
			} else {
				if (*total_comp_size + comp_size < COMP_BUF_SIZE)
					*total_comp_size += comp_size;
				else
					parser_overflow = true;

				if (*total_md_size + md_size < MD_BUF_SIZE)
					*total_md_size += md_size;
				else
					parser_overflow = true;

				if (rpu_ret == 1) *ret_flags = 1;

				ret = 0;
			}
			module_put(dv_legacy_owner);
			spin_unlock_irqrestore(&dovi_lock, flags);
			if (parser_overflow)
				ret = 2;
		}
	}

	if (*total_md_size) {

		if (debug_dolby & 1)
			pr_dolby_dbg("meta(%d), pts(%lld) -> md(%d), comp(%d)\n",
			             size, vf ? vf->pts_us64 : 0, *total_md_size, *total_comp_size);

		if ((debug_dolby & 4) && dump_enable)  {
			dump_buffer("DOLBY: parsed ETSI display management metadata", md_buf, *total_md_size);
			dump_buffer("DOLBY: parsed ETSI composing metadata", comp_buf, *total_comp_size);
		}
	}
parse_err:
	parse_process_count--;
	return ret;

invalid_record:
	ret = 1;
	goto parse_err;
}
EXPORT_SYMBOL(parse_sei_and_meta_ext);

static int parse_sei_and_meta
	(struct vframe_s *vf,
	 struct provider_aux_req_s *req,
	 int *total_comp_size,
	 int *total_md_size,
	 enum signal_format_enum *src_format,
	 int *ret_flags, bool drop_flag)
{
	int ret = 2;
	char *p_md_buf;
	char *p_comp_buf;
	int next_id = current_id ^ 1;

	if (!req->aux_buf || req->aux_size == 0)
		return 1;

	if (drop_flag) {
		p_md_buf = drop_md_buf[next_id];
		p_comp_buf = drop_comp_buf[next_id];
	} else {
		p_md_buf = md_buf[next_id];
		p_comp_buf = comp_buf[next_id];
	}
	ret = parse_sei_and_meta_ext(vf,
				     req->aux_buf,
				     req->aux_size,
				     total_comp_size,
				     total_md_size,
				     src_format,
				     ret_flags,
				     p_md_buf,
				     p_comp_buf);

	/* Drops advance the parser using scratch buffers, not the displayed
	 * frame's metadata. Repeats and parse-error recovery still use that frame.
	 */
	if (ret == 0 && !drop_flag) {
		current_id = next_id;
		backup_comp_size = *total_comp_size;
		backup_md_size = *total_md_size;
	}
	/* ret 3 = RPU process failure in a DV stream: reuse the last good
	 * metadata so one corrupt RPU doesn't glitch playback. ret 4 (failed
	 * VS10/ATSC T35 probe) deliberately does NOT restore: totals stay 0
	 * so the false-DV-detection guard in dolby_vision_parse_metadata can
	 * resolve the frame to SDR instead of running another stream's
	 * metadata over non-DV content. */
	if (ret == 3) {
		*total_comp_size = backup_comp_size;
		*total_md_size = backup_md_size;
	}
	return ret;
}

#define INORM	50000
static u32 bt2020_primaries[3][2] = {
	{0.17 * INORM + 0.5, 0.797 * INORM + 0.5},	/* G */
	{0.131 * INORM + 0.5, 0.046 * INORM + 0.5},	/* B */
	{0.708 * INORM + 0.5, 0.292 * INORM + 0.5},	/* R */
};

static u32 p3_primaries[3][2] = {
	{0.265 * INORM + 0.5, 0.69 * INORM + 0.5},	/* G */
	{0.15 * INORM + 0.5, 0.06 * INORM + 0.5},	/* B */
	{0.68 * INORM + 0.5, 0.32 * INORM + 0.5},	/* R */
};

static u32 bt2020_white_point[2] = {
	0.3127 * INORM + 0.5, 0.3290 * INORM + 0.5
};

static u32 p3_white_point[2] = {
	0.3127 * INORM + 0.5, 0.3290 * INORM + 0.5
};

void prepare_hdr10_param(struct vframe_master_display_colour_s *p_mdc,
			 struct hdr10_parameter *p_hdr10_param)
{
	struct vframe_content_light_level_s *p_cll = &p_mdc->content_light_level;
	u8 flag = 0;
	u32 max_lum = 1000 * 10000;
	u32 min_lum = 50;
	int primaries_type = 0;
	u32 max_lum_alt = 9997 * 10000;

	if (get_primary_policy() == PRIMARIES_NATIVE ||
		primary_debug == 1 ||
		(dolby_vision_flags & FLAG_CERTIFICAION)) {
		p_hdr10_param->min_display_mastering_lum = min_lum;
		p_hdr10_param->max_display_mastering_lum = max_lum;
		p_hdr10_param->r_x = bt2020_primaries[2][0];
		p_hdr10_param->r_y = bt2020_primaries[2][1];
		p_hdr10_param->g_x = bt2020_primaries[0][0];
		p_hdr10_param->g_y = bt2020_primaries[0][1];
		p_hdr10_param->b_x = bt2020_primaries[1][0];
		p_hdr10_param->b_y = bt2020_primaries[1][1];
		p_hdr10_param->w_x = bt2020_white_point[0];
		p_hdr10_param->w_y = bt2020_white_point[1];
		p_hdr10_param->max_content_light_level = 0;
		p_hdr10_param->max_frame_avg_light_level = 0;
		return;
	} else if (get_primary_policy() == PRIMARIES_AUTO ||
		primary_debug == 2) {
		p_hdr10_param->min_display_mastering_lum = min_lum;
		p_hdr10_param->max_display_mastering_lum = max_lum;
		p_hdr10_param->r_x = p3_primaries[2][0];
		p_hdr10_param->r_y = p3_primaries[2][1];
		p_hdr10_param->g_x = p3_primaries[0][0];
		p_hdr10_param->g_y = p3_primaries[0][1];
		p_hdr10_param->b_x = p3_primaries[1][0];
		p_hdr10_param->b_y = p3_primaries[1][1];
		p_hdr10_param->w_x = p3_white_point[0];
		p_hdr10_param->w_y = p3_white_point[1];
		p_hdr10_param->max_content_light_level = 0;
		p_hdr10_param->max_frame_avg_light_level = 0;
		return;
	}

	primaries_type = get_primaries_type(p_mdc);
	if (primaries_type == 2) {
		// GBR -> RGB as dolby will swap back to GBR in send_hdmi_pkt
		if (p_hdr10_param->max_display_mastering_lum != p_mdc->luminance[0] ||
		    p_hdr10_param->min_display_mastering_lum != p_mdc->luminance[1] ||
		    p_hdr10_param->r_x != p_mdc->primaries[2][0] ||
		    p_hdr10_param->r_y != p_mdc->primaries[2][1] ||
		    p_hdr10_param->g_x != p_mdc->primaries[0][0] ||
		    p_hdr10_param->g_y != p_mdc->primaries[0][1] ||
		    p_hdr10_param->b_x != p_mdc->primaries[1][0] ||
		    p_hdr10_param->b_y != p_mdc->primaries[1][1] ||
		    p_hdr10_param->w_x != p_mdc->white_point[0] ||
		    p_hdr10_param->w_y != p_mdc->white_point[1]) {
			flag |= 1;
			p_hdr10_param->max_display_mastering_lum = (p_mdc->luminance[0] > max_lum_alt) ? max_lum_alt : p_mdc->luminance[0];
			p_hdr10_param->min_display_mastering_lum = p_mdc->luminance[1];
			p_hdr10_param->r_x = p_mdc->primaries[2][0];
			p_hdr10_param->r_y = p_mdc->primaries[2][1];
			p_hdr10_param->g_x = p_mdc->primaries[0][0];
			p_hdr10_param->g_y = p_mdc->primaries[0][1];
			p_hdr10_param->b_x = p_mdc->primaries[1][0];
			p_hdr10_param->b_y = p_mdc->primaries[1][1];
			p_hdr10_param->w_x = p_mdc->white_point[0];
			p_hdr10_param->w_y = p_mdc->white_point[1];
		}
	} else if (primaries_type == 1) {
		// RGB -> RGB and dolby will swap to send as GBR in send_hdmi_pkt
		if (p_hdr10_param->max_display_mastering_lum != p_mdc->luminance[0] ||
		    p_hdr10_param->min_display_mastering_lum != p_mdc->luminance[1] ||
		    p_hdr10_param->r_x != p_mdc->primaries[0][0] ||
		    p_hdr10_param->r_y != p_mdc->primaries[0][1] ||
		    p_hdr10_param->g_x != p_mdc->primaries[1][0] ||
		    p_hdr10_param->g_y != p_mdc->primaries[1][1] ||
		    p_hdr10_param->b_x != p_mdc->primaries[2][0] ||
		    p_hdr10_param->b_y != p_mdc->primaries[2][1] ||
		    p_hdr10_param->w_x != p_mdc->white_point[0] ||
		    p_hdr10_param->w_y != p_mdc->white_point[1]) {
			flag |= 1;
			p_hdr10_param->max_display_mastering_lum = (p_mdc->luminance[0] > max_lum_alt) ? max_lum_alt : p_mdc->luminance[0];
			p_hdr10_param->min_display_mastering_lum = p_mdc->luminance[1];
			p_hdr10_param->r_x = p_mdc->primaries[0][0];
			p_hdr10_param->r_y = p_mdc->primaries[0][1];
			p_hdr10_param->g_x = p_mdc->primaries[1][0];
			p_hdr10_param->g_y = p_mdc->primaries[1][1];
			p_hdr10_param->b_x = p_mdc->primaries[2][0];
			p_hdr10_param->b_y = p_mdc->primaries[2][1];
			p_hdr10_param->w_x = p_mdc->white_point[0];
			p_hdr10_param->w_y = p_mdc->white_point[1];
		}
	} else {
		// GBR -> RGB as dolby will swap back to GBR in send_hdmi_pkt
		if (p_hdr10_param->min_display_mastering_lum != min_lum ||
		    p_hdr10_param->max_display_mastering_lum != max_lum ||
		    p_hdr10_param->r_x != bt2020_primaries[2][0] ||
		    p_hdr10_param->r_y != bt2020_primaries[2][1] ||
		    p_hdr10_param->g_x != bt2020_primaries[0][0] ||
		    p_hdr10_param->g_y != bt2020_primaries[0][1] ||
		    p_hdr10_param->b_x != bt2020_primaries[1][0] ||
		    p_hdr10_param->b_y != bt2020_primaries[1][1] ||
		    p_hdr10_param->w_x != bt2020_white_point[0] ||
		    p_hdr10_param->w_y != bt2020_white_point[1]) {
			flag |= 2;
			p_hdr10_param->min_display_mastering_lum = min_lum;
			p_hdr10_param->max_display_mastering_lum = max_lum;
			p_hdr10_param->r_x = bt2020_primaries[2][0];
			p_hdr10_param->r_y = bt2020_primaries[2][1];
			p_hdr10_param->g_x = bt2020_primaries[0][0];
			p_hdr10_param->g_y = bt2020_primaries[0][1];
			p_hdr10_param->b_x = bt2020_primaries[1][0];
			p_hdr10_param->b_y = bt2020_primaries[1][1];
			p_hdr10_param->w_x = bt2020_white_point[0];
			p_hdr10_param->w_y = bt2020_white_point[1];
		}
	}

	if (p_cll->present_flag) {
		if (p_hdr10_param->max_content_light_level != p_cll->max_content ||
		    p_hdr10_param->max_frame_avg_light_level != p_cll->max_pic_average)
			flag |= 4;
		if (flag & 4) {
			p_hdr10_param->max_content_light_level = p_cll->max_content;
			p_hdr10_param->max_frame_avg_light_level = p_cll->max_pic_average;
		}
	} else {
		if (p_hdr10_param->max_content_light_level != 0 ||
		    p_hdr10_param->max_frame_avg_light_level != 0) {
			p_hdr10_param->max_content_light_level = 0;
			p_hdr10_param->max_frame_avg_light_level = 0;
			flag |= 8;
		}
	}

	if (debug_dolby & 1) {
		pr_dolby_dbg("HDR10: present %d, %d, %d, %d\n", p_mdc->present_flag, p_cll->max_content, flag, primaries_type);
		pr_dolby_dbg("\tR = %04x, %04x\n", p_hdr10_param->r_x, p_hdr10_param->r_y);
		pr_dolby_dbg("\tG = %04x, %04x\n", p_hdr10_param->g_x, p_hdr10_param->g_y);
		pr_dolby_dbg("\tB = %04x, %04x\n", p_hdr10_param->b_x, p_hdr10_param->b_y);
		pr_dolby_dbg("\tW = %04x, %04x\n", p_hdr10_param->w_x, p_hdr10_param->w_y);
		pr_dolby_dbg("\tMax = %d\n", p_hdr10_param->max_display_mastering_lum);
		pr_dolby_dbg("\tMin = %d\n", p_hdr10_param->min_display_mastering_lum);
		pr_dolby_dbg("\tMCLL = %d\n", p_hdr10_param->max_content_light_level);
		pr_dolby_dbg("\tMPALL = %d\n\n", p_hdr10_param->max_frame_avg_light_level);
	}
}

static int prepare_vsif_pkt
	(struct dv_vsif_para *vsif,
	struct dovi_setting_s *setting,
	const struct vinfo_s *vinfo,
	enum signal_format_enum src_format)
{
	if (!vsif || !vinfo || !setting ||
	    !vinfo->vout_device || !vinfo->vout_device->dv_info)
		return -1;
	
	vsif->vers.ver2.low_latency = setting->dovi_ll_enable;

	/* Always signal Dolby Vision (0b0001), like 5.15 (NEW_DOLBY_SIGNAL_TYPE 0):
	 * some sinks (Hisense) reject the source-type bits (SDR GUI = 0b0101) and
	 * show a black screen. ver2_l11 shares this byte through the union.
	 */
	vsif->vers.ver2.dobly_vision_signal = 1;

	if ((debug_dolby & 2))
		pr_dolby_dbg("src %d, dobly_vision_signal %d\n",
			     src_format, vsif->vers.ver2.dobly_vision_signal);

	if (vinfo->vout_device->dv_info &&
	    vinfo->vout_device->dv_info->sup_backlight_control &&
	    (setting->ext_md.avail_level_mask & EXT_MD_LEVEL_2) &&
	    (xbmc_dv_vp == 0))
	{
		vsif->vers.ver2.backlt_ctrl_MD_present = 1;
		vsif->vers.ver2.eff_tmax_PQ_hi = setting->ext_md.level_2.target_max_pq_h & 0xf;
		vsif->vers.ver2.eff_tmax_PQ_low = setting->ext_md.level_2.target_max_pq_l;
	} else {
		vsif->vers.ver2.backlt_ctrl_MD_present = 0;
		vsif->vers.ver2.eff_tmax_PQ_hi = 0;
		vsif->vers.ver2.eff_tmax_PQ_low = 0;
	}

	if (setting->dovi_ll_enable &&
	    (setting->ext_md.avail_level_mask & EXT_MD_LEVEL_255) &&
	    (xbmc_dv_vp == 0))
	{
		vsif->vers.ver2.auxiliary_MD_present = 1;
		vsif->vers.ver2.auxiliary_runmode = setting->ext_md.level_255.run_mode;
		vsif->vers.ver2.auxiliary_runversion = setting->ext_md.level_255.run_version;
		vsif->vers.ver2.auxiliary_debug0 = setting->ext_md.level_255.dm_debug_0;
	} else {
		vsif->vers.ver2.auxiliary_MD_present = 0;
		vsif->vers.ver2.auxiliary_runmode = 0;
		vsif->vers.ver2.auxiliary_runversion = 0;
		vsif->vers.ver2.auxiliary_debug0 = 0;
	}
	if (xbmc_dv_l11_vsif && amdv_multi_dv_mode && setting->dovi_ll_enable) {
		const struct dv5_vsif_parameter_s l11_vsif = dv_applied_vsif;
		const struct dv5_content_info_s l11_ci = dv_applied_ci;
		bool have_l11 = dv_applied_l11;
		bool ci_present = have_l11 &&
			(l11_ci.content_type_info > 0 || l11_ci.l11_byte2 > 0 ||
			 l11_ci.l11_byte3 > 0 || l11_ci.white_point > 0);

		if (have_l11 && (l11_vsif.l11_md_present ||
		    (ci_present && vinfo->vout_device->dv_info->dm_version >= 2))) {
			vsif->ver2_l11_flag = 1;

			if (vinfo->vout_device->dv_info->sup_backlight_control &&
			    (setting->ext_md.avail_level_mask & EXT_MD_LEVEL_2) &&
			    (xbmc_dv_vp == 0)) {
				vsif->vers.ver2_l11.backlt_ctrl_MD_present = 1;
				vsif->vers.ver2_l11.eff_tmax_PQ_hi =
					setting->ext_md.level_2.target_max_pq_h & 0xf;
				vsif->vers.ver2_l11.eff_tmax_PQ_low =
					setting->ext_md.level_2.target_max_pq_l;
			}

			if ((setting->ext_md.avail_level_mask & EXT_MD_LEVEL_255) &&
			    (xbmc_dv_vp == 0)) {
				vsif->vers.ver2_l11.auxiliary_MD_present = 1;
				vsif->vers.ver2_l11.auxiliary_runmode =
					setting->ext_md.level_255.run_mode;
				vsif->vers.ver2_l11.auxiliary_runversion =
					setting->ext_md.level_255.run_version;
				vsif->vers.ver2_l11.auxiliary_debug0 =
					setting->ext_md.level_255.dm_debug_0;
			}

			if (l11_vsif.l11_md_present) {
				vsif->vers.ver2_l11.content_type = l11_vsif.content_type & 0xf;
				vsif->vers.ver2_l11.intended_white_point =
					l11_vsif.intended_white_point & 0xf;
				vsif->vers.ver2_l11.l11_byte2 = l11_vsif.l11_byte2;
				vsif->vers.ver2_l11.l11_byte3 = l11_vsif.l11_byte3;
			} else {
				vsif->vers.ver2_l11.content_type =
					l11_ci.content_type_info & 0xf;
				vsif->vers.ver2_l11.intended_white_point =
					l11_ci.white_point & 0xf;
				vsif->vers.ver2_l11.l11_byte2 = l11_ci.l11_byte2;
				vsif->vers.ver2_l11.l11_byte3 = l11_ci.l11_byte3;
			}

			if ((debug_dolby & 0x100))
				pr_dolby_dbg("L11 vsif: md_present %d ci %d dm_ver %d type %d wp %d\n",
					     l11_vsif.l11_md_present, ci_present,
					     vinfo->vout_device->dv_info->dm_version,
					     vsif->vers.ver2_l11.content_type,
					     vsif->vers.ver2_l11.intended_white_point);
			return 0;
		}
	}

	if (vinfo->vout_device->dv_info &&
	    vinfo->vout_device->dv_info->sup_backlight_control &&
	    (setting->ext_md.avail_level_mask & EXT_MD_LEVEL_2) && (xbmc_dv_vp == 0))
	{
		vsif->vers.ver2.backlt_ctrl_MD_present = 1;
		vsif->vers.ver2.eff_tmax_PQ_hi = setting->ext_md.level_2.target_max_pq_h & 0xf;
		vsif->vers.ver2.eff_tmax_PQ_low = setting->ext_md.level_2.target_max_pq_l;
	} else {
		vsif->vers.ver2.backlt_ctrl_MD_present = 0;
		vsif->vers.ver2.eff_tmax_PQ_hi = 0;
		vsif->vers.ver2.eff_tmax_PQ_low = 0;
	}

	if (setting->dovi_ll_enable &&
	    (setting->ext_md.avail_level_mask & EXT_MD_LEVEL_255) && (xbmc_dv_vp == 0))
	{
		vsif->vers.ver2.auxiliary_MD_present = 1;
		vsif->vers.ver2.auxiliary_runmode = setting->ext_md.level_255.run_mode;
		vsif->vers.ver2.auxiliary_runversion = setting->ext_md.level_255.run_version;
		vsif->vers.ver2.auxiliary_debug0 = setting->ext_md.level_255.dm_debug_0;
	} else {
		vsif->vers.ver2.auxiliary_MD_present = 0;
		vsif->vers.ver2.auxiliary_runmode = 0;
		vsif->vers.ver2.auxiliary_runversion = 0;
		vsif->vers.ver2.auxiliary_debug0 = 0;
	}
	return 0;
}

static int notify_vd_signal_to_amvideo(struct vd_signal_info_s *vd_signal)
{
	static int pre_signal = -1;
#ifdef CONFIG_AMLOGIC_MEDIA_VIDEO
	if (pre_signal != vd_signal->signal_type) {
		vd_signal->vd1_signal_type =
			SIGNAL_DOVI;
		vd_signal->vd2_signal_type =
			SIGNAL_DOVI;
		amvideo_notifier_call_chain(
			AMVIDEO_UPDATE_SIGNAL_MODE,
			(void *)vd_signal);
	}
#endif
	pre_signal = vd_signal->signal_type;
	return 0;
}

static u32 get_swap_endian_u32(char* input)
{
	long result;
	int ret;

	char data[5];
	data[0] = input[2];
	data[1] = input[3];
	data[2] = input[0];
	data[3] = input[1];
	data[4] = '\0';

	ret = kstrtol(data, 16, &result);
	return (ret == 0) ? (u32)result : 0;
}

/* SMPTE ST.2084 (min) direct PQ lookup table */
static const u16 min_direct_to_pq_lut[128] = {
    0,   5,  12,  19,  26,  33,  40,  47,  55,  62,  69,  76,  83,  90,  97, 104,
  111, 117, 124, 130, 137, 143, 150, 156, 162, 168, 174, 180, 186, 192, 198, 204,
  210, 216, 221, 227, 233, 238, 244, 249, 254, 260, 265, 270, 276, 281, 286, 291,
  296, 301, 306, 311, 316, 321, 326, 331, 335, 340, 345, 350, 354, 359, 364, 368,
  373, 377, 382, 386, 391, 395, 399, 404, 408, 412, 417, 421, 425, 429, 433, 438,
  442, 446, 450, 454, 458, 462, 466, 470, 474, 478, 482, 486, 490, 493, 497, 501,
  505, 509, 512, 516, 520, 524, 527, 531, 535, 538, 542, 545, 549, 553, 556, 560,
  563, 567, 570, 574, 577, 580, 584, 587, 591, 594, 597, 601, 604, 607, 611, 614
};

/* SMPTE ST.2084 (max) direct PQ lookup table */
static const u16 xbmc_max_direct_to_pq_lut[128] = {
  2081, 2249, 2372, 2467, 2547, 2614, 2672, 2724, 2771, 2813, 2851, 2887, 2920, 2950, 2979, 3006,
  3032, 3056, 3079, 3101, 3121, 3141, 3160, 3178, 3196, 3213, 3229, 3245, 3260, 3275, 3289, 3302,
  3316, 3329, 3341, 3354, 3365, 3377, 3388, 3399, 3410, 3421, 3431, 3441, 3451, 3460, 3470, 3479,
  3488, 3497, 3505, 3514, 3522, 3530, 3538, 3546, 3554, 3561, 3569, 3576, 3583, 3590, 3597, 3604,
  3611, 3618, 3624, 3631, 3637, 3643, 3649, 3656, 3662, 3668, 3673, 3679, 3685, 3690, 3696, 3702,
  3707, 3712, 3718, 3723, 3728, 3733, 3738, 3743, 3748, 3753, 3758, 3762, 3767, 3772, 3776, 3781,
  3785, 3790, 3794, 3799, 3803, 3807, 3811, 3816, 3820, 3824, 3828, 3832, 3836, 3840, 3844, 3848,
  3852, 3855, 3859, 3863, 3867, 3870, 3874, 3878, 3881, 3885, 3888, 3892, 3895, 3899, 3902, 3906
};

static const u16 xbmc_max_direct_to_nits_lut[128] = {
   100,  150,  200,  250,  300,  350,  400,  450,  500,  550,  600,  650,  700,  750,  800,  850,
   900,  950, 1000, 1050, 1100, 1150, 1200, 1250, 1300, 1350, 1400, 1450, 1500, 1550, 1600, 1650,
  1700, 1750, 1800, 1850, 1900, 1950, 2000, 2050, 2100, 2150, 2200, 2250, 2300, 2350, 2400, 2450,
  2500, 2550, 2600, 2650, 2700, 2750, 2800, 2850, 2900, 2950, 3000, 3050, 3100, 3150, 3200, 3250,
  3300, 3350, 3400, 3450, 3500, 3550, 3600, 3650, 3700, 3750, 3800, 3850, 3900, 3950, 4000, 4050,
  4100, 4150, 4200, 4250, 4300, 4350, 4400, 4450, 4500, 4550, 4600, 4650, 4700, 4750, 4800, 4850,
  4900, 4950, 5000, 5050, 5100, 5150, 5200, 5250, 5300, 5350, 5400, 5450, 5500, 5550, 5600, 5650,
  5700, 5750, 5800, 5850, 5900, 5950, 6000, 6050, 6100, 6150, 6200, 6250, 6300, 6350, 6400, 6450
};

static const u16 xbmc_max_direct_to_pq_lut_2[32] = {
  2055, 2120, 2185, 2250, 2315, 2380, 2445, 2510, 2575, 2640, 2705, 2770, 2835, 2900, 2965, 3030,
  3095, 3160, 3225, 3290, 3355, 3420, 3485, 3550, 3615, 3680, 3745, 3810, 3875, 3940, 4005, 4070
};

static const u16 xbmc_max_direct_to_nits_lut_2_adj[32] = {
    94,  110,  129,  150,  175,  204,  237,  276,  320,  372,  431,  499,  578,  670,  775,  897,
  1037, 1200, 1387, 1605, 1856, 2147, 2485, 2876, 3330, 3857, 4470, 5183, 6014, 6982, 8113, 9434
};

static u32 bt709_primaries[3][2] = {
	{0.3   * INORM + 0.5, 0.6   * INORM + 0.5}, /* G */
	{0.15  * INORM + 0.5, 0.06  * INORM + 0.5}, /* B */
	{0.64  * INORM + 0.5, 0.33  * INORM + 0.5}  /* R */
};

static u32 d65_white_point[2] = {
	0.3127 * INORM + 0.5, 0.3290 * INORM + 0.5
};

static inline u8 xbmc_find_closest_lut_index(u16 value, const u16 *lut, int lut_size)
{
	u8 low = 0, high = (lut_size - 1);

	if (value <= lut[low]) return low;
	if (value >= lut[high]) return high;

	while ((high - low) > 1) {
		u8 mid = (low + high) / 2;
		if (lut[mid] == value) return mid;
		(lut[mid] < value) ? (low = mid) : (high = mid);
	}

	return ((value - lut[low]) < (lut[high] - value)) ? low : high;
}

static inline void set_dolby_vsvdb_source_cs(void)
{
	const unsigned char *x = &new_dovi_setting.vsvdb_tbl[5];
	const unsigned char version = (x[0] >> 5) & 0x07;
	unsigned char cs = 0;

	memset(hdr10_data.primaries, 0, sizeof(hdr10_data.primaries));
	memset(hdr10_data.white_point, 0, sizeof(hdr10_data.white_point));

	switch (version) {
	case 0:
		cs = (x[5] << 4) | (x[4] >> 4);
		break;
	case 1:
		cs = (new_dovi_setting.vsvdb_len == 15) ? x[7] : (x[4] >> 1);
		break;
	case 2:
		cs = (x[3] >> 1);
		break;
	}

	switch (cs) {
	case 43: /* BT.2020 */
		memcpy(hdr10_data.primaries, bt2020_primaries, sizeof(bt2020_primaries));
		break;
	case 67: /* DCI-P3 */
		memcpy(hdr10_data.primaries, p3_primaries, sizeof(p3_primaries));
		break;
	case 76: /* BT.709 */
		memcpy(hdr10_data.primaries, bt709_primaries, sizeof(bt709_primaries));
		break;
	default:
		break;
	}

	memcpy(hdr10_data.white_point, d65_white_point, sizeof(d65_white_point));
}

static inline void extract_dolby_vsvdb_source_lum(u16 *min, u16 *max)
{
	const unsigned char *x = &new_dovi_setting.vsvdb_tbl[5];
	const unsigned char version = (x[0] >> 5) & 0x07;

	switch (version) {
	case 0:
		*min = (x[14] << 4) | (x[13] >> 4);
		*max = (x[15] << 4) | (x[13] & 0x0F);
		break;
	case 1:
		*min = min_direct_to_pq_lut[(x[2] >> 1)];
		*max = xbmc_max_direct_to_pq_lut[(x[1] >> 1)];
		break;
	case 2:
		*min = 20 * (x[1] >> 3);
		*max = 2055 + 65 * (x[2] >> 3);
		break;
	}
}

static inline void set_hdr10_data_for_dv_ll(void)
{
	u16 vsvdb_max = 0;
	u16 vsvdb_min = 0;
	u8 vsvdb_max_idx = 0;

	hdr10_data.features =
		  (1 << 29)   /* 1 video available / present */
		| (5 << 26)   /* 5 unspecified */
		| (0 << 25)   /* 0 limited range */
		| (1 << 24)   /* 1 color available / present */
		| (9 << 16)   /* 9 primaries bt2020 */
		| (0x10 << 8) /* 16 transfer char. smpte-st-2084 */
		| (10 << 0);  /* 10 matrix co. bt2020c / 9  bt2020nc */

	set_dolby_vsvdb_source_cs();
	extract_dolby_vsvdb_source_lum(&vsvdb_min, &vsvdb_max);

	hdr10_data.luminance[0] =
		(vsvdb_max < 2852) ? 0x0258 :
		(vsvdb_max < 3080) ? 0x03E8 :
		(vsvdb_max < 3389) ? 0x07D0 :
		(vsvdb_max < 3697) ? 0x0FA0 : 0x2710;

	switch (vsvdb_max) {
	case 3079:
		hdr10_data.max_content = 0x041A;
		break;
	case 3377:
		hdr10_data.max_content = 0x0802;
		break;
	case 3690:
		hdr10_data.max_content = 0x0FD2;
		break;
	case 4070:
		hdr10_data.max_content = 0x2710;
		break;
	default:
	{
		const unsigned char *x = &new_dovi_setting.vsvdb_tbl[5];
		const unsigned char v = (x[0] >> 5) & 0x07;
		switch (v) {
		case 1:
			vsvdb_max_idx = xbmc_find_closest_lut_index(vsvdb_max, xbmc_max_direct_to_pq_lut, 128) + 1;
			if (vsvdb_max_idx > 127)
				hdr10_data.max_content = 0x2710;
			else
				hdr10_data.max_content = xbmc_max_direct_to_nits_lut[vsvdb_max_idx];
			break;
		case 2:
			vsvdb_max_idx = xbmc_find_closest_lut_index(vsvdb_max, xbmc_max_direct_to_pq_lut_2, 32) + 1;
			if (vsvdb_max_idx > 30)
				hdr10_data.max_content = 0x2710;
			else
				hdr10_data.max_content = xbmc_max_direct_to_nits_lut_2_adj[vsvdb_max_idx];
			break;
		default:
			break;
		}
		break;
	}
	}

	hdr10_data.max_frame_average = hdr10_data.max_content * 4 / 10;

	hdr10_data.luminance[1] =
		(vsvdb_min < 10) ? 0x0001 :
		(vsvdb_min < 17) ? 0x0002 :
		(vsvdb_min < 26) ? 0x0005 :
		(vsvdb_min < 38) ? 0x000A :
		(vsvdb_min < 62) ? 0x0014 : 0x0032;

	xbmc_dv_hdr10_for_dv_ll_inject_num += 1;
}

static void set_hdr10_data_for_lldv(void)
{
	hdr10_data.features =
			  (1 << 29)		/* 1 video available / present */
			| (5 << 26)		/* 5 unspecified */
			| (0 << 25)		/* 0 limited range */
			| (1 << 24)		/* 1 color available / present */
			| (9 << 16)		/* 9 primaries bt2020 */
			| (0x10 << 8)	/* 16 transfer char. smpte-st-2084 */
			| (10 << 0);	/* 10 matrix co. bt2020c / 9  bt2020nc */

	// Not injecting or attempting to inject but payload is not 48 byte long - then set all 0.
	if ((dolby_vision_hdr_inject == 0) || ((dolby_vision_hdr_inject == 1) && (strlen(dolby_vision_hdr_payload) != 48))) {

		int i = 0;

		for (i = 0; i < 3; i++) {
			hdr10_data.primaries[i][0] = 0;
			hdr10_data.primaries[i][1] = 0;
		}
		hdr10_data.white_point[0] = 0;
		hdr10_data.white_point[1] = 0;
		hdr10_data.luminance[0] = 0;
		hdr10_data.luminance[1] = 0;
		hdr10_data.max_content = 0;
		hdr10_data.max_frame_average = 0;

		dolby_vision_hdr_inject = 2; // Do not set again until inject reset to 0;

	// Injecting and payload is 48 byte long - then parse payload and inject (if parsing fails then will be 0 for that element).
	} else if ((dolby_vision_hdr_inject == 1) && (strlen(dolby_vision_hdr_payload) == 48)) {

		int i = 0;

		for (i = 0; i < 3; i++) {
			hdr10_data.primaries[i][0] = get_swap_endian_u32(dolby_vision_hdr_payload+(i*8));
			hdr10_data.primaries[i][1] = get_swap_endian_u32(dolby_vision_hdr_payload+(i*8)+4);
		}
		hdr10_data.white_point[0] = get_swap_endian_u32(dolby_vision_hdr_payload+24);
		hdr10_data.white_point[1] = get_swap_endian_u32(dolby_vision_hdr_payload+28);
		hdr10_data.luminance[0] = get_swap_endian_u32(dolby_vision_hdr_payload+32);
		hdr10_data.luminance[1] = get_swap_endian_u32(dolby_vision_hdr_payload+36);
		hdr10_data.max_content = get_swap_endian_u32(dolby_vision_hdr_payload+40);
		hdr10_data.max_frame_average = get_swap_endian_u32(dolby_vision_hdr_payload+44);

		dolby_vision_hdr_inject = 3; // Do not set again until inject reset to 1;
	}
}

/* #define HDMI_SEND_ALL_PKT */
static u32 last_dst_format = FORMAT_SDR;
static void send_hdmi_pkt
	(enum signal_format_enum src_format,
	 enum signal_format_enum dst_format,
	 const struct vinfo_s *vinfo, struct vframe_s *vf)
{
	struct hdr10_infoframe *p_hdr;
	int i;
	static int sdr_transition_delay;
	struct vd_signal_info_s vd_signal;

	if ((debug_dolby & 2))
		pr_dolby_dbg("[%s]src_format %d, dst %d, last %d:\n",
		             __func__, src_format, dst_format, last_dst_format);

	if (dst_format == FORMAT_HDR10) {
		sdr_transition_delay = 0;
		p_hdr = &dovi_setting.hdr_info;
		hdr10_data.features =
			  (1 << 29)	/* video available */
			| (5 << 26)	/* unspecified */
			| (0 << 25)	/* limit */
			| (1 << 24)	/* color available */
			| (9 << 16)	/* bt2020 */
			| (0x10 << 8)	/* bt2020-10 */
			| (10 << 0);/* bt2020c */

		if (src_format != FORMAT_HDR10PLUS) {

			/* keep as r,g,b when src not HDR+ */
			hdr10_data.primaries[0][0] = (p_hdr->primaries_x_0_msb << 8) | p_hdr->primaries_x_0_lsb;
			hdr10_data.primaries[0][1] = (p_hdr->primaries_y_0_msb << 8) | p_hdr->primaries_y_0_lsb;
			hdr10_data.primaries[1][0] = (p_hdr->primaries_x_1_msb << 8) | p_hdr->primaries_x_1_lsb;
			hdr10_data.primaries[1][1] = (p_hdr->primaries_y_1_msb << 8) | p_hdr->primaries_y_1_lsb;
			hdr10_data.primaries[2][0] = (p_hdr->primaries_x_2_msb << 8) | p_hdr->primaries_x_2_lsb;
			hdr10_data.primaries[2][1] = (p_hdr->primaries_y_2_msb << 8) | p_hdr->primaries_y_2_lsb;

		} else {

			/* need invert to g,b,r */
			hdr10_data.primaries[0][0] = (p_hdr->primaries_x_1_msb << 8) | p_hdr->primaries_x_1_lsb;
			hdr10_data.primaries[0][1] = (p_hdr->primaries_y_1_msb << 8) | p_hdr->primaries_y_1_lsb;
			hdr10_data.primaries[1][0] = (p_hdr->primaries_x_2_msb << 8) | p_hdr->primaries_x_2_lsb;
			hdr10_data.primaries[1][1] = (p_hdr->primaries_y_2_msb << 8) | p_hdr->primaries_y_2_lsb;
			hdr10_data.primaries[2][0] = (p_hdr->primaries_x_0_msb << 8) | p_hdr->primaries_x_0_lsb;
			hdr10_data.primaries[2][1] = (p_hdr->primaries_y_0_msb << 8) | p_hdr->primaries_y_0_lsb;
		}

		hdr10_data.white_point[0] = (p_hdr->white_point_x_msb << 8) | p_hdr->white_point_x_lsb;
		hdr10_data.white_point[1] = (p_hdr->white_point_y_msb << 8) | p_hdr->white_point_y_lsb;

		hdr10_data.luminance[0] = (p_hdr->max_display_mastering_lum_msb << 8) | p_hdr->max_display_mastering_lum_lsb;
		hdr10_data.luminance[1] = (p_hdr->min_display_mastering_lum_msb << 8) | p_hdr->min_display_mastering_lum_lsb;

		hdr10_data.max_content = (p_hdr->max_content_light_level_msb << 8) | p_hdr->max_content_light_level_lsb;

		hdr10_data.max_frame_average = (p_hdr->max_frame_avg_light_level_msb << 8) | p_hdr->max_frame_avg_light_level_lsb;

		if (vinfo && vinfo->vout_device &&
		    vinfo->vout_device->fresh_tx_hdr_pkt)
			vinfo->vout_device->fresh_tx_hdr_pkt(&hdr10_data);
#ifdef HDMI_SEND_ALL_PKT
		if (vinfo && vinfo->vout_device &&
			vinfo->vout_device->fresh_tx_vsif_pkt) {
			vinfo->vout_device->fresh_tx_vsif_pkt
				(0, 0, NULL, true);
		}
#endif
		if (last_dst_format != FORMAT_HDR10 || (dolby_vision_flags & FLAG_FORCE_HDMI_PKT))
			pr_dolby_dbg("send hdmi pkt: HDR10\n");

		last_dst_format = dst_format;
		vd_signal.signal_type = SIGNAL_HDR10;
		notify_vd_signal_to_amvideo(&vd_signal);
		if (debug_dolby & 8) {
			pr_dolby_dbg("Info frame for hdr10:\n");
			for (i = 0; i < 3; i++)
				pr_dolby_dbg("\tprimaries[%1d] = %04x, %04x\n",
					     i,
					     hdr10_data.primaries[i][0],
					     hdr10_data.primaries[i][1]);
			pr_dolby_dbg("\twhite_point = %04x, %04x\n",
				hdr10_data.white_point[0],
				hdr10_data.white_point[1]);
			pr_dolby_dbg("\tMax = %d\n",
				hdr10_data.luminance[0]);
			pr_dolby_dbg("\tMin = %d\n",
				hdr10_data.luminance[1]);
			pr_dolby_dbg("\tMCLL = %d\n",
				hdr10_data.max_content);
			pr_dolby_dbg("\tMPALL = %d\n\n",
				hdr10_data.max_frame_average);
		}

	} else if ((dst_format == FORMAT_DOVI) && dovi_setting.dovi_ll_enable && xbmc_dv_hdr10_for_dv_ll) {

		sdr_transition_delay = 0;

		if (((xbmc_dv_vp == 1) || (xbmc_dv_vp == 2)) &&
		    ((src_format == FORMAT_DOVI) || (src_format == FORMAT_DOVI_LL)) &&
		    (xbmc_dv_hdr10_for_dv_ll_inject_num < 24)) {

			hdr10_data.features =
				  (1 << 29)   /* 1 video available / present */
				| (5 << 26)   /* 5 unspecified */
				| (0 << 25)   /* 0 limited range */
				| (1 << 24)   /* 1 color available / present */
				| (9 << 16)   /* 9 primaries bt2020 */
				| (0x10 << 8) /* 16 transfer char. smpte-st-2084 */
				| (10 << 0);  /* 10 matrix co. bt2020c / 9  bt2020nc */

			set_dolby_vsvdb_source_cs();

			xbmc_dv_md_source_max_pq = (md_buf[current_id][66] << 8) | md_buf[current_id][67];

			hdr10_data.luminance[0] =
				(xbmc_dv_md_source_max_pq == 3079) ? 0x03E8 :
				(xbmc_dv_md_source_max_pq == 3388) ? 0x07D0 :
				(xbmc_dv_md_source_max_pq == 3696) ? 0x0FA0 :
				(xbmc_dv_md_source_max_pq == 4095) ? 0x2710 :
				(xbmc_dv_md_level_6_max_lum != 0)  ? xbmc_dv_md_level_6_max_lum : xbmc_dv_hdr10_max_lum;

			xbmc_dv_md_source_min_pq = ((md_buf[current_id][64] << 8) | md_buf[current_id][65]);

			hdr10_data.luminance[1] =
				(xbmc_dv_md_source_min_pq == 0)   ? 0x0001 :
				(xbmc_dv_md_source_min_pq == 7)   ? 0x0001 :
				(xbmc_dv_md_source_min_pq == 10)  ? 0x0002 :
				(xbmc_dv_md_source_min_pq == 17)  ? 0x0005 :
				(xbmc_dv_md_source_min_pq == 26)  ? 0x000A :
				(xbmc_dv_md_source_min_pq == 38)  ? 0x0014 :
				(xbmc_dv_md_source_min_pq == 62)  ? 0x0032 :
				(xbmc_dv_md_level_6_min_lum != 0) ? xbmc_dv_md_level_6_min_lum : xbmc_dv_hdr10_min_lum;

			if (xbmc_dv_el_type == 1) {
				hdr10_data.max_content = (xbmc_dv_md_level_6_max_cll != 0) ? xbmc_dv_md_level_6_max_cll : xbmc_dv_hdr10_max_cll;
				hdr10_data.max_frame_average = (xbmc_dv_md_level_6_max_fall != 0) ? xbmc_dv_md_level_6_max_fall : xbmc_dv_hdr10_max_fall;
			} else if (xbmc_dv_profile == 5) {
				hdr10_data.max_content = xbmc_dv_md_level_6_max_cll;
				hdr10_data.max_frame_average = xbmc_dv_md_level_6_max_fall;
			} else {
				if (xbmc_dv_md_level_6_max_cll > xbmc_dv_hdr10_max_cll) {
					hdr10_data.max_content = xbmc_dv_md_level_6_max_cll;
					hdr10_data.max_frame_average = xbmc_dv_md_level_6_max_fall;
				} else {
					hdr10_data.max_content = xbmc_dv_hdr10_max_cll;
					hdr10_data.max_frame_average = xbmc_dv_hdr10_max_fall;
				}
			}
			xbmc_dv_hdr10_for_dv_ll_inject_num += 1;
		} else {
			if (xbmc_dv_hdr10_for_dv_ll_inject_num < 24)
				set_hdr10_data_for_dv_ll();
		}

		if (vinfo && vinfo->vout_device &&
		    vinfo->vout_device->fresh_tx_hdr_pkt)
			vinfo->vout_device->fresh_tx_hdr_pkt(&hdr10_data);

		last_dst_format = dst_format;
		vd_signal.signal_type = SIGNAL_HDR10;
		notify_vd_signal_to_amvideo(&vd_signal);

	} else if (dst_format == FORMAT_DOVI && dovi_setting.dovi_ll_enable && dolby_vision_hdr_for_lldv) {

		sdr_transition_delay = 0;

		set_hdr10_data_for_lldv();

		if (vinfo && vinfo->vout_device &&
		    vinfo->vout_device->fresh_tx_hdr_pkt)
			vinfo->vout_device->fresh_tx_hdr_pkt(&hdr10_data);

		last_dst_format = dst_format;
		vd_signal.signal_type = SIGNAL_HDR10;
		notify_vd_signal_to_amvideo(&vd_signal);

	} else if (dst_format == FORMAT_DOVI) {

		sdr_transition_delay = 0;

		struct dv_vsif_para vsif;
		memset(&vsif, 0, sizeof(vsif));
		if (vinfo) prepare_vsif_pkt(&vsif, &dovi_setting, vinfo, src_format);

#ifdef HDMI_SEND_ALL_PKT
		hdr10_data.features =
			  (1 << 29)	/* video available */
			| (5 << 26)	/* unspecified */
			| (0 << 25)	/* limit */
			| (1 << 24)	/* color available */
			| (1 << 16)	/* bt709 */
			| (1 << 8)	/* bt709 */
			| (1 << 0);	/* bt709 */
		for (i = 0; i < 3; i++) {
			hdr10_data.primaries[i][0] = 0;
			hdr10_data.primaries[i][1] = 0;
		}
		hdr10_data.white_point[0] = 0;
		hdr10_data.white_point[1] = 0;
		hdr10_data.luminance[0] = 0;
		hdr10_data.luminance[1] = 0;
		hdr10_data.max_content = 0;
		hdr10_data.max_frame_average = 0;
		if (vinfo && vinfo->vout_device &&
		    vinfo->vout_device->fresh_tx_hdr_pkt)
			vinfo->vout_device->fresh_tx_hdr_pkt(&hdr10_data);
#endif
		if (vinfo && vinfo->vout_device && vinfo->vout_device->fresh_tx_vsif_pkt)
		{
			if (dovi_setting.dovi_ll_enable) {
				enum mode_type ll_fmt;
				if (xbmc_dv_vp == 5 || xbmc_dv_vp == 7)
					ll_fmt = RGB_10_12BIT;
				else if (xbmc_dv_vp == 4 || xbmc_dv_vp == 6)
					ll_fmt = YUV444_10_12BIT;
				else
					ll_fmt = dovi_setting.diagnostic_enable
					           ? RGB_10_12BIT
					           : YUV422_BIT12;
				vinfo->vout_device->fresh_tx_vsif_pkt(
				                    EOTF_T_LL_MODE,
				                    ll_fmt,
				                    &vsif, false);
			} else {
				vinfo->vout_device->fresh_tx_vsif_pkt(
				                    EOTF_T_DOLBYVISION,
				                    (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL)
				                      ? RGB_8BIT 
				                      : YUV422_BIT12, 
				                    &vsif, false);
			}
		}

		if (last_dst_format != FORMAT_DOVI || (dolby_vision_flags & FLAG_FORCE_HDMI_PKT))
			pr_dolby_dbg("send hdmi pkt: %s\n", dovi_setting.dovi_ll_enable ? "LL" : "DV");

		last_dst_format = dst_format;
		vd_signal.signal_type = SIGNAL_DOVI;
		notify_vd_signal_to_amvideo(&vd_signal);

	} else if (last_dst_format != dst_format) {
		if (last_dst_format == FORMAT_HDR10) {
			sdr_transition_delay = 0;
			if (!(vf && (is_hlg_frame(vf) ||
				is_hdr10plus_frame(vf)))) {
				hdr10_data.features =
					  (1 << 29)	/* video available */
					| (5 << 26)	/* unspecified */
					| (0 << 25)	/* limit */
					| (1 << 24)	/* color available */
					| (1 << 16)	/* bt709 */
					| (1 << 8)	/* bt709 */
					| (1 << 0);	/* bt709 */
				for (i = 0; i < 3; i++) {
					hdr10_data.primaries[i][0] = 0;
					hdr10_data.primaries[i][1] = 0;
				}
				hdr10_data.white_point[0] = 0;
				hdr10_data.white_point[1] = 0;
				hdr10_data.luminance[0] = 0;
				hdr10_data.luminance[1] = 0;
				hdr10_data.max_content = 0;
				hdr10_data.max_frame_average = 0;
				if (vinfo && vinfo->vout_device &&
				    vinfo->vout_device->fresh_tx_hdr_pkt) {
					vinfo->vout_device->fresh_tx_hdr_pkt
					(&hdr10_data);
					last_dst_format = dst_format;
				}
			}

		} else if (last_dst_format == FORMAT_DOVI) {

			if (vinfo && vinfo->vout_device && vinfo->vout_device->fresh_tx_vsif_pkt) {

				if (vf && (is_hlg_frame(vf) ||
					is_hdr10plus_frame(vf) ||
					is_cuva_frame(vf))) {
	
					// HLG/HDR10+/cuva case: first switch to SDR immediately.
					pr_dolby_dbg("send pkt: HDR10+/HLG: signal SDR first\n");
					vinfo->vout_device->fresh_tx_vsif_pkt(0, 0, NULL, true);
					last_dst_format = dst_format;
					sdr_transition_delay = 0;

				} else if (sdr_transition_delay >= MAX_TRANSITION_DELAY) {

					pr_dolby_dbg("send pkt: VSIF disabled, signal SDR\n");
					vinfo->vout_device->fresh_tx_vsif_pkt(0, 0, NULL, true);
					last_dst_format = dst_format;
					sdr_transition_delay = 0;

				} else {
					if (sdr_transition_delay == 0) {
						pr_dolby_dbg("send pkt: disable Dovi/H14b VSIF\n");
						vinfo->vout_device->fresh_tx_vsif_pkt(0, 0, NULL, false);
					}
					sdr_transition_delay++;
				}
			}
		}
		vd_signal.signal_type = SIGNAL_SDR;
		notify_vd_signal_to_amvideo(&vd_signal);
	}

	if (dolby_vision_flags & FLAG_FORCE_HDMI_PKT) dolby_vision_flags &= ~FLAG_FORCE_HDMI_PKT;
}

static void send_hdmi_pkt_ahead
	(enum signal_format_enum dst_format,
	const struct vinfo_s *vinfo)
{
	bool dovi_ll_enable = false;
	bool diagnostic_enable = false;

	if ((dolby_vision_flags & FLAG_FORCE_DOVI_LL) ||
	    dolby_vision_ll_policy >= DOLBY_VISION_LL_YUV422)
	{
		dovi_ll_enable = true;
		if (dolby_vision_ll_policy == DOLBY_VISION_LL_RGB444)
			diagnostic_enable = true;
	}

	if (dst_format == FORMAT_DOVI) {
		struct dv_vsif_para vsif;

		memset(&vsif, 0, sizeof(vsif));
		vsif.vers.ver2.low_latency = dovi_ll_enable;
		vsif.vers.ver2.dobly_vision_signal = 1;
		vsif.vers.ver2.backlt_ctrl_MD_present = 0;
		vsif.vers.ver2.eff_tmax_PQ_hi = 0;
		vsif.vers.ver2.eff_tmax_PQ_low = 0;
		vsif.vers.ver2.auxiliary_MD_present = 0;
		vsif.vers.ver2.auxiliary_runmode = 0;
		vsif.vers.ver2.auxiliary_runversion = 0;
		vsif.vers.ver2.auxiliary_debug0 = 0;

		if (vinfo && vinfo->vout_device &&
			vinfo->vout_device->fresh_tx_vsif_pkt)
		{
			if (dovi_ll_enable) {
				enum mode_type ll_fmt;
				if (xbmc_dv_vp == 5 || xbmc_dv_vp == 7)
					ll_fmt = RGB_10_12BIT;
				else if (xbmc_dv_vp == 4 || xbmc_dv_vp == 6)
					ll_fmt = YUV444_10_12BIT;
				else
					ll_fmt = diagnostic_enable
					           ? RGB_10_12BIT
					           : YUV422_BIT12;
				vinfo->vout_device->fresh_tx_vsif_pkt(
				                    EOTF_T_DV_AHEAD,
				                    ll_fmt,
				                    &vsif, false);
			} else
				vinfo->vout_device->fresh_tx_vsif_pkt(
				                    EOTF_T_DV_AHEAD,
				                    (dolby_vision_target_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL)
				                      ? RGB_8BIT
				                      : YUV422_BIT12,
				                    &vsif, false);
		}
		pr_dolby_dbg("send_hdmi_pkt ahead: %s\n", dovi_ll_enable ? "LL" : "DV");
	}
}

bool is_dv_standard_es(int dvel, int mflag, int width)
{
	if (dolby_vision_profile == 4 &&
	    dvel == 1 && mflag == 0 &&
	    width >= 3840)
		return false;
	else
		return true;
}

#define CORE_META_LENGTH (sizeof(((struct md_reg_ipcore3 *)0)->raw_metadata) - 3)

static inline int prepare_dv_meta
	(struct md_reg_ipcore3 *out,
	const unsigned char *p_md, const int size)
{
	int i, shift;
	u32 value;
	const unsigned char *p;
	u32 *p_out;

	/* The first register word carries one byte; later words carry four. */
	if (!out || !p_md || size <= 0 || size > CORE_META_LENGTH)
		return -EINVAL;

	/* calculate md size in double word */
	out->size = 1 + (size - 1 + 3) / 4;

	/* write metadata into register structure*/
	p = p_md;
	p_out = out->raw_metadata;
	*p_out++ = (size << 8) | p[0];
	shift = 0; value = 0;
	for (i = 1; i < size; i++) {
		value = value | ((u32)p[i] << shift);
		shift += 8;
		if (shift == 32) {
			*p_out++ = value;
			shift = 0; value = 0;
		}
	}
	if (shift != 0)
		*p_out++ = value;

	return out->size;
}

static inline void extract_etsi_source_lum(u16* min, u16* max) 
{
  // ETSI GS CCM 001 V1.1.1 (2017-02)
  // [64] source_min_PQ_hi
  // [65] source_min_PQ_lo
  // [66] source_max_PQ_hi
  // [67] source_max_PQ_lo

  // Not testing md_buf is intialsed, call only when initalised (have values).
  *min = (md_buf[current_id][64] << 8) | md_buf[current_id][65]; // two bytes from the buffer for source min into the unsigned short 
  *max = (md_buf[current_id][66] << 8) | md_buf[current_id][67]; // two bytes from the buffer for source max into the unsigned short 
}

/* min_direct_to_pq_lut is now defined earlier (before set_hdr10_data_for_dv_ll) */
/* max_direct_to_pq_lut is now defined earlier as xbmc_max_direct_to_pq_lut */
#define max_direct_to_pq_lut xbmc_max_direct_to_pq_lut
/* extract_dolby_vsvdb_source_lum is now defined earlier */

static inline u8 find_closest_lut_index(u16 value, const u16 *lut, int lut_size)
{
  u8 low = 0, high = (lut_size - 1);

  if (value <= lut[low]) return low;
  if (value >= lut[high]) return high;

  while ((high - low) > 1) {
    u8 mid = (low + high) / 2;
    if (lut[mid] == value) return mid;  // Exact match

    (lut[mid] < value) ? (low = mid) : (high = mid);
  }

  return ((value - lut[low]) < (lut[high] - value)) ? low : high;
}

static inline void set_vsvdb_v0(unsigned char *x, u16 min, u16 max)
{
  x[13] = ((min & 0x0F) << 4) | (max & 0x0F);
  x[14] = (min >> 4) & 0xFF;
  x[15] = (max >> 4) & 0xFF;
}

static inline void set_vsvdb_v1(unsigned char *x, u16 min, u16 max)
{
  u8 min_idx = find_closest_lut_index(min, min_direct_to_pq_lut, 128);
  u8 max_idx = find_closest_lut_index(max, max_direct_to_pq_lut, 128);

  x[2] = (min_idx << 1);
  x[1] = (max_idx << 1);
}

static inline void set_vsvdb_v2(unsigned char *x, u16 min, u16 max)
{
  x[1] = (x[1] & 0x07) | ((min / 20) & 0x1F) << 3;
  x[2] = (x[2] & 0x07) | (((max - 2055) / 65) & 0x1F) << 3;
}

static inline void set_dolby_vsvdb_source_lum(u16 min, u16 max) 
{
  unsigned char *x = &new_dovi_setting.vsvdb_tbl[5];
  unsigned char version = (x[0] >> 5) & 0x07;

  switch (version) {
    case 0:
      set_vsvdb_v0(x, min, max);
      break;

    case 1:
      set_vsvdb_v1(x, min, max);
      break;

    case 2:
      set_vsvdb_v2(x, min, max);
      break;
  }
}

static inline void limit_dolby_vsvdb_to_source_lum_for_lldv(void)
{

  if (((dolby_vision_dolby_vsvdb_source_lum_limit == 1) || 
       (dolby_vision_dolby_vsvdb_source_lum_limit == 2)) &&
      ((dolby_vision_flags & FLAG_FORCE_DOVI_LL) ||
       (dolby_vision_ll_policy >= DOLBY_VISION_LL_YUV422)))
  {

    u16 source_min = 0;
    u16 source_max = 0;

    u16 vsvdb_min = 0;
    u16 vsvdb_max = 0;

    u16 calc_vsvdb_min = 0;
    u16 calc_vsvdb_max = 0;

    extract_etsi_source_lum(&source_min, &source_max);
    extract_dolby_vsvdb_source_lum(&vsvdb_min, &vsvdb_max);

    calc_vsvdb_min = max_t(unsigned short, source_min, vsvdb_min);
    calc_vsvdb_max = min_t(unsigned short, source_max, vsvdb_max);

    pr_info("DOLBY: DV-LL lum values: source[%hu-%hu] vsvdb[%hu-%hu] calc[%hu-%hu]\n",
            source_min, source_max, vsvdb_min, vsvdb_max, calc_vsvdb_min, calc_vsvdb_max);

    bool needs_update = false;
    u16 new_min = vsvdb_min;
    u16 new_max = vsvdb_max;

    switch (dolby_vision_dolby_vsvdb_source_lum_limit) {
      case 1:
        if (vsvdb_min != calc_vsvdb_min || vsvdb_max != calc_vsvdb_max) {
            new_min = calc_vsvdb_min;
            new_max = calc_vsvdb_max;
            needs_update = true;
        }
        break;
      case 2:
        if (vsvdb_max != calc_vsvdb_max) {
            new_max = calc_vsvdb_max;
            needs_update = true;
        }
        break;
    }

    if (needs_update) {
      set_dolby_vsvdb_source_lum(new_min, new_max);
      dump_buffer("DOLBY: DV-LL vsvdb with limit", new_dovi_setting.vsvdb_tbl, new_dovi_setting.vsvdb_len);
    }

    dolby_vision_dolby_vsvdb_source_lum_limit += 2; // Do not do again unless reset.
  }
}

static inline void set_dolby_vsvdb(const unsigned char *vsvdb_tbl, u32 vsvdb_len)
{
  memset(new_dovi_setting.vsvdb_tbl, 0, sizeof(new_dovi_setting.vsvdb_tbl));
  memcpy(new_dovi_setting.vsvdb_tbl, vsvdb_tbl, vsvdb_len);
  new_dovi_setting.vsvdb_len = vsvdb_len;
  new_dovi_setting.vsvdb_changed = 1;

  dump_buffer("DOLBY: vsvdb", new_dovi_setting.vsvdb_tbl, new_dovi_setting.vsvdb_len);

  // If source limit was set then set back so it can be limited again
  if (dolby_vision_dolby_vsvdb_source_lum_limit > 2) dolby_vision_dolby_vsvdb_source_lum_limit -= 2;
}

static inline void set_dolby_vsvdb_when_changed(const unsigned char *vsvdb_tbl, u32 vsvdb_len)
{
  if ((new_dovi_setting.vsvdb_len != vsvdb_len) || (memcmp(new_dovi_setting.vsvdb_tbl, vsvdb_tbl, vsvdb_len) != 0))
    set_dolby_vsvdb(vsvdb_tbl, vsvdb_len);
}

static inline bool load_dolby_vsvdb(const struct dv_info *dv_info, enum signal_format_enum src_format)
{
  bool vp = READ_ONCE(xbmc_dv_vp) != 0;
  bool player_led = READ_ONCE(xbmc_dv_type) != 0;
  bool inject = READ_ONCE(xbmc_dv_vsvdb_inject);
  bool use_payload = vp || (player_led && inject);
  bool use_sink = !vp && dv_info && dv_info->ieeeoui == 0x00d046 &&
                  dv_info->block_flag == CORRECT;

  /* A modeset can temporarily hide the sink. Keep its table and retry. */
  if (!dv_info && !use_payload)
    return false;

  /* Outside VP, load a capable sink before applying any Kodi override. */
  if (use_sink) {
    set_dolby_vsvdb(NULL, 0);
    set_dolby_vsvdb(&dv_info->rawdata[0], dv_info->length + 1);

    // V2-to-V1 conversion for Player Led (non-inject) mode
    if (player_led && !inject) {
      unsigned char *x = &new_dovi_setting.vsvdb_tbl[5];
      const unsigned char v = (x[0] >> 5) & 0x07;
      u16 vsvdb_max = 0;
      u16 vsvdb_min = 0;
      extract_dolby_vsvdb_source_lum(&vsvdb_min, &vsvdb_max);

      if ((src_format == FORMAT_DOVI) || (src_format == FORMAT_DOVI_LL))
        xbmc_dv_md_source_max_pq = (md_buf[current_id][66] << 8) | md_buf[current_id][67];
      else
        xbmc_dv_md_source_max_pq = vsvdb_max;

      if ((v == 2) && (((vsvdb_max > 2671) && (vsvdb_max < 3907)) || ((vsvdb_max > 3906) && (xbmc_dv_md_source_max_pq != 4095)))) {
        unsigned char temp, temp_2;
        x[0] = 0x27;
        u8 max_idx_2 = x[2] >> 3;
        u16 temp_max_2 = xbmc_max_direct_to_pq_lut_2[max_idx_2];
        u8 max_idx_1 = xbmc_find_closest_lut_index(temp_max_2, xbmc_max_direct_to_pq_lut, 128);
        if ((max_idx_1 > 17) && (max_idx_1 < 127)) max_idx_1 = max_idx_1 + 1;
        x[1] = max_idx_1 << 1;
        x[2] = 0x01;
        temp = x[3];
        x[3] = (x[5] << 5) | ((x[6] << 2) & 0x1C) | 0x01;
        temp_2 = x[4];
        x[4] = (temp & 0xFE) | ((x[6] >> 3) & 0x01);
        temp = x[5];
        x[5] = (temp_2 & 0xFE) | ((x[6] >> 4) & 0x01);
        temp_2 = x[6];
        x[6] = (temp & 0xF8) | (temp_2 >> 5);
      }
    }
  }

  // For VP mode, or when DV cap missing, or when injecting: use payload from Kodi
  if (!use_sink || use_payload) {
    size_t payload_str_len = strlen(xbmc_dv_vsvdb_payload);
    if (payload_str_len != 14) {
      pr_info("DOLBY: inject_dolby_vsvdb failed - Cannot parse: Length wrong, must be a Dolby VSVDB V1 or V2 - 14 Hex Char Payload. [%s]\n", xbmc_dv_vsvdb_payload);
      return use_sink; /* The native block is already available to clamp. */
    }
    char dolby_vsvdb[25];
    unsigned char buf[12];
    unsigned int i = 0;
    strcpy(dolby_vsvdb, "EB0146D000");
    strcat(dolby_vsvdb, xbmc_dv_vsvdb_payload);
    for (i = 0; i < 12; i++) {
      char hex_byte[3] = { dolby_vsvdb[i*2], dolby_vsvdb[(i*2)+1], '\0' };
      buf[i] = (unsigned char)(simple_strtoul(hex_byte, NULL, 16) & 0xFF);
    }
    set_dolby_vsvdb(NULL, 0);
    set_dolby_vsvdb(buf, 12);
  }
  xbmc_dv_vsvdb_inject_num += 1;
  return true;
}


#define LEVEL_3_LENGTH 11
#define LEVEL_3_DATA         \
  "\x00\x00\x00\x06"  /* size  */ \
  "\x03"              /* level */ \
  "\x08\x00\x08\x00"  /* data  */ \
  "\x08\x00"          /* data  */

#define LEVEL_5_LENGTH 13
#define LEVEL_5_DATA         \
  "\x00\x00\x00\x08"  /* size  */ \
  "\x05"              /* level */ \
  "\x00\x00\x00\x00"  /* data  */ \
  "\x00\x00\x00\x00"  /* data  */

#define LEVEL_9_LENGTH 6
#define LEVEL_9_DATA         \
  "\x00\x00\x00\x01"  /* size  */ \
  "\x09"              /* level */ \
  "\x00"              /* data  */

#define LEVEL_11_LENGTH 9
#define LEVEL_11_DATA         \
  "\x00\x00\x00\x04"  /* size  */ \
  "\x0B"              /* level */ \
  "\x01\x10\x00\x00"  /* data  */

#define LEVEL_254_LENGTH 7
#define LEVEL_254_DATA       \
  "\x00\x00\x00\x02"  /* size  */ \
  "\xFE"              /* level */ \
  "\x00\x02"          /* data  */

static unsigned char reversed_meta_buffer[CORE_META_LENGTH];
static unsigned char combo_meta_buffer[CORE_META_LENGTH];

static inline size_t reverse_dv_meta(
  unsigned char *metadata,
  const struct md_reg_ipcore3 *in)
{
  size_t byte_size, dw_needed;

  if (!metadata || !in)
    return 0;
  byte_size = (in->raw_metadata[0] & 0xffff00) >> 8;
  if (byte_size < ETSI_META_OFFSET || byte_size > CORE_META_LENGTH)
    return 0;
  /* Match prepare_dv_meta: the first word carries only one payload byte. */
  dw_needed = 1 + (byte_size - 1 + 3) / 4;
  if (in->size > ARRAY_SIZE(in->raw_metadata) ||
      dw_needed > ARRAY_SIZE(in->raw_metadata) || dw_needed > in->size) {
    pr_err("reverse_dv_meta: Metadata size exceeds buffer limits\n");
    return 0; // Error: would read past end
  }

  int i = 0, j = 0;
  for (i = 0; i < dw_needed; i++) {
    if (i == 0) { /*raw_metadata[0] bit7-0 valid, skip bit31-8*/
      metadata[j++] = in->raw_metadata[i] & 0xFF;
    } else {
      put_unaligned_le32(in->raw_metadata[i], &metadata[j]);
      j += 4;
    }
  }

  return byte_size;
}

/* Build an L5 metadata block. Uses detected active area offsets when
 * detection is enabled and Kodi has written non-zero values, otherwise zeros. */
/* Build an L5 metadata block. Uses detected active area offsets when
 * detection is enabled and values are available, but respects the same
 * OSD/subtitle gating as source L5 — detected L5 is suppressed when
 * the OSD is active or subtitles are signaled, so the TV doesn't crop
 * the OSD overlay. */
/* Write the L5 block header + four offsets, with the same OSD/subtitle
 * suppression gate as both source-L5 forwarding and the legacy detect path.
 * Caller picks the value source via the wrapper functions below. */
static inline void build_level_5_data_from(unsigned char *dst,
                                            u16 top, u16 bottom,
                                            u16 left, u16 right)
{
  dst[0] = 0x00; dst[1] = 0x00; dst[2] = 0x00; dst[3] = 0x08;
  dst[4] = 0x05;

  bool suppress = (xbmc_meta_level_5_osdst && dolby_vision_xbmc_osd) ||
                  (xbmc_meta_level_5_subt && dolby_vision_subtitles);

  if (!suppress) {
    dst[5]  = (left >> 8) & 0xFF;
    dst[6]  = left & 0xFF;
    dst[7]  = (right >> 8) & 0xFF;
    dst[8]  = right & 0xFF;
    dst[9]  = (top >> 8) & 0xFF;
    dst[10] = top & 0xFF;
    dst[11] = (bottom >> 8) & 0xFF;
    dst[12] = bottom & 0xFF;
  } else {
    memset(dst + 5, 0, 8);
  }
}

/* Legacy detect path: only writes values if at least one is non-zero. */
static inline void build_level_5_data(unsigned char *dst)
{
  if (xbmc_detect_active_area &&
      (xbmc_detected_l5_top || xbmc_detected_l5_bottom ||
       xbmc_detected_l5_left || xbmc_detected_l5_right)) {
    build_level_5_data_from(dst,
                            xbmc_detected_l5_top, xbmc_detected_l5_bottom,
                            xbmc_detected_l5_left, xbmc_detected_l5_right);
  } else {
    /* No detected values to write — emit empty header+zeros, matching the
     * pre-refactor behavior. */
    dst[0] = 0x00; dst[1] = 0x00; dst[2] = 0x00; dst[3] = 0x08;
    dst[4] = 0x05;
    memset(dst + 5, 0, 8);
  }
}

/* Override path: writes xbmc_override_l5_* values unconditionally (allows
 * "0,0,0,0" as a legitimate "no bars" override). */
static inline void build_level_5_override_data(unsigned char *dst)
{
  build_level_5_data_from(dst,
                          xbmc_override_l5_top, xbmc_override_l5_bottom,
                          xbmc_override_l5_left, xbmc_override_l5_right);
}

/* Additive override: the frame's source L5 offsets plus the override
 * offsets, saturated to u16. src_l5 points at the source L5 block
 * (layout as written by build_level_5_data_from); offsets live at
 * bytes 5..12 as big-endian u16 left/right/top/bottom. */
static inline u16 l5_saturating_add(u16 a, u16 b)
{
  u32 sum = (u32)a + (u32)b;

  return (sum > 0xFFFF) ? 0xFFFF : (u16)sum;
}

static inline void build_level_5_additive_data(unsigned char *dst,
                                               const unsigned char *src_l5,
                                               u8 clear_edges)
{
  u16 left   = ((u16)src_l5[5] << 8)  | src_l5[6];
  u16 right  = ((u16)src_l5[7] << 8)  | src_l5[8];
  u16 top    = ((u16)src_l5[9] << 8)  | src_l5[10];
  u16 bottom = ((u16)src_l5[11] << 8) | src_l5[12];

  /* Clear only the authored part. Kodi's fit-to-screen padding remains. */
  if (clear_edges & 1)
    top = 0;
  if (clear_edges & 2)
    bottom = 0;
  if (clear_edges & 4)
    left = 0;
  if (clear_edges & 8)
    right = 0;

  build_level_5_data_from(dst,
                          l5_saturating_add(top, xbmc_override_l5_top),
                          l5_saturating_add(bottom, xbmc_override_l5_bottom),
                          l5_saturating_add(left, xbmc_override_l5_left),
                          l5_saturating_add(right, xbmc_override_l5_right));
}

/* Selector — picks override or detect helper based on the force flag.
 * Used by the L5-append paths (out-of-order and end-of-loop) so the
 * override correctly drives them too, not just the in-stream substitution. */
static inline void build_level_5_data_select(unsigned char *dst,
					    const struct provider_active_area_req_s *area)
{
  if (xbmc_force_l5_override)
    build_level_5_override_data(dst);
  else if (xbmc_detect_active_area && area && area->valid)
    build_level_5_data_from(dst, area->top, area->bottom, area->left, area->right);
  else
    build_level_5_data(dst);
}

static bool live_l5_clamp_enabled(void)
{
  return READ_ONCE(xbmc_clamp_l5) && !xbmc_dv_vp &&
         dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL;
}

/* Compare each authored offset in source pixels before output scaling.
 * The decoder owns measurement history and invalidates it on reset. */
static void clamp_authored_l5(u8 *block, const struct provider_active_area_req_s *area)
{
  const u16 measured[] = { area->left, area->right, area->top, area->bottom };
  unsigned int i;

  for (i = 0; i < ARRAY_SIZE(measured); i++) {
    u8 *offset = block + 5 + 2 * i;

    if (get_unaligned_be16(offset) > measured[i] + 16)
      put_unaligned_be16(measured[i], offset);
  }
}

/* Check if an L5 block in the metadata has all-zero offsets */
static inline bool is_level_5_all_zero(const unsigned char *l5_block)
{
  int i;
  for (i = 5; i < 13; i++) {
    if (l5_block[i] != 0)
      return false;
  }
  return true;
}

/* A late source L5 must still take precedence over a synthesized block. */
static bool source_has_level_5(const u8 *block, size_t size)
{
	while (size >= 5) {
		size_t payload = get_unaligned_be32(block);

		if (payload > size - 5)
			break;
		if (block[4] == 5)
			return true;
		block += payload + 5;
		size -= payload + 5;
	}
	return false;
}

/*
 * L5 and Kodi's padding are in source pixels. Scale only the finished
 * output block, after composition and suppression. Aspect fit uses the
 * limiting axis: 3840x1600 plus 280-line bars still fills a 2160p mode.
 */
static void scale_level_5_data(u8 *block, u32 w, u32 h,
			       const struct vinfo_s *vinfo)
{
	u32 dst_w, dst_h, src, dst, i;

	if (!vinfo || !w || !h || w >= 0xffff || h >= 0xffff)
		return;
	dst_w = vinfo->width;
	dst_h = vinfo->height;
	if (!dst_w || !dst_h || dst_w >= 0xffff || dst_h >= 0xffff)
		return;

	if (dst_w * h <= dst_h * w) {
		src = w;
		dst = dst_w;
	} else {
		src = h;
		dst = dst_h;
	}
	if (src == dst)
		return;

	/* All factors fit in 16 bits. Round once and saturate on upscale. */
	for (i = 5; i < LEVEL_5_LENGTH; i += 2) {
		u32 offset = get_unaligned_be16(block + i);

		offset = (offset * dst + src / 2) / src;
		put_unaligned_be16(offset > 0xffff ? 0xffff : offset, block + i);
	}
}

// replace core register format meta levels in core_meta with orig meta from source.
// source_header: also describe the signal with the source's own fields and matrices.
static inline bool source_meta_copy(
  unsigned char* orig_meta_buffer, 
  size_t orig_meta_size,
  struct md_reg_ipcore3 *core_meta,
  const struct provider_active_area_req_s *area,
  bool source_header, u32 w, u32 h, const struct vinfo_s *vinfo)
{
  if (!orig_meta_buffer || !core_meta) {
    pr_err("source_meta_copy: Invalid input parameters (null pointers)\n");
    return false;
  }

  // Check if orig_meta_size is valid
  if (orig_meta_size < ETSI_META_OFFSET) {
    pr_err("source_meta_copy: Invalid orig_meta_size (%zu) < ETSI_META_OFFSET (%d)\n", orig_meta_size, ETSI_META_OFFSET);
    return false;
  }

  // reverse the metadata formatting from register format back to ETSI format.
  size_t reversed_meta_size = reverse_dv_meta(reversed_meta_buffer, core_meta);
  if (reversed_meta_size == 0) {
    pr_err("source_meta_copy: Could not reverse dv metadata.\n");
    return false;
  }

  if ((debug_dolby & 4) && dump_enable) {
    dump_buffer("DOLBY: original ETSI display management metadata", orig_meta_buffer, orig_meta_size);
    dump_buffer("DOLBY: reversed ETSI display management metadata", reversed_meta_buffer, reversed_meta_size);
  }

  // ETSI GS CCM 001 V1.1.1 (2017-02)
  // 71 Bytes in the main block (including number of ext blocks byte)

  // Copy base ETSI metadata from reversed
  memcpy(combo_meta_buffer, reversed_meta_buffer, ETSI_META_OFFSET);
  if (source_header) {
    memcpy(combo_meta_buffer + DV_SRC_MD_YCC2RGB, orig_meta_buffer + DV_SRC_MD_YCC2RGB,
           DV_SRC_MD_MIN_PQ - DV_SRC_MD_YCC2RGB);
    combo_meta_buffer[DV_SRC_MD_CHROMA] = 1; // the tunnel is 4:2:2
  }

  size_t combo_meta_size = ETSI_META_OFFSET;
  unsigned char* combo_index = combo_meta_buffer + ETSI_META_OFFSET;
  const unsigned char* orig_index = orig_meta_buffer + ETSI_META_OFFSET;
  const unsigned char* orig_end_index = orig_meta_buffer + orig_meta_size;

  // Validate buffer sizes upfront
  size_t remaining_space = CORE_META_LENGTH - ETSI_META_OFFSET;
  size_t remaining_input = orig_meta_size - ETSI_META_OFFSET;

  unsigned int num_levels = 0;
  uint8_t level = 0;
  bool level_1_done = false;
  bool level_3_done = false;
  bool level_5_done = false;
  bool level_8_done = false;
  size_t level_8_size = 0;
  bool level_9_done = false;
  bool level_11_done = false;
  bool level_254_done = false;
  bool convert_to_hdr10plus = false;
  bool allow_level_5_source = (xbmc_meta_level_5
      && !(xbmc_meta_level_5_osdst && dolby_vision_xbmc_osd)
      && !(xbmc_meta_level_5_subt && dolby_vision_subtitles));

  /* A source L5 can follow L6 even without live measurements (e.g. FEL).
   * Keep the existing insertion order when suppressing a non-live L5. */
  bool has_source_l5 = (area || allow_level_5_source) &&
                       source_has_level_5(orig_index, remaining_input);

  while (orig_index < orig_end_index)
  {
    size_t payload, level_size;
    if (remaining_input < 5)
      return false;
    payload = get_unaligned_be32(orig_index);
    if (payload > remaining_input - 5)
      return false;
    level = orig_index[4];
    if (level == 5 && payload < 8)
      return false;
    level_size = payload + 5;
    if (level_size > remaining_space)
      return false;

    if ((level > 5) && !level_5_done && level_1_done && !has_source_l5)
    {
      if (remaining_space < LEVEL_5_LENGTH || num_levels == 255)
        return false;
      build_level_5_data_select(combo_index, area);
      scale_level_5_data(combo_index, w, h, vinfo);
      combo_index += LEVEL_5_LENGTH;
      combo_meta_size += LEVEL_5_LENGTH;
      remaining_space -= LEVEL_5_LENGTH;
      num_levels++;
      level_5_done = true;
      if (level_size > remaining_space)
        return false;
    }

    /* Skip L8 blocks whose size differs from the first L8 seen —
     * variable-length L8 sequences corrupt some TV DV parsers,
     * causing screen blackout (e.g. Super Mario Bros Movie 2023,
     * Marty Supreme). */
    level_8_done = (level == 8) && (level_8_size != 0) && (level_8_size != level_size);

    if (((level >= 1) && (level <= 4)) ||
        (allow_level_5_source && (level == 5)) ||
        (level == 7) ||
        (!level_8_done && (level == 8)) ||
        (level > 8))
    {
      if (num_levels == 255)
        return false;
      if (level == 5) {
        level_5_done = true;
        if (remaining_space < LEVEL_5_LENGTH)
          return false;
        /* Substitute source L5 in two cases (both gated by
         * xbmc_detect_active_area as the master enable):
         *   1. xbmc_force_l5_override: unconditional override path
         *      (service.p3i.override addon). Uses xbmc_override_l5_*;
         *      0,0,0,0 is a valid override meaning "no bars".
         *      With xbmc_l5_override_additive (Kodi auto-letterbox on
         *      cropped encodes) the override is added to the frame's
         *      source L5 instead, so variable in-picture bars compose
         *      with the player-added padding per frame.
         *   2. Otherwise: legacy auto-fill path — only when source L5
         *      is all-zero AND we have at least one non-zero detected
         *      value. Uses xbmc_detected_l5_*. */
        bool substituted = false;
        if (xbmc_detect_active_area) {
          if (xbmc_force_l5_override) {
            if (xbmc_l5_override_additive)
              build_level_5_additive_data(combo_index, orig_index,
                  area && live_l5_clamp_enabled() ? area->clear_edges : 0);
            else
              build_level_5_override_data(combo_index);
            substituted = true;
          } else if (is_level_5_all_zero(orig_index) &&
                     ((area && area->valid) || xbmc_detected_l5_top ||
                      xbmc_detected_l5_bottom || xbmc_detected_l5_left ||
                      xbmc_detected_l5_right)) {
            build_level_5_data_select(combo_index, area);
            substituted = true;
          }
        }
        if (substituted) {
          scale_level_5_data(combo_index, w, h, vinfo);
          combo_index += LEVEL_5_LENGTH;
          combo_meta_size += LEVEL_5_LENGTH;
          remaining_space -= LEVEL_5_LENGTH;
          num_levels++;
          orig_index += level_size;
          remaining_input -= level_size;
          continue;
        }
      }
      memcpy(combo_index, orig_index, level_size);
      if (level == 5) {
        if (area && area->valid && live_l5_clamp_enabled() && !xbmc_force_l5_override)
          clamp_authored_l5(combo_index, area);
        scale_level_5_data(combo_index, w, h, vinfo);
      }
      combo_index += level_size;
      combo_meta_size += level_size;
      remaining_space -= level_size;
      num_levels++;
      switch (level)
      {
        case 1:
          level_1_done = true;
          break;
        case 3:
          level_3_done = true;
          break;
        case 8:
          level_8_size = level_size;
          break;
        case 9:
          level_9_done = true;
          break;
        case 11:
          level_11_done = true;
          break;
        case 254:
          level_254_done = true;
          break;
        default:
          break;
      }
    }

    orig_index += level_size;
    remaining_input -= level_size;
  }

  // CMv4.0 injection via xbmc_dv_hdr10plus_conv is no longer needed:
  // the RPU writer includes L3/L9/L11/L254 directly (Kodi-side).
  // convert_to_hdr10plus = (level_1_done && xbmc_dv_hdr10plus_conv);

  if (!level_5_done && level_1_done)
  {
    if (remaining_space < LEVEL_5_LENGTH || num_levels == 255)
      return false;
    build_level_5_data_select(combo_index, area);
    scale_level_5_data(combo_index, w, h, vinfo);
    combo_index += LEVEL_5_LENGTH;
    combo_meta_size += LEVEL_5_LENGTH;
    num_levels++;
  }

  combo_meta_buffer[ETSI_META_OFFSET-1] = num_levels; // update number of levels.

  if ((debug_dolby & 4) && dump_enable) 
    dump_buffer("DOLBY: combined ETSI display management metadata", combo_meta_buffer, combo_meta_size);

  // push back into the core format raw_metadata.
  return prepare_dv_meta(core_meta, combo_meta_buffer, combo_meta_size) > 0;
}

static void trace_live_frame_l5(const struct vframe_s *vf,
				const struct md_reg_ipcore3 *core_meta,
				const struct provider_active_area_req_s *area)
{
	size_t size, pos;

	size = reverse_dv_meta(reversed_meta_buffer, core_meta);
	for (pos = ETSI_META_OFFSET; pos + 5 <= size;) {
		const u8 *block = reversed_meta_buffer + pos;
		size_t payload = get_unaligned_be32(block);

		if (payload > size - pos - 5)
			break;
		if (block[4] == 5 && payload >= 8) {
			pr_info("p3i-frame-l5 pts=%u head=%x index=%u sample=%u in=%u/%u/%u/%u out=%u/%u/%u/%u\n",
				vf->pts, vf->compHeadAddr, vf->index_disp, area->valid,
				area->top, area->bottom, area->left, area->right,
				get_unaligned_be16(block + 9), get_unaligned_be16(block + 11),
				get_unaligned_be16(block + 5), get_unaligned_be16(block + 7));
			return;
		}
		pos += payload + 5;
	}
	pr_info("p3i-frame-l5 pts=%u head=%x index=%u absent\n",
		vf->pts, vf->compHeadAddr, vf->index_disp);
}

static u32 last_total_md_size;
static u32 last_total_comp_size;
/* toggle mode: 0: not toggle; 1: toggle frame; 2: use keep frame */
static int dv_parse_metadata_internal(struct vframe_s *vf,
				u8 toggle_mode,
				bool bypass_release,
				bool drop_flag)
{
	const struct vinfo_s *vinfo = get_current_vinfo();
	const struct dv_info *dv_info;
	bool vsvdb_ready = true;
	struct vframe_s *el_vf;
	struct provider_aux_req_s req;
	struct provider_aux_req_s el_req;
	int flag;
	enum signal_format_enum src_format = FORMAT_SDR;
	enum signal_format_enum check_format;
	enum signal_format_enum dst_format;
	enum signal_format_enum cur_src_format;
	enum signal_format_enum cur_dst_format;
	int total_md_size = 0;
	int total_comp_size = 0;
	bool el_flag = 0;
	bool el_halfsize_flag = 1;
	u32 w = 0xffff;
	u32 h = 0xffff;
	int meta_flag_bl = 1;
	int meta_flag_el = 1;
	int src_bdp = 12;
	bool video_frame = false;
	u64 backend_epoch = dv_backend_generation();
	u64 graphics_trace_cp = 0;
	struct vframe_master_display_colour_s *p_mdc;
	unsigned int current_mode = dolby_vision_mode;
	u32 target_lumin_max = 0;
	enum input_mode_enum input_mode = IN_MODE_OTT;
	enum priority_mode_enum pri_mode = V_PRIORITY;
	u32 graphic_min = 50; /* 0.0001 */
	u32 graphic_max = 100; /* 1 */
	int ret_flags = 0;
	static int bypass_frame = -1;
	static int last_current_format;
	int ret = -1;
	bool mel_flag = false;
	bool use_new = false;
	bool film_format = false;
	unsigned long time_use = 0;
	struct timeval start;
	struct timeval end;
	memset(&req, 0, (sizeof(struct provider_aux_req_s)));
	memset(&el_req, 0, (sizeof(struct provider_aux_req_s)));

	if (!dolby_vision_enable || !module_installed)
		return -1;

	/* provider changed = new source stream. Release the metadata parser
	 * and drop the last-good-parse backups so the previous stream's
	 * metadata cannot leak into this one. Without this, SDR content
	 * whose T35 SEI false-triggers the DV/VS10 probe inherits the
	 * previous DV title's metadata through the parse-failure backup
	 * restore in parse_sei_and_meta (guard sees total_md_size != 0),
	 * and every frame then renders through the stale dovi_setting
	 * (green/purple picture). The play_id based release in
	 * parse_sei_and_meta_ext only works for the v4l path; this covers
	 * the amports/OTT path.
	 */
	if (dv_provider_changed) {
		dv_provider_changed = false;
		dv_retire_new();
		dv_new_runtime_failed = false;
		if (metadata_parser) {
			dv_legacy_release();
			metadata_parser = NULL;
			pr_dolby_dbg("provider change, release parser\n");
		}
		backup_comp_size = 0;
		backup_md_size = 0;
		last_total_md_size = 0;
		last_total_comp_size = 0;
		dolby_vision_clear_buf();
	}

	if (vf) {
		video_frame = true;
		w = (vf->type & VIDTYPE_COMPRESS) ? vf->compWidth : vf->width;
		h = (vf->type & VIDTYPE_COMPRESS) ? vf->compHeight : vf->height;
	}

	if (vf && (vf->source_type == VFRAME_SOURCE_TYPE_OTHERS))
	{
		enum vframe_signal_fmt_e fmt;

		input_mode = IN_MODE_OTT;
		req.vf = vf;
		req.bot_flag = 0;
		req.aux_buf = NULL;
		req.aux_size = 0;
		req.dv_enhance_exist = 0;

		/* check source format */
		fmt = get_vframe_src_fmt(vf);
		if ((fmt == VFRAME_SIGNAL_FMT_DOVI ||
		    fmt == VFRAME_SIGNAL_FMT_INVALID) &&
		    !vf->discard_dv_data) {
			vf_notify_provider_by_name
				(dv_provider,
				 VFRAME_EVENT_RECEIVER_GET_AUX_DATA,
				  (void *)&req);
		}

		/* use callback aux date first, if invalid, use sei_ptr */
		if ((!req.aux_buf || !req.aux_size) &&
		    (fmt == VFRAME_SIGNAL_FMT_DOVI))
		{
			u32 sei_size = 0;
			char *sei;

			if (debug_dolby & 1)
				pr_dolby_dbg("no aux %p %x, el %d from %s, use sei_ptr\n",
					     req.aux_buf,
					     req.aux_size,
					     req.dv_enhance_exist,
					     dv_provider);

			sei = (char *)get_sei_from_src_fmt(vf, &sei_size);

			if (sei && sei_size) {
				req.aux_buf = sei;
				req.aux_size = sei_size;
				req.dv_enhance_exist = vf->src_fmt.dual_layer;
			}
		}

		if (debug_dolby & 1)
			pr_dolby_dbg("%s get vf %p(%d), fmt %d, aux %p %x, el %d\n",
				     dv_provider, vf, vf->discard_dv_data, fmt,
				     req.aux_buf,
				     req.aux_size,
				     req.dv_enhance_exist);

		/* parse meta in base layer */
		if (toggle_mode != 2) {
			ret = get_md_from_src_fmt(vf);
			if (ret == 1) { /*parse succeeded*/
				meta_flag_bl = 0;
				src_format = FORMAT_DOVI;
				if (!drop_flag) {
					memcpy(md_buf[current_id], vf->src_fmt.md_buf, vf->src_fmt.md_size);
					memcpy(comp_buf[current_id], vf->src_fmt.comp_buf, vf->src_fmt.comp_size);
				}
				total_md_size =  vf->src_fmt.md_size;
				total_comp_size =  vf->src_fmt.comp_size;
				ret_flags = vf->src_fmt.parse_ret_flags;
				if ((debug_dolby & 4) && dump_enable) {
					dump_buffer("DOLBY: ETSI display management metadata", vf->src_fmt.md_buf, total_md_size);
					dump_buffer("DOLBY: ETSI composing metadata", vf->src_fmt.comp_buf, total_comp_size);
				}
			} else {  /*no parse or parse failed*/
				meta_flag_bl =
				parse_sei_and_meta
					(vf, &req,
					 &total_comp_size,
					 &total_md_size,
					 &src_format,
					  &ret_flags, drop_flag);
				/* T35 SEI falsely detected as DV RPU but
				 * parser failed — not actual DV content */
				if (meta_flag_bl && src_format == FORMAT_DOVI &&
				    total_md_size == 0 && total_comp_size == 0)
					src_format = FORMAT_SDR;
			}

			if (force_mel) ret_flags = 1;

			if (ret_flags && req.dv_enhance_exist) {

				if (dv_provider_is_dvbldec)
					vf_notify_provider_by_name(
						dv_provider,
					 	VFRAME_EVENT_RECEIVER_DOLBY_BYPASS_EL,
						(void *)&req);

				pr_dolby_dbg("bypass mel\n");
			}

			if (ret_flags == 1) mel_flag = true;

			// Logic for Profile 4 - which at the moememnt is not set (dolby_vision_profile) - this is only usage of the module param.
			if (!is_dv_standard_es(req.dv_enhance_exist, ret_flags, w)) {
				src_format = FORMAT_SDR;
				total_comp_size = 0;
				total_md_size = 0;
				src_bdp = 10;
				bypass_release = true;
			}

			if ((is_meson_tm2_stbmode() || is_meson_sc2()) &&
			    (req.dv_enhance_exist && !mel_flag &&
			    ((dolby_vision_flags & FLAG_CERTIFICAION) == 0)) &&
			    !enable_fel) {
				src_format = FORMAT_SDR;
				total_comp_size = 0;
				total_md_size = 0;
				src_bdp = 10;
				bypass_release = true;
			}

		} else if (is_dolby_vision_stb_mode()) {
			src_format = dovi_setting.src_format;
		}

		if (src_format != FORMAT_DOVI && is_hdr10_frame(vf)) {
			src_format = FORMAT_HDR10;
			/* prepare parameter from SEI for hdr10 */
			p_mdc =	&vf->prop.master_display_colour;
			prepare_hdr10_param(p_mdc, &hdr10_param);
			/* for 962x with v1.4 or stb with v2.3 may use 12 bit */
			src_bdp = 10;
			req.dv_enhance_exist = 0;
		}

		if (src_format != FORMAT_DOVI && is_hlg_frame(vf))
			src_format = FORMAT_HLG;

		if (src_format != FORMAT_DOVI && is_hdr10plus_frame(vf))
			src_format = FORMAT_HDR10PLUS;

		if (src_format != FORMAT_DOVI && is_mvc_frame(vf))
			src_format = FORMAT_MVC;

		if ((src_format != FORMAT_CUVA) && is_cuva_frame(vf))
			src_format = FORMAT_CUVA;

		/* TODO: need 962e ? */
		if (src_format == FORMAT_SDR &&
		    is_dolby_vision_stb_mode() &&
		    !req.dv_enhance_exist)
			src_bdp = 10;

		if (((debug_dolby & 1) || frame_count == 0) && toggle_mode == 1)
			pr_info("DV:[%d,%lld,%d,%s,%d,%d]\n",
				frame_count, vf->pts_us64, src_bdp,
				(src_format == FORMAT_HDR10) ? "HDR10" :
				(src_format == FORMAT_DOVI ? "DOVI" :
				(src_format == FORMAT_HLG ? "HLG" :
				(src_format == FORMAT_HDR10PLUS ? "HDR10+" :
				(src_format == FORMAT_CUVA ? "CUVA" :
				(req.dv_enhance_exist ? "DOVI (el meta)" : "SDR"))))),
				 req.aux_size, req.dv_enhance_exist);

		if (src_format != FORMAT_DOVI && !req.dv_enhance_exist)
			memset(&req, 0, sizeof(req));

		/* check dvel decoder is active, if active, should */
		/* get/put el data, otherwise, dvbl is stuck */
		if (req.dv_enhance_exist && toggle_mode == 1 &&
		    dvel_provider_is_dveldec)
		{
			el_vf = dvel_vf_get();
			if (el_vf && ((el_vf->pts_us64 == vf->pts_us64) ||
			              !(dolby_vision_flags & FLAG_CHECK_ES_PTS)))
			{
				if (debug_dolby & 2)
					pr_dolby_dbg("+++ get bl(%p-%lld) with el(%p-%lld) +++\n",
						vf, vf->pts_us64, el_vf, el_vf->pts_us64);
			
				if (meta_flag_bl) {
					int el_md_size = 0;
					int el_comp_size = 0;

					el_req.vf = el_vf;
					el_req.bot_flag = 0;
					el_req.aux_buf = NULL;
					el_req.aux_size = 0;

					if (dv_provider_is_dvbldec)
						vf_notify_provider_by_name(
						   "dveldec",
						   VFRAME_EVENT_RECEIVER_GET_AUX_DATA,
						   (void *)&el_req);

					if (el_req.aux_buf && el_req.aux_size)
					{
						meta_flag_el = parse_sei_and_meta(
										el_vf, &el_req,
							 			&el_comp_size,
							 			&el_md_size,
							 			&src_format,
							 			&ret_flags, drop_flag);
					}

					if (!meta_flag_el) {
						total_comp_size = el_comp_size;
						total_md_size = el_md_size;
						src_bdp = 12;
					}

					/* force set format as DOVI when meta data error */
					if (meta_flag_el &&
					    el_req.aux_buf &&
					    el_req.aux_size)
						src_format = FORMAT_DOVI;

					if (debug_dolby & 2)
						pr_dolby_dbg("el mode:src_fmt:%d,meta_flag_el:%d\n",
						             src_format, meta_flag_el);

					if (meta_flag_el && frame_count == 0)
						pr_info("el mode:parser err,aux %p,size:%d\n",
						        el_req.aux_buf, el_req.aux_size);

				}
				dolby_vision_vf_add(vf, el_vf);
				el_flag = 1;
				if (vf->width == el_vf->width)
					el_halfsize_flag = 0;
			} else {
				if (!el_vf)
					pr_dolby_error("bl(%p-%lld) not found el\n", vf, vf->pts_us64);
				else
					pr_dolby_error("bl(%p-%lld) not found el(%p-%lld)\n",
					               vf, vf->pts_us64, el_vf, el_vf->pts_us64);
			}

		} else if (toggle_mode == 1) {

			if (debug_dolby & 2)
				pr_dolby_dbg("+++ get bl(%p-%lld) +++ at %u\n", vf, vf->pts_us64, __LINE__);

			dolby_vision_vf_add(vf, NULL);
		}

		if (req.dv_enhance_exist) el_flag = 1;

		if (toggle_mode != 2)
		{
			if (!drop_flag) {
				last_total_md_size = total_md_size;
				last_total_comp_size = total_comp_size;
			}

		} else if (meta_flag_bl && meta_flag_el) {

			total_md_size = last_total_md_size;
			total_comp_size = last_total_comp_size;

			if (is_dolby_vision_stb_mode()) el_flag = dovi_setting.el_flag;

			mel_flag = mel_mode;

			if (debug_dolby & 2)
				pr_dolby_dbg("update el_flag %d, melFlag %d\n", el_flag, mel_flag);

			meta_flag_bl = 0;
		}

		if (el_flag && !mel_flag && !enable_fel &&
		    ((dolby_vision_flags & FLAG_CERTIFICAION) == 0))
		{
			el_flag = 0;
			dolby_vision_el_disable = true;
		}

		if (src_format != FORMAT_DOVI) {
			el_flag = 0;
			mel_flag = 0;
		}
	}

	if ((src_format == FORMAT_DOVI) && meta_flag_bl && meta_flag_el) {
		/* dovi frame no meta or meta error */
		/* use old setting for this frame   */
		pr_dolby_dbg("no meta or meta err!\n");
		return -1;
	}

	/* if not DOVI, release metadata_parser */
	if (vf && (src_format != FORMAT_DOVI) && metadata_parser && !bypass_release)
	{
		dv_legacy_release();

		metadata_parser = NULL;
		pr_dolby_dbg("parser release\n");
	}

	if (drop_flag) {
		if (dv_new_route(src_format, dv_mode_dst_format(), vinfo))
			dv_prepare_new(&req, true, false, src_format);
		pr_dolby_dbg("drop frame_count %d\n", frame_count);
		return 1;
	}

	check_format = src_format;
	if (vf) {
		update_src_format(check_format, vf);
		last_current_format = check_format;
	}

	if (dolby_vision_request_mode != 0xff) {
		dolby_vision_mode = dolby_vision_request_mode;
		dolby_vision_request_mode = 0xff;
	}

	current_mode = dolby_vision_mode;

	if (dolby_vision_policy_process(&current_mode, check_format, vf)) 
	{
		if (!dolby_vision_wait_init) dolby_vision_set_toggle_flag(1);

		pr_info("[%s]output change from %d to %d\n", __func__, dolby_vision_mode, current_mode);

		dolby_vision_target_mode = current_mode;
		dolby_vision_mode = current_mode;

		if (is_dolby_vision_stb_mode()) new_dovi_setting.mode_changed = 1;

		pr_dolby_dbg("[%s]output change from %d to %d(%d, %p, %d)\n",
		             __func__, dolby_vision_mode, current_mode,
		             toggle_mode, vf, src_format);
	} else {
		dolby_vision_target_mode = dolby_vision_mode;
	}

	if (get_hdr_module_status(VD1_PATH) != HDR_MODULE_ON && check_format == FORMAT_SDR) 
	{
		/* insert 2 SDR frames before send DOVI */
		if ((dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL ||
		     dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT) &&
		    (last_current_format == FORMAT_HLG ||
		     last_current_format == FORMAT_HDR10PLUS)) 
		{
			bypass_frame = 0;
			pr_dolby_dbg("[%s] source transition from %d to %d\n",
			             __func__, last_current_format, check_format);
		}
		last_current_format = check_format;
	}

	if (bypass_frame >= 0 && bypass_frame < MIN_TRANSITION_DELAY) {
		dolby_vision_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
		bypass_frame++;
	} else {
		bypass_frame = -1;
	}

	if (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_BYPASS
		&& dolby_vision_wait_count == 0) {
		new_dovi_setting.video_width = 0;
		new_dovi_setting.video_height = 0;
		new_dovi_setting.mode_changed = 0;
		dolby_vision_wait_on = false;
		if (get_hdr_module_status(VD1_PATH) == HDR_MODULE_BYPASS)
			return 1;
		return -1;
	}

	if (!p_funcs_stb) return -1;

	/* update input mode for HDMI in STB core */
	if (is_meson_tm2_stbmode()) {
		dolby_vision_run_mode_delay = 0;
	}
	/* check dst format */
	if (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL ||
	    dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT)
		dst_format = FORMAT_DOVI;
	else if (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_HDR10)
		dst_format = FORMAT_HDR10;
	else
		dst_format = FORMAT_SDR;

	/* STB core */
	/* check target luminance */
	graphic_min = dolby_vision_graphic_min;
	if (dolby_vision_graphic_max != 0) {
		graphic_max = dolby_vision_graphic_max;
	} else {
		if ((dolby_vision_flags & FLAG_FORCE_DOVI_LL) ||
		    dolby_vision_ll_policy >= DOLBY_VISION_LL_YUV422) {
			graphic_max = dv_target_graphics_LL_max[target_lum_src(src_format)][dst_format];
		} else {
			graphic_max = dv_target_graphics_max[target_lum_src(src_format)][dst_format];
		}
		if (dv_graphic_blend_test && dst_format == FORMAT_HDR10)
			graphic_max = dv_HDR10_graphics_max;
	}

	dv_info = sink_dv_info(vinfo);
	if (dolby_vision_flags & FLAG_USE_SINK_MIN_MAX) {
		if (dv_info && dv_info->ieeeoui == 0x00d046) {
			if (dv_info->ver == 0) {
				/* need lookup PQ table ... */
			} else if (dv_info->ver == 1) {
				if (dv_info->tmaxLUM) {
					/* Target max luminance = 100+50*CV */
					graphic_max =
					target_lumin_max =
						(dv_info->tmaxLUM * 50 + 100);
					/* Target min luminance = (CV/127)^2 */
					graphic_min =
					dolby_vision_target_min =
						(dv_info->tminLUM * dv_info->tminLUM)
						* 10000 / (127 * 127);
				}
			}
		} else if (vinfo && (sink_hdr_support(vinfo) & HDR_SUPPORT)) {
			if (vinfo->hdr_info.lumi_max) {
				/* Luminance value = 50 * (2 ^ (CV/32)) */
				graphic_max =
				target_lumin_max = 50 <<
					(vinfo->hdr_info.lumi_max >> 5);
				/* Desired Content Min Luminance =*/
				/*	Desired Content Max Luminance*/
				/*	* (CV/255) * (CV/255) / 100	*/
				graphic_min =
				dolby_vision_target_min =
					target_lumin_max * 10000
					* vinfo->hdr_info.lumi_min
					* vinfo->hdr_info.lumi_min
					/ (255 * 255 * 100);
			}
		}
		if (target_lumin_max) {
			dolby_vision_target_max[0][0] =
			dolby_vision_target_max[0][1] =
			dolby_vision_target_max[1][0] =
			dolby_vision_target_max[1][1] =
			dolby_vision_target_max[2][0] =
			dolby_vision_target_max[2][1] =
				target_lumin_max;
		} else if (dv_info) {
			memcpy(dolby_vision_target_max,
			       dolby_vision_default_max,
			       sizeof(unsigned int[3][3]));
		}
	}

	if (is_osd_off) {
		graphic_min = 0;
		graphic_max = 0;
	}

	if (new_dovi_setting.video_width && new_dovi_setting.video_height) {
	/* Toggle multiple frames in one vsync case: */
	/* new_dovi_setting.video_width will be available, but not be applied */
	/* So use new_dovi_setting as reference instead of dovi_setting. */
	/* To avoid unnecessary reset control_path. */
		cur_src_format = new_dovi_setting.src_format;
		cur_dst_format = new_dovi_setting.dst_format;
	} else {
		cur_src_format = dovi_setting.src_format;
		cur_dst_format = dovi_setting.dst_format;
	}

	if (src_format != cur_src_format ||
	    dst_format != cur_dst_format) {
		pr_dolby_dbg
		("reset: src:%d-%d, dst:%d-%d, frame_count:%d, flags:0x%x\n",
		 cur_src_format, src_format,
		 cur_dst_format, dst_format,
		 frame_count, dolby_vision_flags);
		destroy_context();
	}

	/* Graphics-only processing (no vf: GUI, or before the first frame of a
	 * playback) has no video size, which the newer library rejects (-EINVAL).
	 * Keep it on legacy instead of marking the newer backend failed: that
	 * flag clears only on the next provider change, so one such call after
	 * playback start ran the whole playback on legacy. */
	use_new = video_frame && dv_new_route(src_format, dst_format, vinfo);
	if (use_new && !dv_prepare_new(&req, false, toggle_mode == 2, src_format)) {
		dv_new_runtime_failed = true;
		dv_retire_new();
		use_new = false;
	}
	if (!use_new)
		dv_retire_new();

	// Load the VSVDB from xbmc if injected or obtain from vout (hdmi sink) if present.
	if (xbmc_dv_vsvdb_inject_num < 24)
		vsvdb_ready = load_dolby_vsvdb(dv_info, src_format);

	/* DV-LL (non-VP): clamp VSVDB luminance to source content's max PQ.
	 * This tells the DV library the effective display range matches the
	 * source, which can trigger per-frame L2 generation for backlight
	 * control in the LL VSIF. Also injects HDR10 metadata for DV-LL. */
	if (vsvdb_ready && !use_new && (xbmc_dv_vp == 0) && is_dv_ll() &&
	    (xbmc_dv_vsvdb_source_lum_limit_num < 24)) {
		unsigned char *x = &new_dovi_setting.vsvdb_tbl[5];
		const unsigned char version = (x[0] >> 5) & 0x07;
		u16 vsvdb_min = 0;
		u16 vsvdb_max = 0;

		switch (version) {
		case 0:
			vsvdb_min = (x[14] << 4) | (x[13] >> 4);
			vsvdb_max = (x[15] << 4) | (x[13] & 0x0F);
			break;
		case 1:
			vsvdb_min = min_direct_to_pq_lut[(x[2] >> 1)];
			vsvdb_max = xbmc_max_direct_to_pq_lut[(x[1] >> 1)];
			break;
		case 2:
			vsvdb_min = 20 * (x[1] >> 3);
			vsvdb_max = 2055 + 65 * (x[2] >> 3);
			break;
		}

		if ((src_format == FORMAT_DOVI) ||
		    (src_format == FORMAT_DOVI_LL))
			xbmc_dv_md_source_max_pq =
				(md_buf[current_id][66] << 8) |
				 md_buf[current_id][67];
		else
			xbmc_dv_md_source_max_pq = vsvdb_max;

		{
			u16 calc_vsvdb_max = min_t(unsigned short,
				xbmc_dv_md_source_max_pq, vsvdb_max);
			u16 new_min = vsvdb_min;
			u16 new_max = vsvdb_max;

			if ((vsvdb_min != 0) ||
			    (vsvdb_max != calc_vsvdb_max)) {
				new_min = 0;
				new_max = calc_vsvdb_max;
				switch (version) {
				case 0:
					x[13] = ((new_min & 0x0F) << 4) |
						 (new_max & 0x0F);
					x[14] = (new_min >> 4) & 0xFF;
					x[15] = (new_max >> 4) & 0xFF;
					break;
				case 1:
				{
					u8 min_idx = 0;
					u8 max_idx;
					if ((xbmc_dv_md_source_max_pq == 3388) &&
					    (new_max > 3377))
						new_max = 3377;
					else if ((xbmc_dv_md_source_max_pq == 3696) &&
						 (new_max > 3690))
						new_max = 3690;
					max_idx = xbmc_find_closest_lut_index(
						new_max,
						xbmc_max_direct_to_pq_lut,
						128);
					x[1] = (max_idx << 1) |
					       (x[1] & 0x01);
					x[2] = (min_idx << 1) |
					       (x[2] & 0x01);
					break;
				}
				case 2:
					x[1] = (x[1] & 0x07) |
					       (((new_min / 20) & 0x1F) << 3);
					x[2] = (x[2] & 0x07) |
					       ((((new_max - 2055) / 65) &
						 0x1F) << 3);
					break;
				}
				if (xbmc_dv_hdr10_for_dv_ll &&
				    (xbmc_dv_hdr10_for_dv_ll_inject_num < 24) &&
				    (xbmc_dv_vp == 0))
					set_hdr10_data_for_dv_ll();
			}
			xbmc_dv_vsvdb_source_lum_limit_num += 1;
		}
	}

	/* check video/graphics priority on the fly */
	/* cert: some graphic test also need video pri 5223,5243,5253,5263 */
	if (dolby_vision_flags & FLAG_CERTIFICAION) {
		dolby_vision_graphics_priority = 0;
	} else {
		if (get_video_enabled())
			dolby_vision_graphics_priority = 0;
		else
			dolby_vision_graphics_priority = 1;
	}
	if (dolby_vision_graphics_priority ||
	    (dolby_vision_flags & FLAG_PRIORITY_GRAPHIC))
		pri_mode = G_PRIORITY;
	else
		pri_mode = V_PRIORITY;
	if (use_new && dst_format == FORMAT_SDR && READ_ONCE(xbmc_dv_new_sdr_gpr) &&
	    !(dolby_vision_flags & FLAG_CERTIFICAION))
		pri_mode = G_PRIORITY;

	if (dst_format == FORMAT_DOVI) {
		if ((dolby_vision_flags & FLAG_FORCE_DOVI_LL) ||
		    dolby_vision_ll_policy >= DOLBY_VISION_LL_YUV422)
			new_dovi_setting.use_ll_flag = 1;
		else
			new_dovi_setting.use_ll_flag = 0;
		if (dolby_vision_ll_policy == DOLBY_VISION_LL_RGB444 ||
		    (dolby_vision_flags & FLAG_FORCE_RGB_OUTPUT))
			new_dovi_setting.ll_rgb_desired = 1;
		else
			new_dovi_setting.ll_rgb_desired = 0;
	} else {
		new_dovi_setting.use_ll_flag = 0;
		new_dovi_setting.ll_rgb_desired = 0;
	}
	if (dst_format == FORMAT_HDR10 &&
	    (dolby_vision_flags & FLAG_DOVI2HDR10_NOMAPPING))
		new_dovi_setting.dovi2hdr10_nomapping = 1;
	else
		new_dovi_setting.dovi2hdr10_nomapping = 0;

	/* always use rgb setting; PQ graphics only when the player declares
	 * them, and never in VP mode: that path is unvalidated with PQ
	 * graphics (at tm > 3 dolby_core2_set even replaces the graphics
	 * curve with an SDR gamma one). The player keeps it off there too.
	 * PQ graphics are declared 10-bit, as avdvplus R10 does: declared
	 * 8-bit, core2 renders PQ menu colours visibly off (a lighter,
	 * greyer blue on Superman's BD-J bar, authored PQ (64,78,104)).
	 * A fresh start from the core off takes the switch; while starting
	 * up without video keep what core2 has, and take a change once
	 * graphic_pq_may_change().
	 */
	parsed_graphic_pq = (!dolby_vision_on || graphic_pq_may_change()) ?
		graphic_pq_active() : applied_graphic_pq;
	new_dovi_setting.g_bitdepth = parsed_graphic_pq ? 10 : 8;
	new_dovi_setting.g_format =
		parsed_graphic_pq ? G_HDR_RGB : G_SDR_RGB;

	new_dovi_setting.diagnostic_enable = 0;
	new_dovi_setting.diagnostic_mux_select = 0;
	new_dovi_setting.dovi_ll_enable = 0;
	if (vinfo) {
		new_dovi_setting.vout_width = vinfo->width;
		new_dovi_setting.vout_height = vinfo->height;
	} else {
		new_dovi_setting.vout_width = 0;
		new_dovi_setting.vout_height = 0;
	}
	memset(&new_dovi_setting.ext_md, 0, sizeof(struct ext_md_s));
	new_dovi_setting.video_width = w << 16;
	new_dovi_setting.video_height = h << 16;
	if (use_new && (dv_display_size >> 16) && (dv_display_size & 0xffff) &&
	    (dv_display_size >> 16) != 0xffff && (dv_display_size & 0xffff) != 0xffff) {
		new_dovi_setting.video_width = dv_display_size & 0xffff0000;
		new_dovi_setting.video_height = (dv_display_size & 0xffff) << 16;
	}

	/* VP with tm > 1: clear extension blocks and set target max for
	 * CVM bypass mode where the DV engine skips tone mapping. */
	if ((xbmc_dv_vp != 0) && (xbmc_dv_vp_tm > 1) &&
	    ((src_format == FORMAT_DOVI) || (src_format == FORMAT_DOVI_LL))) {
		new_dovi_setting.use_ll_flag = 0;
		md_buf[current_id][ETSI_META_OFFSET-1] = 0x00;
		dolby_vision_target_max[FORMAT_DOVI][FORMAT_DOVI] = 10000;
	}

	if (debug_dolby & 0x400)
		do_gettimeofday(&start);

	if (module_installed) {
		struct hdr10_parameter hdr10_param_use = hdr10_param;

		/* VS10 HDR10/HLG->SDR brightness boost: cap the declared
		 * mastering peak/CLL so the DV library tone-maps for a dimmer
		 * source. Auto caps at the content's own MaxCLL (brightness
		 * without clipping; no-op for HLG, which has no CLL). Manual:
		 * HDR10 caps down the real stream metadata, HLG has none -
		 * hdr10_param otherwise carries stale values from the last
		 * HDR10 stream - so SET the assumed peak deterministically;
		 * best-effort, the library may assume the nominal 1000-nit
		 * HLG peak and ignore it. */
		/* Legacy only: the newer library already tone-maps to the real
		 * statics (= the 5.15 curve); the cap pushes its curve past
		 * SDR white and clips the highlights. DV skips it the same way
		 * (the boost edits md_buf, never dv_new_md). */
		if (!use_new && xbmc_dv_sdr_src_max_nits && (dst_format == FORMAT_SDR) &&
		    ((src_format == FORMAT_HDR10) || (src_format == FORMAT_HLG))) {
			u32 nits = sdr_src_boost_nits(src_format == FORMAT_HLG ?
				0 : hdr10_param_use.max_content_light_level);

			if (nits) {
				u32 cap;

				if (nits > 10000)
					nits = 10000;
				cap = nits * 10000; /* 0.0001 nit units */

				if (src_format == FORMAT_HLG ||
				    hdr10_param_use.max_display_mastering_lum > cap)
					hdr10_param_use.max_display_mastering_lum = cap;
				/* manual only: also cap the content claims
				 * (in auto they are the truth already) */
				if (xbmc_dv_sdr_src_max_nits != 1) {
					if (src_format == FORMAT_HLG ||
					    hdr10_param_use.max_content_light_level > nits)
						hdr10_param_use.max_content_light_level = nits;
					if (src_format == FORMAT_HLG ||
					    hdr10_param_use.max_frame_avg_light_level > nits)
						hdr10_param_use.max_frame_avg_light_level = nits;
				}
			}
		}

		if (use_new && (dst_format == FORMAT_SDR) && (src_format == FORMAT_HDR10)) {
			u32 meas = READ_ONCE(xbmc_dv_new_hdr10_meas_peak);

			/* from the stream's own mastering peak, so it also replaces
			 * a MaxCLL peak set above */
			if (meas) {
				meas = clamp_t(u32, meas, 100, 10000) * 10000;
				hdr10_param_use.max_display_mastering_lum =
					min_t(u32, hdr10_param.max_display_mastering_lum, meas);
			}
		}

		/* before src_black0, which may zero the min set here */
		if (use_new && READ_ONCE(xbmc_dv_cb1_l1) && vf &&
		    (dst_format == FORMAT_SDR) && (src_format == FORMAT_DOVI) &&
		    !READ_ONCE(xbmc_dv_source_native)) {
			struct dv_cb1_l1 l1;
			int got = dv_cb1_get_l1(vf->pts, &l1);

			if (got) {
				int old = dv_new_set_l1(dv_new_md, dv_new_md_size,
							l1.min, l1.avg, l1.max);

				if (debug_dolby & 4)
					pr_info("DOLBY: cb1 pts %u %s l1 %u %u %u (max was %d)\n",
						vf->pts, got == 1 ? "hit" : "hold",
						l1.min, l1.avg, l1.max, old);
			} else if (debug_dolby & 4) {
				pr_info("DOLBY: cb1 pts %u static\n", vf->pts);
			}
		}

		if (use_new && xbmc_dv_new_src_black0 && (dst_format == FORMAT_SDR)) {
			if (src_format == FORMAT_HDR10)
				hdr10_param_use.min_display_mastering_lum = 0;
			else if ((src_format == FORMAT_DOVI) &&
				 !READ_ONCE(xbmc_dv_source_native)) {
				int old = dv_new_zero_l1_min(dv_new_md, dv_new_md_size);

				if (debug_dolby & 4)
					pr_info("DOLBY: src_black0 L1 min %d -> 0\n", old);
			}
		}

		if (use_new && READ_ONCE(xbmc_dv_new_static_trim) &&
		    (dst_format == FORMAT_SDR) && (src_format == FORMAT_DOVI)) {
			int trim = dv_new_add_l2_trim(dv_new_md, &dv_new_md_size);

			if (debug_dolby & 4)
				pr_info("DOLBY: static trim %s (%d), md %d\n",
					trim > 0 ? "added" : trim == 0 ? "present" : "error",
					trim, dv_new_md_size);
		}

		dv_graphics_stability_begin();
		flag = dv_run_control_path(use_new,
			                src_format, dst_format,
			                use_new ? dv_new_comp : comp_buf[current_id],
			                use_new ? dv_new_comp_size :
			                ((src_format == FORMAT_DOVI) ? total_comp_size : 0),
			                use_new ? dv_new_md : md_buf[current_id],
			                use_new ? dv_new_md_size :
			                ((src_format == FORMAT_DOVI) ? total_md_size : 0),
			                pri_mode,
			                src_bdp, dolby_vision_chroma,
		                use_new && dv_new_signal_range >= 0 ? dv_new_signal_range :
		                (use_new && dolby_vision_signal_range == SIGNAL_RANGE_SMPTE &&
		                 vf && ((vf->signal_type >> 25) & 1)) ?
		                SIGNAL_RANGE_FULL : dolby_vision_signal_range, /* bit/chroma/range */
			                graphic_min,
			                graphic_max * 10000,
			                dolby_vision_target_min,
			                dolby_vision_target_max[target_lum_src(src_format)][dst_format] * 10000,
			                (!el_flag && !mel_flag) || (dolby_vision_flags & FLAG_DISABLE_COMPOSER),
			                &hdr10_param_use,
			                &new_dovi_setting);

		dv_graphics_stability_cp(use_new, flag >= 0);
		if (flag >= 0)
			dv_gfx_probe.pending_cp = 0;
		if (flag >= 0 && dv_graphics_probe_tracing()) {
			graphics_trace_cp = ++dv_gfx_probe.cp;
			dv_gfx_probe.pending_cp = graphics_trace_cp;
			dv_gfx_probe.pending_frame = frame_count;
			dv_graphics_probe_metadata("pre", graphics_trace_cp,
				use_new, backend_epoch, flag);
		}

		// Copy original source metadata for standard DV (non-LL) output
		if (flag >= 0 && (src_format == FORMAT_DOVI) && (dst_format == FORMAT_DOVI) &&
		    !((dolby_vision_flags & FLAG_FORCE_DOVI_LL) ||
		      dolby_vision_ll_policy >= DOLBY_VISION_LL_YUV422)) {
			struct provider_active_area_req_s area = { .vf = vf };
			u8 *film;
			int film_size;
			bool display_led;
			bool live_l5 = READ_ONCE(xbmc_live_frame_l5) && vf &&
				toggle_mode != 2 && (use_new || !meta_flag_bl) &&
				!vf->discard_dv_data && !req.dv_enhance_exist &&
				xbmc_dv_profile == 8 && xbmc_dv_source_native &&
				xbmc_meta_level_5 && (xbmc_detect_active_area || live_l5_clamp_enabled()) &&
				((w == 3840 && h == 2160) ||
				 (w == 1920 && h == 1080) ||
				 (live_l5_clamp_enabled() && xbmc_detect_active_area &&
				  xbmc_force_l5_override && xbmc_l5_override_additive));

			if (live_l5)
				vf_notify_provider_by_name(dv_provider,
					VFRAME_EVENT_RECEIVER_GET_ACTIVE_AREA, &area);
			film = (u8 *)(use_new ? dv_new_md : md_buf[current_id]);
			film_size = use_new ? dv_new_md_size : total_md_size;
			display_led = is_meson_g12b_cpu() && xbmc_dv_vp == 0 &&
				pri_mode == V_PRIORITY &&
				dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL &&
				!(dolby_vision_flags & (FLAG_CERTIFICAION |
					FLAG_BYPASS_CSC | FLAG_BYPASS_CVM |
					FLAG_FORCE_RGB_OUTPUT)) &&
				reverse_dv_meta(reversed_meta_buffer,
						&new_dovi_setting.md_reg3);
			film_format = dv_lib_patch(&new_dovi_setting,
				dv_src_film(film, film_size, display_led),
				reversed_meta_buffer, use_new, display_led, flag);
			if (!source_meta_copy(film, film_size,
					&new_dovi_setting.md_reg3,
					live_l5 ? &area : NULL, film_format,
					w, h, vinfo) &&
			    film_format) {
				/* The TV would decode the film's format as IPT. */
				dv_lib_restore(&new_dovi_setting);
				film_format = dv_lib_patch(&new_dovi_setting, NULL,
					reversed_meta_buffer, use_new,
					display_led, flag);
			}
			if (live_l5 && READ_ONCE(xbmc_live_frame_l5_trace))
				trace_live_frame_l5(vf, &new_dovi_setting.md_reg3, &area);
		} else if (flag >= 0) {
			/* player-led YCC, 12 bit 4:2:2 */
			bool player_led = is_meson_g12b_cpu() && xbmc_dv_vp == 0 &&
				READ_ONCE(xbmc_dv_offset_fix) &&
				src_format == FORMAT_DOVI && dst_format == FORMAT_DOVI &&
				dolby_vision_ll_policy == DOLBY_VISION_LL_YUV422 &&
				new_dovi_setting.dovi_ll_enable &&
				!new_dovi_setting.diagnostic_enable &&
				!(dolby_vision_flags & (FLAG_CERTIFICAION |
					FLAG_BYPASS_CSC | FLAG_BYPASS_CVM |
					FLAG_FORCE_RGB_OUTPUT));

			dv_lib_patch(&new_dovi_setting, NULL, NULL, use_new,
				     player_led ? DV_LED_PLAYER : DV_LED_NONE, flag);
		}

		if (graphics_trace_cp)
			dv_graphics_probe_metadata("post", graphics_trace_cp,
				use_new, backend_epoch, flag);
	}

	if (debug_dolby & 0x400) {
		do_gettimeofday(&end);
		time_use = (end.tv_sec - start.tv_sec) * 1000000 + (end.tv_usec - start.tv_usec);
		pr_info("controlpath time: %5ld us\n", time_use);
	}

	if (flag >= 0) {
		dv_pending_new = use_new;
		/* Repeat/keep processing may reuse this provider's settings, but may
		 * never establish a new lifetime from a retained previous frame. */
		if (!vf)
			dv_backend_pending_epoch = 0;
		else if (toggle_mode == 1 || dv_backend_pending_epoch == backend_epoch)
			dv_backend_pending_epoch = backend_epoch;
		applied_graphic_pq = parsed_graphic_pq;

		stb_core_setting_update_flag |= flag;

		if ((dolby_vision_flags & FLAG_FORCE_DOVI_LL) &&
		    dst_format == FORMAT_DOVI)
			new_dovi_setting.dovi_ll_enable = 1;

		if ((dolby_vision_flags & FLAG_FORCE_RGB_OUTPUT) &&
		    dst_format == FORMAT_DOVI) {
			new_dovi_setting.dovi_ll_enable = 1;
			new_dovi_setting.diagnostic_enable = 1;
			new_dovi_setting.diagnostic_mux_select = 1;
		}

		if (debug_dolby & 2)
			pr_dolby_dbg("ll_enable=%d,diagnostic=%d,ll_policy=%d\n",
				     new_dovi_setting.dovi_ll_enable,
				     new_dovi_setting.diagnostic_enable,
				     dolby_vision_ll_policy);

		new_dovi_setting.src_format = src_format;
		new_dovi_setting.dst_format = dst_format;
		new_dovi_setting.el_flag = el_flag;
		new_dovi_setting.el_halfsize_flag = el_halfsize_flag;
		new_dovi_setting.video_width = w;
		new_dovi_setting.video_height = h;
		dovi_setting_video_flag = video_frame;

		if (debug_dolby & 1)
		{
			pr_dolby_dbg("video %d: %dx%d %d->%d (T:%d-%d), graphics %d: %dx%d %d->%d, %s\n",
				dovi_setting_video_flag,
				w == 0xffff ? 0 : w,
				h == 0xffff ? 0 : h,
				src_format, dst_format,
				dolby_vision_target_min,
				dolby_vision_target_max[target_lum_src(src_format)][dst_format],
				!is_graphics_output_off(),
				osd_graphic_width,
				osd_graphic_height,
				graphic_min,
				graphic_max * 10000,
				pri_mode == V_PRIORITY ? "vpr" : "gpr");

			pr_dolby_dbg("flag=%x, md=%d, comp=%d, frame:%d\n",
				flag, total_md_size, total_comp_size,
				frame_count);
		}

		dump_setting(&new_dovi_setting, frame_count, debug_dolby);

		el_mode = el_flag;
		mel_mode = mel_flag;

		return 0; /* setting updated */
	}

	if (flag < 0) {
		if (READ_ONCE(dv_graphics_probe) == 2)
			dv_graphics_probe_stop("cp_failed");
		if (use_new) {
			dv_new_runtime_failed = true;
			dv_retire_new();
		}

		pr_dolby_dbg("video %d:%dx%d setting %d->%d(T:%d-%d): pri_mode=%d, no_el=%d, md=%d, frame:%d\n",
			dovi_setting_video_flag,
			w == 0xffff ? 0 : w,
			h == 0xffff ? 0 : h,
			src_format, dst_format,
			dolby_vision_target_min,
			dolby_vision_target_max[target_lum_src(src_format)][dst_format],
			pri_mode,
			(!el_flag && !mel_flag),
			total_md_size, frame_count);

		new_dovi_setting.video_width = 0;
		new_dovi_setting.video_height = 0;
		pr_dolby_error("control_path(%d, %d) failed %d\n", src_format, dst_format, flag);
	
		if ((debug_dolby & 0x2000) && dump_enable && total_md_size > 0)
		{
			dump_buffer("DOLBY: control_path failed, ETSI display management metadata", 
			  md_buf[current_id], total_md_size);
		}
	}

	return -1; /* do nothing for this frame */
}
int dolby_vision_parse_metadata(struct vframe_s *vf, u8 toggle_mode,
                              bool bypass_release, bool drop_flag)
{
	int ret;
	if (atomic_cmpxchg(&dv_transaction_busy, 0, 1))
		return -EBUSY;
	ret = dv_parse_metadata_internal(vf, toggle_mode, bypass_release, drop_flag);
	atomic_set_release(&dv_transaction_busy, 0);
	return ret;
}
EXPORT_SYMBOL(dolby_vision_parse_metadata);

/*dual_layer && parse_ret_flags   =1 =>mel*/
/*dual_layer && parse_ret_flags !=1 =>fel*/
bool vf_is_fel(struct vframe_s *vf)
{
	enum vframe_signal_fmt_e fmt;
	bool fel = false;

	if (!vf)
		return false;

	fmt = get_vframe_src_fmt(vf);

	if (fmt == VFRAME_SIGNAL_FMT_DOVI) {
		if (debug_dolby & 0x1)
			pr_dolby_dbg("dual layer %d, parse ret flags %d\n",
				     vf->src_fmt.dual_layer,
				     vf->src_fmt.parse_ret_flags);
		if (vf->src_fmt.dual_layer && vf->src_fmt.parse_ret_flags != 1)
			fel = true;
	}
	return fel;
}

/* 0: no el; >0: with el */
/* 1: need wait el vf    */
/* 2: no match el found  */
/* 3: found match el     */
int dolby_vision_wait_metadata(struct vframe_s *vf)
{
	struct vframe_s *el_vf;
	int ret = 0;
	unsigned int mode = dolby_vision_mode;
	enum signal_format_enum check_format;
	const struct vinfo_s *vinfo = get_current_vinfo();
	bool vd1_on = false;

	if (single_step_enable) {
		if (dolby_vision_flags & FLAG_SINGLE_STEP)
			/* wait fake el for "step" */
			return 1;

		dolby_vision_flags |= FLAG_SINGLE_STEP;
	}

	if (dolby_vision_flags & FLAG_CERTIFICAION) {
		bool ott_mode = true;

		if (debug_dolby & 0x1000)
			pr_dolby_dbg("setting_update_count %d, crc_count %d, flag %x\n",
				setting_update_count, crc_count,
				dolby_vision_flags);
		if (setting_update_count > crc_count &&
			!(dolby_vision_flags & FLAG_DISABLE_CRC)) {
			if (ott_mode)
				return 1;
		}
	}

	if (is_dovi_dual_layer_frame(vf)) {
		el_vf = dvel_vf_peek();
		while (el_vf) {
			if (debug_dolby & 2)
				pr_dolby_dbg("=== peek bl(%p-%lld) with el(%p-%lld) ===\n",
					     vf, vf->pts_us64,
					     el_vf, el_vf->pts_us64);
			if (el_vf->pts_us64 == vf->pts_us64 ||
			    !(dolby_vision_flags & FLAG_CHECK_ES_PTS)) {
				/* found el — reset EOS-stall state */
				el_absent_frames = 0;
				el_track_ended = false;
				ret = 3;
				break;
			} else if (el_vf->pts_us64 < vf->pts_us64) {
				if (debug_dolby & 2)
					pr_dolby_dbg("bl(%p-%lld) => skip el pts(%p-%lld)\n",
						     vf, vf->pts_us64,
						     el_vf, el_vf->pts_us64);
				el_vf = dvel_vf_get();
				dvel_vf_put(el_vf);
				vf_notify_provider
					(DVEL_RECV_NAME,
					 VFRAME_EVENT_RECEIVER_PUT, NULL);
				if (debug_dolby & 2)
					pr_dolby_dbg("=== get & put el(%p-%lld) ===\n",
						     el_vf, el_vf->pts_us64);

				/* skip old el and peek new */
				el_vf = dvel_vf_peek();
			} else {
				/* no el found */
				ret = 2;
				break;
			}
		}
		/* EL queue is empty for this BL frame */
		if (!el_vf) {
			/* Fast path: EL track already confirmed exhausted —
			 * proceed immediately without any per-frame stall so
			 * the remaining BL-only frames play at full speed. */
			if (el_track_ended) {
				return 2;
			}

			/* Per-frame stall: count vsync cycles waiting for EL
			 * on this specific BL PTS.  A new pts resets the
			 * counter (new frame, fresh chance for EL to arrive).
			 * After EL_STALL_MAX_WAIT cycles declare this frame
			 * timed out and count it as an absent EL frame. */
			if (vf->pts_us64 != el_stall_pts_us64) {
				el_stall_pts_us64 = vf->pts_us64;
				el_stall_count = 0;
			}
			if (++el_stall_count <= EL_STALL_MAX_WAIT) {
				if (debug_dolby & 2)
					pr_dolby_dbg("=== bl wait el(%p-%lld) count %d ===\n",
						     vf, vf->pts_us64,
						     el_stall_count);
				ret = 1;
			} else {
				/* This BL frame timed out waiting for EL.
				 * If enough distinct frames have timed out,
				 * lock in the fast path for all future frames. */
				el_stall_count = 0;
				el_absent_frames++;
				if (el_absent_frames >= EL_ABSENT_THRESHOLD) {
					pr_info("amdolby_vision: EL track ended (FEL EOS), switching to BL-only display\n");
					el_track_ended = true;
				} else {
					pr_dolby_dbg("=== bl(%p-%lld) el stall timeout (%d/%d) ===\n",
						     vf, vf->pts_us64,
						     el_absent_frames, EL_ABSENT_THRESHOLD);
				}
				return 2;
			}
		}
	}
	if (ret == 1)
		return ret;

	if (!dolby_vision_wait_init && !dolby_vision_core1_on) {
		ret = is_dovi_frame(vf);
		if (ret) {
			check_format = FORMAT_DOVI;
			ret = 0;
		} else if (is_hdr10_frame(vf)) {
			check_format = FORMAT_HDR10;
		} else if (is_hlg_frame(vf)) {
			check_format = FORMAT_HLG;
		} else if (is_hdr10plus_frame(vf)) {
			check_format = FORMAT_HDR10PLUS;
		} else if (is_mvc_frame(vf)) {
			check_format = FORMAT_MVC;
		} else if (is_cuva_frame(vf)) {
			check_format = FORMAT_CUVA;
		} else {
			check_format = FORMAT_SDR;
		}

		if (vf)
			update_src_format(check_format, vf);

		if (dolby_vision_policy_process(&mode, check_format, vf)) {
			if (mode != DOLBY_VISION_OUTPUT_MODE_BYPASS &&
			    dolby_vision_mode ==
			    DOLBY_VISION_OUTPUT_MODE_BYPASS) {
				dolby_vision_wait_init = true;
				dolby_vision_target_mode = mode;
				dolby_vision_wait_on = true;

				/*dv off->on, delay vframe*/
				if (dolby_vision_policy ==
				    DOLBY_VISION_FOLLOW_SOURCE &&
				    dolby_vision_mode ==
				    DOLBY_VISION_OUTPUT_MODE_BYPASS &&
				    mode ==
				    DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL &&
				    dolby_vision_wait_delay > 0 &&
				    !vf_is_fel(vf)) {
					dolby_vision_wait_count =
					dolby_vision_wait_delay;
				} else {
					dolby_vision_wait_count = 0;
				}

				pr_dolby_dbg("%s dolby_vision_need_wait src=%d mode=%d\n",
					__func__, check_format, mode);
			}
		}
		/*chip after g12 not used bit VPP_MISC 9:11*/
		if (is_meson_gxm() || is_meson_txlx() || is_meson_g12()) {
			if (READ_VPP_DV_REG(VPP_MISC) & (1 << 10))
				vd1_on = true;
		} else if (is_meson_tm2() || is_meson_sc2()) {
			if (READ_VPP_DV_REG(VD1_BLEND_SRC_CTRL) & (1 << 0))
				vd1_on = true;
		}
		/* don't use run mode when sdr -> dv and vd1 not disable */
		if (dolby_vision_wait_init && vd1_on)
			dolby_vision_on_count =
				dolby_vision_run_mode_delay + 1;
	}

	if (dolby_vision_wait_init && dolby_vision_wait_count > 0) {
		if (debug_dolby & 8)
			pr_dolby_dbg("delay wait %d\n",
				dolby_vision_wait_count);

		if (!get_disable_video_flag(VD1_PATH)) {
			/*update only after app enable video display,*/
			/* to distinguish play start and netflix exit*/
			send_hdmi_pkt_ahead(FORMAT_DOVI, vinfo);
			dolby_vision_wait_count--;
		} else {
			/*exit netflix, still process vf after video disable,*/
			/*wait init will be on, need reset wait init */
			dolby_vision_wait_init = false;
			dolby_vision_wait_count = 0;
			if (debug_dolby & 8)
				pr_dolby_dbg("clear dolby_vision_wait_on\n");
		}
		ret = 1;
	} else if (dolby_vision_core1_on &&
		(dolby_vision_on_count <=
		dolby_vision_run_mode_delay))
		ret = 1;

	if (debug_dolby & 8)
		pr_dolby_dbg("dv wait return %d\n", ret);

	return ret;
}

int dolby_vision_update_metadata(struct vframe_s *vf, bool drop_flag)
{
	int ret = -1;

	if (!dolby_vision_enable)
		return -1;

	/*clear dv_vf when render first frame */
	if (vf && vf->omx_index == 0)
		dolby_vision_clear_buf();

	if (vf && dolby_vision_vf_check(vf)) {
		ret = dolby_vision_parse_metadata(vf, 1, false, drop_flag);
		frame_count++;
	}

	return ret;
}
EXPORT_SYMBOL(dolby_vision_update_metadata);

/* to re-init the src format after video off -> on case */
int dolby_vision_update_src_format(struct vframe_s *vf, u8 toggle_mode)
{
	unsigned int mode = dolby_vision_mode;
	enum signal_format_enum check_format;

	if (!dolby_vision_enable || !vf)
		return -1;

	/* src_format is valid, need not re-init */
	if (dolby_vision_src_format != 0)
		return 0;

	/* vf is not in the dv queue, new frame case */
	if (dolby_vision_vf_check(vf))
		return 0;

	if (is_dovi_frame(vf)) {
		check_format = FORMAT_DOVI;
	} else if (is_hdr10_frame(vf)) {
		check_format = FORMAT_HDR10;
	} else if (is_hlg_frame(vf)) {
		check_format = FORMAT_HLG;
	} else if (is_hdr10plus_frame(vf)) {
		check_format = FORMAT_HDR10PLUS;
	} else if (is_mvc_frame(vf)) {
		check_format = FORMAT_MVC;
	} else if (is_cuva_frame(vf)) {
		check_format = FORMAT_CUVA;
	} else {
		check_format = FORMAT_SDR;
	}

	update_src_format(check_format, vf);

	if (!dolby_vision_wait_init &&
	    !dolby_vision_core1_on &&
	    dolby_vision_src_format != 0)
	{
		if (dolby_vision_policy_process(&mode, check_format, vf))
		{
			if (mode != DOLBY_VISION_OUTPUT_MODE_BYPASS &&
			    dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_BYPASS)
			{
				dolby_vision_wait_init = true;
				dolby_vision_target_mode = mode;
				dolby_vision_wait_on = true;
				pr_dolby_dbg("%s dolby_vision_need_wait src=%d mode=%d\n",
				             __func__, check_format, mode);
			}
		}
		/* don't use run mode when sdr -> dv and vd1 not disable */
		if (dolby_vision_wait_init &&
		    (READ_VPP_DV_REG(VPP_MISC) & (1 << 10)))
			dolby_vision_on_count = dolby_vision_run_mode_delay + 1;
	}
	pr_dolby_dbg("%s done vf:%p, src=%d, toggle mode:%d\n",
	             __func__, vf, dolby_vision_src_format, toggle_mode);

	return 1;
}
EXPORT_SYMBOL(dolby_vision_update_src_format);

static void update_dolby_vision_status(enum signal_format_enum src_format)
{
	if ((src_format == FORMAT_DOVI || src_format == FORMAT_DOVI_LL) && dolby_vision_status != DV_PROCESS) {
		pr_dolby_dbg("Dolby Vision mode changed to DV_PROCESS %d\n", src_format);
		dolby_vision_status = DV_PROCESS;
	} else if (src_format == FORMAT_HDR10 && dolby_vision_status != HDR_PROCESS) {
		pr_dolby_dbg("Dolby Vision mode changed to HDR_PROCESS %d\n", src_format);
		dolby_vision_status = HDR_PROCESS;
	} else if (src_format == FORMAT_SDR && dolby_vision_status != SDR_PROCESS) {
		pr_dolby_dbg("Dolby Vision mode changed to SDR_PROCESS %d\n", src_format);
		dolby_vision_status = SDR_PROCESS;
	}
}

static u8 last_pps_state;
static void bypass_pps_path(u8 pps_state)
{
	if (is_meson_txlx_package_962E()) {
		if (pps_state == 2) {
			VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 0, 1);
			VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x08000800);
		} else if (pps_state == 1) {
			VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 0, 1);
			VSYNC_WR_DV_REG(VPP_DAT_CONV_PARA0, 0x20002000);
		}
	}
	if (pps_state && last_pps_state != pps_state) {
		pr_dolby_dbg("pps_state %d => %d\n", last_pps_state, pps_state);
		last_pps_state = pps_state;
	}
}

/* toggle mode: 0: not toggle; 1: toggle frame; 2: use keep frame */
/* pps_state 0: no change, 1: pps enable, 2: pps disable */
static int dv_process_internal(struct vframe_s *vf,
			 u32 display_size,
			 u8 toggle_mode, u8 pps_state)
{
	u32 h_size = (display_size >> 16) & 0xffff;
	u32 v_size = display_size & 0xffff;
	const struct vinfo_s *vinfo = get_current_vinfo();
	bool reset_flag = false;
	static int sdr_delay;
	bool fake_sdr_bypass = false;
	unsigned int mode = dolby_vision_mode;
	static bool video_turn_off = true;
	static bool video_on[VD_PATH_MAX];
	int video_status = 0;
	int graphic_status = 0;
	int policy_changed = 0;
	int l5_gate_changed = 0;
	int sink_changed = 0;
	int format_changed = 0;
	u8 core_mask = 0x7;
	struct vout_device_s *p_vout = NULL;

	if (!is_meson_box() && !is_meson_txlx() && !is_meson_tm2())
		return -1;

	if (dolby_vision_flags & FLAG_CERTIFICAION) {
		if (vf) {
			h_size = (vf->type & VIDTYPE_COMPRESS) ? vf->compWidth : vf->width;
			v_size = (vf->type & VIDTYPE_COMPRESS) ? vf->compHeight : vf->height;
		} else {
			h_size = 0;
			v_size = 0;
		}
		dolby_vision_on_count = 1 + dolby_vision_run_mode_delay;
	}

	if (dolby_vision_flags & FLAG_TOGGLE_FRAME)	{
		h_size = (display_size >> 16) & 0xffff;
		v_size = display_size & 0xffff;

		/* stb control path case */
		if (new_dovi_setting.video_width & 0xffff &&
			new_dovi_setting.video_height & 0xffff) {
			if (new_dovi_setting.video_width != h_size ||
				new_dovi_setting.video_height != v_size) {
				if (debug_dolby & 8)
					pr_dolby_dbg
				("stb update disp size %d %d->%d %d\n",
						new_dovi_setting.video_width,
						new_dovi_setting.video_height,
						h_size, v_size);
			}
			if (h_size && v_size) {
				new_dovi_setting.video_width = h_size;
				new_dovi_setting.video_height = v_size;
			} else {
				new_dovi_setting.video_width = 0xffff;
				new_dovi_setting.video_height = 0xffff;
			}
		} else if (core1_disp_hsize != h_size ||
			core1_disp_vsize != v_size) {
			if (debug_dolby & 8)
				pr_dolby_dbg(
					"stb update display size %d %d->%d %d\n",
					core1_disp_hsize,
					core1_disp_vsize,
					h_size, v_size);
			if (h_size && v_size) {
				new_dovi_setting.video_width = h_size;
				new_dovi_setting.video_height = v_size;
			} else {
				new_dovi_setting.video_width = 0xffff;
				new_dovi_setting.video_height = 0xffff;
			}
		}

		if ((!vf || toggle_mode != 1) && !sdr_delay) {
			/* log to monitor if has dv toggles not needed */
			/* !sdr_delay: except in transition from DV to SDR */
			pr_dolby_dbg("NULL/RPT frame %p, hdr module %s, video %s\n",
				     vf,
				     get_hdr_module_status(VD1_PATH)
				     == HDR_MODULE_ON ? "on" : "off",
				     get_video_enabled() ? "on" : "off");
		}
	}

	if (debug_dolby & 0x1000)
		pr_dolby_dbg("setting_update_count %d, crc_count %d\n", setting_update_count, crc_count);

	if ((dolby_vision_flags & FLAG_CERTIFICAION) &&
		!(dolby_vision_flags & FLAG_DISABLE_CRC) &&
	    setting_update_count > crc_count &&
	    is_dolby_vision_on()) {
		s32 delay_count =
			(dolby_vision_flags >>
			FLAG_FRAME_DELAY_SHIFT)
			& FLAG_FRAME_DELAY_MASK;
		bool ott_mode = true;

		if ((is_meson_txlx_stbmode() ||
			is_meson_tm2_stbmode() ||
			is_meson_box()) &&
			setting_update_count == 1 &&
			crc_read_delay == 1) {
			/* work around to enable crc for frame 0 */
			VSYNC_WR_DV_REG(DOLBY_CORE3_CRC_CTRL, 1);
			crc_read_delay++;
		} else {
			crc_read_delay++;
			if (debug_dolby & 0x1000)
				pr_dolby_dbg("crc_read_delay %d, delay_count %d\n",
					crc_read_delay, delay_count);
			if (crc_read_delay > delay_count) {
				if (ott_mode) {
					tv_dolby_vision_insert_crc
					((crc_count == 0) ? true : false);
					crc_read_delay = 0;
				}
			}
		}
	}

	video_status = is_video_turn_on(video_on, VD1_PATH);
	if (video_status == -1) {
		video_turn_off = true;
		pr_dolby_dbg("VD1 video off, video_status -1\n");
	} else if (video_status == 1) {
		pr_dolby_dbg("VD1 video on, video_status 1\n");
		video_turn_off = false;
	}

	if (dolby_vision_mode != dolby_vision_target_mode)
		format_changed = 1;

	graphic_status = is_graphic_changed();
	/* A retained frame outlives its decoder metadata during teardown.
	 * Let the video-off path retire it without requesting a graphics CP.
	 */
	if (!video_turn_off && dv_graphics_stability_changed())
		graphic_status |= 2;

	/* monitor policy changes */
	policy_changed = is_policy_changed();
	l5_gate_changed = is_l5_gate_changed();
	if (policy_changed || format_changed || (graphic_status & 2) || osd_update ||
	    l5_gate_changed) {
		dolby_vision_set_toggle_flag(1);
		if (osd_update) osd_update = false;
	}

	if (!is_dolby_vision_on()) dolby_vision_flags &= ~FLAG_FORCE_HDMI_PKT;

	sink_changed = (is_sink_cap_changed(vinfo,
		&current_hdr_cap, &current_sink_available) & 2) ? 1 : 0;

	if (sink_changed || policy_changed || format_changed ||
	    (video_status == 1 && !(dolby_vision_flags & FLAG_CERTIFICAION)) ||
	    (graphic_status & 2) || l5_gate_changed ||
	    (dolby_vision_flags & FLAG_FORCE_HDMI_PKT)) {
		if (debug_dolby & 1)
			pr_dolby_dbg("sink %s,cap 0x%x,video %s,osd %s,vf %p,toggle %d\n",
				     current_sink_available ? "on" : "off",
				     current_hdr_cap,
				     video_turn_off ? "off" : "on",
				     is_graphics_output_off() ? "off" : "on",
				     vf, toggle_mode);
		/* do not toggle a new el vf */
		if (toggle_mode == 1)
			toggle_mode = 0;
		if (vf &&
		    !dv_parse_metadata_internal
			(vf, toggle_mode, false, false)) {
			h_size = (display_size >> 16) & 0xffff;
			v_size = display_size & 0xffff;
			
			new_dovi_setting.video_width = h_size;
			new_dovi_setting.video_height = v_size;

			dolby_vision_set_toggle_flag(1);
		}
	}

	if (debug_dolby & 8)
		pr_dolby_dbg("vf %p, turn_off %d, video_status %d, toggle %d, flag %x\n",
			vf, video_turn_off, video_status,
			toggle_mode, dolby_vision_flags);

	if ((!vf && video_turn_off) || (video_status == -1)) {

		if (dolby_vision_policy_process(&mode, FORMAT_SDR, vf)) {
			pr_dolby_dbg("Fake SDR, mode->%d\n", mode);
			if (dolby_vision_policy == DOLBY_VISION_FOLLOW_SOURCE &&
			    mode == DOLBY_VISION_OUTPUT_MODE_BYPASS) {
				dolby_vision_target_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
				dolby_vision_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
				/* A clear acknowledges completion to userspace. Keep
				 * the request pending until the bypass path has sent
				 * SDR signaling and disabled the cores below.
				 */
				fake_sdr_bypass = true;
				dolby_vision_set_toggle_flag(1);
				dolby_vision_wait_on = false;
				dolby_vision_wait_init = false;
			} else {
				dolby_vision_set_toggle_flag(1);
			}
		}

		/* Preserve the metadata admission formerly implied by the
		 * fake-SDR flag clear, without publishing an early receipt.
		 */
		if ((!fake_sdr_bypass &&
		     (dolby_vision_flags & FLAG_TOGGLE_FRAME)) ||
		    ((video_status == -1) && dolby_vision_core1_on)) {
			pr_dolby_dbg("update when video off\n");
			dv_parse_metadata_internal(NULL, 1, false, false);
			dolby_vision_set_toggle_flag(1);
		}
		if (!vf && video_turn_off &&
			!dolby_vision_core1_on &&
			dolby_vision_src_format != 0) {
			pr_dolby_dbg("update src_fmt when video off\n");
			dolby_vision_src_format = 0;
		}
	}

	if (dolby_vision_mode == DOLBY_VISION_OUTPUT_MODE_BYPASS) {
		
		if (vinfo && vinfo->vout_device &&
			!vinfo->vout_device->dv_info &&
			vsync_count < FLAG_VSYNC_CNT) {
			vsync_count++;
			return 0;
		}

		if (dolby_vision_status != BYPASS_PROCESS) {
			if (vinfo) {
				if (vf && is_hdr10plus_frame(vf)) { // disable dolby immediately
					pr_dolby_dbg("Dolby bypass: HDR10+: Switched to SDR first\n");
					send_hdmi_pkt(FORMAT_HDR10PLUS, FORMAT_SDR, vinfo, vf);
					enable_dolby_vision(0);
				} else if (vf && is_hlg_frame(vf)) { // disable dolby immediately
					pr_dolby_dbg("Dolby bypass: HLG: Switched to SDR first\n");
					send_hdmi_pkt(FORMAT_HLG, FORMAT_SDR, vinfo, vf);
					enable_dolby_vision(0);
				} else if (vf && is_cuva_frame(vf)) { // disable dolby immediately
					pr_dolby_dbg("Dolby bypass: cuva: Switched to SDR first\n");
					send_hdmi_pkt(FORMAT_CUVA, FORMAT_SDR, vinfo, vf);
					enable_dolby_vision(0);
				} else if (last_dst_format != FORMAT_DOVI) { // disable dolby immediately: non-dovi always hdr to adaptive
					pr_dolby_dbg("Dolby bypass: Switched %d to SDR\n", last_dst_format);
					send_hdmi_pkt(dolby_vision_src_format, FORMAT_SDR, vinfo, vf);
					enable_dolby_vision(0);
				} else {
					// disable dolby after sdr delay:
					// dovi always hdr to adaptive or dovi
					// playback exit in adaptive mode on a dovi tv
					if (sdr_delay == 0) {
						pr_dolby_dbg("Dolby bypass: Start - Switched to SDR\n");
						dolby_vision_set_toggle_flag(1);
					}
					if ((get_video_mute() == VIDEO_MUTE_ON_DV && !(dolby_vision_flags & FLAG_MUTE)) ||
					    (get_video_mute() == VIDEO_MUTE_OFF && dolby_vision_flags & FLAG_MUTE))
						apply_stb_core_settings(
							dovi_setting_video_flag,
							dolby_vision_mask & 0x4, /* core 3 only */
							0,
							(dovi_setting.video_width << 16) | dovi_setting.video_height,
							pps_state);
					
					send_hdmi_pkt(dolby_vision_src_format, FORMAT_SDR, vinfo, vf);

					if (sdr_delay >= MAX_TRANSITION_DELAY) {
						pr_dolby_dbg("Dolby bypass: Done - Switched to SDR\n");
						enable_dolby_vision(0);
						sdr_delay = 0;
					} else {
						sdr_delay++;
					}
				}
			} else {
				enable_dolby_vision(0);
			}
		}
		if (sdr_delay == 0)
			dolby_vision_flags &= ~FLAG_TOGGLE_FRAME;
		return 0;
	} else if (sdr_delay != 0) {
		/* in case mode change to a mode requiring dolby block */
		sdr_delay = 0;
	}

	if ((dolby_vision_flags & FLAG_CERTIFICAION) ||
	    (dolby_vision_flags & FLAG_BYPASS_VPP))
		video_effect_bypass(1);

	if (!p_funcs_stb) {
		dolby_vision_flags &= ~FLAG_TOGGLE_FRAME;
		new_dovi_setting.video_width = 0;
		new_dovi_setting.video_height = 0;
		return 0;
	}

	if (dolby_vision_core1_on &&
	    dolby_vision_core1_on_cnt < DV_CORE1_RECONFIG_CNT &&
	    !(dolby_vision_flags & FLAG_TOGGLE_FRAME)) {
		
		dolby_vision_set_toggle_flag(1);

		if (!(dolby_vision_flags & FLAG_CERTIFICAION))
			pr_dolby_dbg("Need update core1 setting first %d times\n", dolby_vision_core1_on_cnt);
	}

	if (dolby_vision_on && !dolby_vision_core1_on &&
	    dolby_vision_core2_on_cnt &&
	    dolby_vision_core2_on_cnt < DV_CORE2_RECONFIG_CNT &&
	    !(dolby_vision_flags & FLAG_TOGGLE_FRAME) &&
	    !(dolby_vision_flags & FLAG_CERTIFICAION)) 
	{
		force_set_lut = true;
		dolby_vision_set_toggle_flag(1);

		if (debug_dolby & 2)
			pr_dolby_dbg("Need update core2 first %d times\n", dolby_vision_core2_on_cnt);
	}

	if (dolby_vision_flags & FLAG_TOGGLE_FRAME)
	{
		if (!(dolby_vision_flags & FLAG_CERTIFICAION))
			reset_flag =
				(dolby_vision_reset & 1) &&
				(!dolby_vision_core1_on) &&
				(dolby_vision_on_count == 0);

		if (((new_dovi_setting.video_width & 0xffff) &&
			(new_dovi_setting.video_height & 0xffff)) ||
			force_set_lut) {

			if (new_dovi_setting.video_width == 0xffff) new_dovi_setting.video_width = 0;
			if (new_dovi_setting.video_height == 0xffff) new_dovi_setting.video_height = 0;

			apply_stb_core_settings(
				dovi_setting_video_flag,
				dolby_vision_mask & core_mask,
				reset_flag,
				(new_dovi_setting.video_width << 16) | new_dovi_setting.video_height,
				pps_state);

			memcpy(&dovi_setting, &new_dovi_setting, sizeof(dovi_setting));

			if (core1_disp_hsize != dovi_setting.video_width ||
				core1_disp_vsize != dovi_setting.video_height)
				if (core1_disp_hsize && core1_disp_vsize)
					pr_dolby_dbg("frame size %d %d->%d %d\n",
						core1_disp_hsize,
						core1_disp_vsize,
						dovi_setting.video_width,
						dovi_setting.video_height);

			new_dovi_setting.video_width = new_dovi_setting.video_height = 0;

			if (!dovi_setting.video_width || !dovi_setting.video_height)
				dovi_setting_video_flag = false;

			if (dovi_setting_video_flag && dolby_vision_on_count == 0)
				pr_dolby_dbg("first frame reset %d\n", reset_flag);

			/* clr hdr+ pkt when enable dv */
			if (!dolby_vision_on && vinfo && vinfo->vout_device) {
				p_vout = vinfo->vout_device;
				if (p_vout->fresh_tx_hdr10plus_pkt)
					p_vout->fresh_tx_hdr10plus_pkt(0, NULL);
			}

			enable_dolby_vision(1);
			bypass_pps_path(pps_state);
			core1_disp_hsize = dovi_setting.video_width;
			core1_disp_vsize = dovi_setting.video_height;

			/* send HDMI packet according to dst_format */
			if (vinfo) send_hdmi_pkt(dovi_setting.src_format, dovi_setting.dst_format, vinfo, vf);

			update_dolby_vision_status(dovi_setting.src_format);

		} else {

			if ((get_video_mute() == VIDEO_MUTE_ON_DV && !(dolby_vision_flags & FLAG_MUTE)) ||
			    (get_video_mute() == VIDEO_MUTE_OFF && dolby_vision_flags & FLAG_MUTE) ||
			    last_dolby_vision_ll_policy != dolby_vision_ll_policy)
				
				apply_stb_core_settings(dovi_setting_video_flag,
					dolby_vision_mask & 0x4, /* core 3 only */
					reset_flag,
					(dovi_setting.video_width << 16) | dovi_setting.video_height,
					pps_state);

			/* force send hdmi pkt */
			if (dolby_vision_flags & FLAG_FORCE_HDMI_PKT) {
				if (vinfo)
					send_hdmi_pkt(dovi_setting.src_format, dovi_setting.dst_format, vinfo, vf);
			}
		}

		dolby_vision_flags &= ~FLAG_TOGGLE_FRAME;

	} else if (dolby_vision_core1_on && !(dolby_vision_flags & FLAG_CERTIFICAION)) {

		bool reset_flag =
			(dolby_vision_reset & 2) &&
			(dolby_vision_on_count <= (dolby_vision_reset_delay >> 8)) &&
			(dolby_vision_on_count >= (dolby_vision_reset_delay & 0xff));

		if (is_meson_txlx_stbmode()) {

			if (dolby_vision_on_count <= dolby_vision_run_mode_delay) {

				apply_stb_core_settings(
					dovi_setting_video_flag,
					dolby_vision_mask & 0x1, /* core 1 only */
					reset_flag,
					(h_size << 16) | v_size,
					pps_state);

				bypass_pps_path(pps_state);
				core1_disp_hsize = h_size;
				core1_disp_vsize = v_size;

				if (dolby_vision_on_count <= dolby_vision_run_mode_delay)
					pr_dolby_dbg("fake frame %d reset %d\n", dolby_vision_on_count, reset_flag);
			}

		} else if (is_meson_box() || is_meson_tm2_stbmode()) {

			if ((dolby_vision_on_count <= dolby_vision_run_mode_delay)) 
			{

				apply_stb_core_settings(
					true, /* always enable */
					dolby_vision_mask & 0x1, /* core 1 only */
					reset_flag,
					(core1_disp_hsize << 16) | core1_disp_vsize,
					pps_state);
		
				if (dolby_vision_on_count < dolby_vision_run_mode_delay)
					pr_dolby_dbg("fake frame (%d %d) %d reset %d\n",
						     core1_disp_hsize,
						     core1_disp_vsize,
						     dolby_vision_on_count,
						     reset_flag);
			}
		}
	}

	if (dolby_vision_core1_on) {
		if (dolby_vision_on_count <= dolby_vision_run_mode_delay + 1) dolby_vision_on_count++;
	} else {
		dolby_vision_on_count = 0;
	}

	return 0;
}
int dolby_vision_process(struct vframe_s *vf, u32 display_size,
                         u8 toggle_mode, u8 pps_state)
{
	int ret;
	if (atomic_cmpxchg(&dv_transaction_busy, 0, 1))
		return -EBUSY;
	dv_display_size = display_size;
	ret = dv_process_internal(vf, display_size, toggle_mode, pps_state);
	atomic_set_release(&dv_transaction_busy, 0);
	return ret;
}
EXPORT_SYMBOL(dolby_vision_process);

/* when dolby on in uboot, other module cannot get dolby status
 * in time through dolby_vision_on due to dolby_vision_on
 * is set in register_dv_functions
 * Add dolby_vision_on_in_uboot condition for this case.
 */
bool is_dolby_vision_on(void)
{
	return dolby_vision_on ||
		dolby_vision_wait_on ||
		dolby_vision_on_in_uboot;
}
EXPORT_SYMBOL(is_dolby_vision_on);

bool is_dolby_vision_video_on(void)
{
	return dolby_vision_core1_on;
}
EXPORT_SYMBOL(is_dolby_vision_video_on);

bool for_dolby_vision_certification(void)
{
	return is_dolby_vision_on() &&
		dolby_vision_flags & FLAG_CERTIFICAION;
}
EXPORT_SYMBOL(for_dolby_vision_certification);

bool for_dolby_vision_video_effect(void)
{
	return is_dolby_vision_on() &&
		dolby_vision_flags & FLAG_BYPASS_VPP;
}
EXPORT_SYMBOL(for_dolby_vision_video_effect);

void dolby_vision_set_toggle_flag(int flag)
{
	if (flag) {
		dolby_vision_flags |= FLAG_TOGGLE_FRAME;
		if (flag & 2)
			dolby_vision_flags |= FLAG_FORCE_HDMI_PKT;
	} else {
		dolby_vision_flags &= ~FLAG_TOGGLE_FRAME;
	}
}
EXPORT_SYMBOL(dolby_vision_set_toggle_flag);

void set_dolby_vision_mode(int mode)
{
	if ((is_meson_box() || is_meson_txlx() || is_meson_tm2())
		&& dolby_vision_enable
		&& (dolby_vision_request_mode == 0xff)) {
		if (dolby_vision_policy_process(
			&mode, get_cur_src_format(), NULL)) {
			dolby_vision_set_toggle_flag(1);
			if (mode != DOLBY_VISION_OUTPUT_MODE_BYPASS &&
			    dolby_vision_mode ==
			    DOLBY_VISION_OUTPUT_MODE_BYPASS)
				dolby_vision_wait_on = true;
			pr_info("DOVI output change from %d to %d\n",
				dolby_vision_mode, mode);
			dolby_vision_target_mode = mode;
			dolby_vision_mode = mode;
		}
	}
}
EXPORT_SYMBOL(set_dolby_vision_mode);

int get_dolby_vision_mode(void)
{
	return dolby_vision_mode;
}
EXPORT_SYMBOL(get_dolby_vision_mode);

int get_dolby_vision_target_mode(void)
{
	return dolby_vision_target_mode;
}
EXPORT_SYMBOL(get_dolby_vision_target_mode);

bool is_dolby_vision_enable(void)
{
	return dolby_vision_enable;
}
EXPORT_SYMBOL(is_dolby_vision_enable);

bool is_dolby_vision_stb_mode(void)
{
	return is_meson_txlx_stbmode() || is_meson_tm2_stbmode() || is_meson_box();
}
EXPORT_SYMBOL(is_dolby_vision_stb_mode);

bool is_dolby_vision_el_disable(void)
{
	return dolby_vision_el_disable;
}
EXPORT_SYMBOL(is_dolby_vision_el_disable);

void set_dolby_vision_policy(int policy)
{
	dolby_vision_policy = policy;
}
EXPORT_SYMBOL(set_dolby_vision_policy);

int get_dolby_vision_policy(void)
{
	return dolby_vision_policy;
}
EXPORT_SYMBOL(get_dolby_vision_policy);

/* bit 0 for HDR10: 1=by dv, 0-by vpp */
/* bit 1 for HLG: 1=by dv, 0-by vpp */
int get_dolby_vision_hdr_policy(void)
{
	int ret = 0;

	if (!is_dolby_vision_enable())
		return 0;
	if (dolby_vision_policy == DOLBY_VISION_FOLLOW_SOURCE) {
		/* policy == FOLLOW_SRC, check hdr/hlg policy */
		ret |= (dolby_vision_hdr10_policy & HDR_BY_DV_F_SRC) ? 1 : 0;
		ret |= (dolby_vision_hdr10_policy & HLG_BY_DV_F_SRC) ? 2 : 0;
		ret |= (dolby_vision_hdr10_policy & SDR_BY_DV_F_SRC) ? 0x40 : 0;
	} else if (dolby_vision_policy == DOLBY_VISION_FOLLOW_SINK) {
		/* policy == FOLLOW_SINK, check hdr/hlg policy */
		ret |= (dolby_vision_hdr10_policy & HDR_BY_DV_F_SINK) ? 1 : 0;
		ret |= (dolby_vision_hdr10_policy & HLG_BY_DV_F_SINK) ? 2 : 0;
		ret |= (dolby_vision_hdr10_policy & SDR_BY_DV_F_SINK) ? 0x20 : 0;
	} else {
		/* policy == FORCE, check hdr/hlg policy */
		ret |= (dolby_vision_hdr10_policy & HDR_BY_DV_F_SRC) ? 1 : 0;
		ret |= (dolby_vision_hdr10_policy & HLG_BY_DV_F_SRC) ? 2 : 0;
		ret |= (dolby_vision_hdr10_policy & HDR_BY_DV_F_SINK) ? 1 : 0;
		ret |= (dolby_vision_hdr10_policy & HLG_BY_DV_F_SINK) ? 2 : 0;
		ret |= (dolby_vision_hdr10_policy & SDR_BY_DV_F_SINK) ? 0x20 : 0;
		ret |= (dolby_vision_hdr10_policy & SDR_BY_DV_F_SRC) ? 0x40 : 0;
	}
	return ret;
}
EXPORT_SYMBOL(get_dolby_vision_hdr_policy);

static void parse_param_amdolby_vision(char *buf_orig, char **parm)
{
	char *ps, *token;
	unsigned int n = 0;
	char delim1[3] = " ";
	char delim2[2] = "\n";

	ps = buf_orig;
	strcat(delim1, delim2);
	while (1) {
		token = strsep(&ps, delim1);
		if (!token)
			break;
		if (*token == '\0')
			continue;
		parm[n++] = token;
		if (n >= MAX_PARAM)
			break;
	}
}

bool chip_support_dv(void)
{
	if (is_meson_txlx() || is_meson_gxm() ||
	    is_meson_g12() || is_meson_tm2() ||
	    is_meson_sc2())
		return true;
	else
		return false;
}

int register_dv_functions(const struct dolby_vision_func_s *func)
{
	int ret = -1;
	unsigned int reg_clk;
	unsigned int reg_value;
	const struct vinfo_s *vinfo = get_current_vinfo();
	unsigned int ko_info_len = 0;
	unsigned long flags;
	if (!dv_funcs_valid(func))
		return -EINVAL;

	if (dolby_vision_probe_ok == 0) {
		pr_info("error:(%s) dv probe fail cannot register\n", __func__);
		return -ENOMEM;
	}

	dv_wait_transaction();
	/*when dv ko load into kernel, this flag will be disabled
	 *otherwise it will effect hdr module
	 */
	if (dolby_vision_on_in_uboot) {
		if (is_vinfo_available(vinfo))
			is_sink_cap_changed(vinfo,
					    &current_hdr_cap,
					    &current_sink_available);
		else
			pr_info("sink not available\n");
		dolby_vision_on = true;
		dolby_vision_wait_on = false;
		dolby_vision_wait_init = false;
		dolby_vision_on_in_uboot = 0;
	}

	if (!chip_support_dv()) {
		pr_info("chip not support dv\n");
		goto out;
	}

	if ((!p_funcs_stb) && func) {
		if (func->control_path && !p_funcs_stb) {
			pr_info("*** register_dv_stb_functions.***\n");
			if (!ko_info) {
				ko_info_len = strlen(func->version_info);
				ko_info = vmalloc(ko_info_len + 1);
				if (ko_info) {
					strncpy(ko_info, func->version_info,
						ko_info_len);
					ko_info[ko_info_len] = '\0';
				}
			}
			spin_lock_irqsave(&dovi_lock, flags);
			if (p_funcs_stb) {
				spin_unlock_irqrestore(&dovi_lock, flags);
				ret = -EBUSY;
				goto out;
			}
			dv_legacy_owner = __module_address((unsigned long)func->control_path);
			p_funcs_stb = func;
			spin_unlock_irqrestore(&dovi_lock, flags);
			dolby_vision_hdr10_policy |= SDR_BY_DV_F_SINK;
			dolby_vision_hdr10_policy |= HDR_BY_DV_F_SINK;
			last_dolby_vision_hdr10_policy = dolby_vision_hdr10_policy;
			if (ko_info)
				pr_info("hdr10_policy %d, ko_info %s\n",
					dolby_vision_hdr10_policy, ko_info);

		} else {
			goto out;
		}
		ret = 0;
		/* get efuse flag*/

		if (is_meson_txlx() || is_meson_tm2()) {
			reg_clk = READ_VPP_DV_REG(DOLBY_TV_CLKGATE_CTRL);
			WRITE_VPP_DV_REG(DOLBY_TV_CLKGATE_CTRL, 0x2800);
			reg_value = READ_VPP_DV_REG(DOLBY_TV_REG_START + 1);
			if ((reg_value & 0x400) == 0)
				efuse_mode = 0;
			else
				efuse_mode = 1;
			WRITE_VPP_DV_REG(DOLBY_TV_CLKGATE_CTRL, reg_clk);
		} else {
			reg_value = READ_VPP_DV_REG(DOLBY_CORE1_REG_START + 1);
			if ((reg_value & 0x100) == 0)
				efuse_mode = 0;
			else
				efuse_mode = 1;
		}
		pr_info("efuse_mode=%d reg_value = 0x%x\n",
			efuse_mode, reg_value);

		support_info = efuse_mode ? 0 : 1;/*bit0=1 => no efuse*/
		support_info = support_info | (1 << 1); /*bit1=1 => ko loaded*/
		support_info = support_info | (1 << 2); /*bit2=1 => updated*/

		pr_info("dv capability %d\n", support_info);

		dovi_setting.src_format = FORMAT_SDR;
		new_dovi_setting.src_format = FORMAT_SDR;

		/*stb core doesn't need run mode*/
		if (is_meson_g12() || is_meson_txlx_stbmode() ||
		    is_meson_tm2_stbmode() || is_meson_sc2())
			dolby_vision_run_mode_delay = 0;
		else if (is_meson_gxm())
			dolby_vision_run_mode_delay = RUN_MODE_DELAY_GXM;

		adjust_vpotch();
		adjust_vpotch_tv();
	}
	if (!ret) module_installed = true;

out:
	dv_finish_transaction();
	return ret;
}
EXPORT_SYMBOL(register_dv_functions);

int unregister_dv_functions(void)
{
	unsigned long flags;
	char *info;
	dv_wait_transaction();
	dolby_vision_backend_reset();
	spin_lock_irqsave(&dovi_lock, flags);
	if (p_funcs_new) {
		/* The new registration pins the original module. A direct API
		 * detach must not bypass the same coexistence requirement. */
		spin_unlock_irqrestore(&dovi_lock, flags);
		dv_finish_transaction();
		return -EBUSY;
	}
	module_installed = false;
	dv_new_backend_available = false;
	if (metadata_parser && p_funcs_stb)
		p_funcs_stb->metadata_parser_release();
	metadata_parser = NULL;
	metadata_parser_reset_flag = true;
	p_funcs_stb = NULL;
	dv_legacy_owner = NULL;
	info = ko_info;
	ko_info = NULL;
	spin_unlock_irqrestore(&dovi_lock, flags);
	vfree(info);
	dv_finish_transaction();
	return 0;
}
EXPORT_SYMBOL(unregister_dv_functions);

int register_dv_functions_multi(const struct dolby_vision_func_s *func)
{
	unsigned long flags;
	int ret = 0;
	if (!dv_funcs_valid(func) || !is_meson_g12b_cpu())
		return -EINVAL;
	dv_wait_transaction();
	spin_lock_irqsave(&dovi_lock, flags);
	if (!p_funcs_stb || !module_installed || !(support_info & 1))
		ret = -ENODEV;
	else if (p_funcs_new)
		ret = -EBUSY;
	else if (!try_module_get(dv_legacy_owner))
		ret = -ENODEV;
	else {
		dv_new_legacy_ref = true;
		dv_new_owner = __module_address((unsigned long)func->control_path);
		p_funcs_new = func;
		dv_new_runtime_failed = false;
		dv_new_backend_available = true;
	}
	spin_unlock_irqrestore(&dovi_lock, flags);
	dv_finish_transaction();
	return ret;
}
EXPORT_SYMBOL(register_dv_functions_multi);

int unregister_dv_functions_multi(void)
{
	unsigned long flags;
	dv_wait_transaction();
	dolby_vision_backend_reset();
	spin_lock_irqsave(&dovi_lock, flags);
	dv_new_backend_available = false;
	/* Called from adapter exit: its text is owned even if try_get would
	 * reject GOING. Acquiring this lock quiesces every earlier callback. */
	dv_new_retire_locked();
	p_funcs_new = NULL;
	dv_new_owner = NULL;
	if (dv_new_legacy_ref) {
		module_put(dv_legacy_owner);
		dv_new_legacy_ref = false;
	}
	dv_context_new = false;
	spin_unlock_irqrestore(&dovi_lock, flags);
	dv_finish_transaction();
	return 0;
}
EXPORT_SYMBOL(unregister_dv_functions_multi);

void tv_dolby_vision_crc_clear(int flag)
{
	crc_output_buff_off = 0;
	crc_count = 0;
	crc_bypass_count = 0;
	setting_update_count = 0;
	if (!crc_output_buf)
		crc_output_buf = vmalloc(CRC_BUFF_SIZE);
	pr_info("clear crc_output_buf\n");
	if (crc_output_buf)
		memset(crc_output_buf, 0, CRC_BUFF_SIZE);
}

char *tv_dolby_vision_get_crc(u32 *len)
{
	if (!crc_output_buf || !len || crc_output_buff_off == 0)
		return NULL;
	*len = crc_output_buff_off;
	return crc_output_buf;
}

void tv_dolby_vision_insert_crc(bool print)
{
	char str[64];
	int len;
	bool crc_enable;
	u32 crc;

	if (dolby_vision_flags & FLAG_DISABLE_CRC) {
		crc_bypass_count++;
		crc_count++;
		return;
	}

	crc_enable = true; /* (READ_VPP_DV_REG(0x36fb) & 1); */
	crc = READ_VPP_DV_REG(0x36fd);

	if (debug_dolby & 0x1000)
		pr_dolby_dbg("crc_enable %d, crc %x\n", crc_enable, crc);
	if (crc == 0 || !crc_enable || !crc_output_buf) {
		crc_bypass_count++;
		crc_count++;
		return;
	}
	if (crc_count < crc_bypass_count)
		crc_bypass_count = crc_count;
	memset(str, 0, sizeof(str));
	snprintf(str, 64, "crc(%d) = 0x%08x",
		crc_count - crc_bypass_count, crc);
	len = strlen(str);
	str[len] = 0xa;
	len++;
	memcpy(&crc_output_buf[crc_output_buff_off],
	       &str[0], len);
	crc_output_buff_off += len;
	//if (print || (debug_dolby & 2))
		pr_info("%s\n", str);
	crc_count++;
}

void tv_dolby_vision_dma_table_modify(u32 tbl_id, u64 value)
{
	u64 *tbl = NULL;

	if (!dma_vaddr || tbl_id >= 3754) {
		pr_info("No dma table %p to write or id %d overflow\n",
			dma_vaddr, tbl_id);
		return;
	}
	tbl = (u64 *)dma_vaddr;
	pr_info("dma_vaddr:%p, modify table[%d]=0x%llx -> 0x%llx\n",
		dma_vaddr, tbl_id, tbl[tbl_id], value);
	tbl[tbl_id] = value;
}

void tv_dolby_vision_efuse_info(void)
{
	pr_info("\n p_funcs is NULL\n");
	pr_info("efuse_mode:%d\n", efuse_mode);
}

void tv_dolby_vision_el_info(void)
{
	pr_info("el_mode:%d\n", el_mode);
}

static int amdolby_vision_open(struct inode *inode, struct file *file)
{
	struct amdolby_vision_dev_s *devp;
	/* Get the per-device structure that contains this cdev */
	devp = container_of(inode->i_cdev, struct amdolby_vision_dev_s, cdev);
	file->private_data = devp;
	return 0;

}

static ssize_t amdolby_vision_read
	(struct file *file, char __user *buf,
	size_t count, loff_t *ppos)
{
	char *out;
	u32 data_size = 0, res, ret_val = -1;

	if (!is_dolby_vision_enable())
		return ret_val;
	out = tv_dolby_vision_get_crc(&data_size);
	if (data_size > CRC_BUFF_SIZE) {
		pr_err("crc_output_buff_off is out of bound\n");
		tv_dolby_vision_crc_clear(0);
		return ret_val;
	}

	if (out && data_size > 0) {
		res = copy_to_user((void *)buf,
			(void *)out,
			data_size);
		ret_val = data_size - res;
		pr_info
			("%s crc size %d, res: %d, ret: %d\n",
			__func__, data_size, res, ret_val);
		tv_dolby_vision_crc_clear(0);
	}
	return ret_val;
}

static int amdolby_vision_release(struct inode *inode, struct file *file)
{
	file->private_data = NULL;
	return 0;
}

static const struct file_operations amdolby_vision_fops = {
	.owner   = THIS_MODULE,
	.open    = amdolby_vision_open,
	.read = amdolby_vision_read,
	.release = amdolby_vision_release,
	.poll = amdolby_vision_poll,
};

static ssize_t amdolby_vision_ko_info_show
		(struct class *cla,
		 struct class_attribute *attr, char *buf)
{
	if (ko_info)
		return sprintf(buf, "%s", ko_info);
	else
		return 0;
}

static const char *amdolby_vision_debug_usage_str = {
	"Usage:\n"
	"echo dolby_crc 0/1 > /sys/class/amdolby_vision/debug; dolby_crc insert or clr\n"
	"echo dolby_dma index(D) value(H) > /sys/class/amdolby_vision/debug; dolby dma table modify\n"
	"echo dv_efuse > /sys/class/amdolby_vision/debug; get dv efuse info\n"
	"echo dv_el > /sys/class/amdolby_vision/debug; get dv enhanced layer info\n"
	"echo debug_bypass_vpp_pq 0 > /sys/class/amdolby_vision/debug; not debug mode\n"
	"echo debug_bypass_vpp_pq 1 > /sys/class/amdolby_vision/debug; force disable vpp pq\n"
	"echo debug_bypass_vpp_pq 2 > /sys/class/amdolby_vision/debug; force enable vpp pq\n"
	"echo bypass_all_vpp_pq 1 > /sys/class/amdolby_vision/debug; force bypass vpp pq in cert mode\n"
	"echo ko_info > /sys/class/amdolby_vision/debug; query ko info\n"
};

static ssize_t  amdolby_vision_debug_show
		(struct class *cla,
		 struct class_attribute *attr, char *buf)
{
	return sprintf(buf, "%s\n", amdolby_vision_debug_usage_str);
}

static ssize_t amdolby_vision_debug_store
		(struct class *cla,
		 struct class_attribute *attr,
		 const char *buf, size_t count)
{
	char *buf_orig, *parm[MAX_PARAM] = {NULL};
	long val = 0;

	if (!buf)
		return count;
	buf_orig = kstrdup(buf, GFP_KERNEL);
	parse_param_amdolby_vision(buf_orig, (char **)&parm);
	if (!strcmp(parm[0], "dolby_crc")) {
		if (kstrtoul(parm[1], 10, &val) < 0)
			return -EINVAL;
		if (val == 1)
			tv_dolby_vision_crc_clear(val);
		else
			tv_dolby_vision_insert_crc(true);
	} else if (!strcmp(parm[0], "dolby_dma")) {
		long tbl_id;
		long value;

		if (kstrtoul(parm[1], 10, &tbl_id) < 0)
			return -EINVAL;
		if (kstrtoul(parm[2], 16, &value) < 0)
			return -EINVAL;
		tv_dolby_vision_dma_table_modify((u32)tbl_id, (u64)value);
	} else if (!strcmp(parm[0], "dv_efuse")) {
		tv_dolby_vision_efuse_info();
	} else if (!strcmp(parm[0], "dv_el")) {
		tv_dolby_vision_el_info();
	} else if (!strcmp(parm[0], "enable_tunnel")) {
		if (kstrtoul(parm[1], 10, &val) < 0)
			return -EINVAL;
		enable_tunnel = val;
		pr_info("enable_tunnel %d\n", enable_tunnel);
		if (is_meson_sc2()) {
			/*for vdin1 loop back, 444,12bit->422,12bit->444,8bit*/
			if (enable_tunnel) {
				if (vpp_data_422T0444_backup == 0) {
					vpp_data_422T0444_backup =
					VSYNC_RD_DV_REG(VPU_422T0444_CTRL1);
					pr_dolby_dbg("vpp_data_422T0444_backup %x\n",
						     vpp_data_422T0444_backup);
				}
				/*go_field_en and go_line_en bit 24 25 =1*/
				VSYNC_WR_DV_REG(VPU_422T0444_CTRL1, 0x07c0ba14);
			} else {
				if (vpp_data_422T0444_backup != 0)
				VSYNC_WR_DV_REG(VPU_422T0444_CTRL1,
						vpp_data_422T0444_backup);
			}
		}
	} else if (!strcmp(parm[0], "debug_bypass_vpp_pq")) {
		if (kstrtoul(parm[1], 10, &val) < 0)
			return -EINVAL;
		debug_bypass_vpp_pq = val;
		pr_info("set debug_bypass_vpp_pq %d\n",
			debug_bypass_vpp_pq);
	} else if (!strcmp(parm[0], "force_cert_bypass_vpp_pq")) {
		if (kstrtoul(parm[1], 10, &val) < 0)
			return -EINVAL;
		if (val == 0)
			bypass_all_vpp_pq = 0;
		else
			bypass_all_vpp_pq = 1;
		pr_info("set bypass_all_vpp_pq %d\n",
			bypass_all_vpp_pq);
	} else if (!strcmp(parm[0], "enable_fel")) {
		if (kstrtoul(parm[1], 10, &val) < 0)
			return -EINVAL;
		enable_fel = val;
		pr_info("enable_fel %d\n", enable_fel);
	} else if (!strcmp(parm[0], "ko_info")) {
		if (ko_info)
			pr_info("ko info: %s\n", ko_info);
	} else if (!strcmp(parm[0], "hw_dump")) {
		int i;
		u32 v;

		pr_info("=== DV HW REGISTER DUMP ===\n");
		pr_info("dolby_vision_on=%d core1_on=%d core1_on_cnt=%d\n",
			dolby_vision_on, dolby_vision_core1_on,
			dolby_vision_core1_on_cnt);
		pr_info("dv_mode=%d target_mode=%d status=%d flags=0x%x\n",
			dolby_vision_mode, dolby_vision_target_mode,
			dolby_vision_status, dolby_vision_flags);
		pr_info("frame_count=%d on_count=%d src_format=%d\n",
			frame_count, dolby_vision_on_count,
			dolby_vision_src_format);

		/* Core3 DM registers (0x06-0x1f) — includes mute regs */
		pr_info("--- Core3 DM regs (hw readback) ---\n");
		for (i = 0; i < 26; i++) {
			v = VSYNC_RD_DV_REG(DOLBY_CORE3_REG_START + 0x6 + i);
			pr_info("  core3_dm[%2d] (0x%04x) = 0x%08x%s\n",
				i, 0x3606 + i, v,
				is_core3_mute_reg(i) ? " [MUTE]" : "");
		}
		/* Core3 control regs */
		pr_info("  core3_ctrl+1 = 0x%08x (output mode)\n",
			VSYNC_RD_DV_REG(DOLBY_CORE3_REG_START + 1));
		pr_info("  core3_ctrl+2 = 0x%08x\n",
			VSYNC_RD_DV_REG(DOLBY_CORE3_REG_START + 2));

		/* VPP path and clip regs */
		pr_info("--- VPP / path regs ---\n");
		pr_info("  DOLBY_PATH_CTRL   = 0x%08x\n",
			VSYNC_RD_DV_REG(DOLBY_PATH_CTRL));
		pr_info("  VIU_MISC_CTRL1    = 0x%08x\n",
			VSYNC_RD_DV_REG(VIU_MISC_CTRL1));
		pr_info("  VPP_DOLBY_CTRL    = 0x%08x\n",
			VSYNC_RD_DV_REG(VPP_DOLBY_CTRL));
		pr_info("  VPP_CLIP_MISC0    = 0x%08x\n",
			VSYNC_RD_MPEG_REG(VPP_CLIP_MISC0));
		pr_info("  VPP_CLIP_MISC1    = 0x%08x\n",
			VSYNC_RD_MPEG_REG(VPP_CLIP_MISC1));
		pr_info("  VPP_VD1_CLIP_MISC0= 0x%08x\n",
			VSYNC_RD_MPEG_REG(VPP_VD1_CLIP_MISC0));
		pr_info("  VPP_VD1_CLIP_MISC1= 0x%08x\n",
			VSYNC_RD_MPEG_REG(VPP_VD1_CLIP_MISC1));
		pr_info("=== END HW DUMP ===\n");
	} else {
		pr_info("unsupport cmd\n");
	}

	kfree(buf_orig);
	return count;
}

/* supported mode: IPT_TUNNEL/HDR10/SDR10 */
static const int dv_mode_table[6] = {
	5, /*DOLBY_VISION_OUTPUT_MODE_BYPASS*/
	0, /*DOLBY_VISION_OUTPUT_MODE_IPT*/
	1, /*DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL*/
	2, /*DOLBY_VISION_OUTPUT_MODE_HDR10*/
	3, /*DOLBY_VISION_OUTPUT_MODE_SDR10*/
	4, /*DOLBY_VISION_OUTPUT_MODE_SDR8*/
};

static const char dv_mode_str[6][12] = {
	"IPT",
	"IPT_TUNNEL",
	"HDR10",
	"SDR10",
	"SDR8",
	"BYPASS"
};

static bool is_recovery_mode(void)
{
	struct file *filp1 = NULL;
	struct file *filp2 = NULL;
	bool  file1_exist = false;
	bool  file2_exist = false;
	const char *recovery_file1 = "/system/bin/recovery";
	const char *recovery_file2 = "/sbin/recovery";

	filp1 = filp_open(recovery_file1, O_RDONLY, 0444);
	if (IS_ERR(filp1)) {
		filp2 = filp_open(recovery_file2, O_RDONLY, 0444);
		if (IS_ERR(filp2)) {
			pr_info("[%s] no file: |%s|%s|\n",
				__func__, recovery_file1, recovery_file2);
		} else {
			file2_exist = true;
			filp_close(filp2, NULL);
		}
	} else {
		file1_exist = true;
		filp_close(filp1, NULL);
	}
	if (file1_exist || file2_exist)
		return true;
	else
		return false;
}

unsigned int dolby_vision_check_enable(void)
{
	int uboot_dv_mode = 0;
	int uboot_dv_source_led_yuv = 0;
	int uboot_dv_source_led_rgb = 0;
	int uboot_dv_sink_led = 0;
	const struct vinfo_s *vinfo = get_current_vinfo();

	if ((READ_VPP_DV_REG(DOLBY_CORE3_DIAG_CTRL)
		& 0xff) == 0x20) {
		/*LL YUV422 mode*/
		uboot_dv_mode = dv_mode_table[2];
		uboot_dv_source_led_yuv = 1;
	} else if ((READ_VPP_DV_REG
		(DOLBY_CORE3_DIAG_CTRL)
		& 0xff) == 0x3) {
		/*LL RGB444 mode*/
		uboot_dv_mode = dv_mode_table[2];
		uboot_dv_source_led_rgb = 1;
	} else {
		if (READ_VPP_DV_REG
			(DOLBY_CORE3_REG_START + 1)
			== 2) {
			/*HDR10 mode*/
			uboot_dv_mode = dv_mode_table[3];
		} else if (READ_VPP_DV_REG
			(DOLBY_CORE3_REG_START + 1)
			== 4) {
			/*SDR mode*/
			uboot_dv_mode = dv_mode_table[5];
		} else {
			/*STANDARD RGB444 mode*/
			uboot_dv_mode = dv_mode_table[2];
			uboot_dv_sink_led = 1;
		}
	}

	/*check if dovi enable in uboot*/
	if (is_meson_box2()) {
		if (dolby_vision_on_in_uboot) {
			if (is_recovery_mode()) {/*recovery mode*/
				dolby_vision_on = true;
				if (uboot_dv_source_led_yuv ||
					uboot_dv_sink_led) {
					#ifdef CONFIG_AMLOGIC_HDMITX
					if (uboot_dv_source_led_yuv)
						setup_attr("422,12bit");
					else
						setup_attr("444,8bit");
					#endif
				}
				if (vinfo && vinfo->vout_device &&
				    vinfo->vout_device->fresh_tx_vsif_pkt) {
					vinfo->vout_device->fresh_tx_vsif_pkt
						(0, 0, NULL, true);
				}
				enable_dolby_vision(0);
				dolby_vision_on_in_uboot = 0;
			} else {
				dolby_vision_enable = 1;
				if (uboot_dv_mode == dv_mode_table[2] &&
					uboot_dv_source_led_yuv == 1) {
					/*LL YUV422 mode*/
					/*set_dolby_vision_mode(dv_mode);*/
					dolby_vision_mode = uboot_dv_mode;
					dolby_vision_status = DV_PROCESS;
					dolby_vision_ll_policy = DOLBY_VISION_LL_YUV422;
					last_dst_format = FORMAT_DOVI;
					pr_info("dovi enable in uboot and mode is LL 422\n");
				} else if ((uboot_dv_mode ==dv_mode_table[2]) &&
						(uboot_dv_source_led_rgb == 1)) {
					/*LL RGB444 mode*/
					/*set_dolby_vision_mode(dv_mode);*/
					dolby_vision_mode = uboot_dv_mode;
					dolby_vision_status = DV_PROCESS;
					dolby_vision_ll_policy = DOLBY_VISION_LL_RGB444;
					last_dst_format = FORMAT_DOVI;
					pr_info("dovi enable in uboot and mode is LL RGB\n");
				} else {
					if (uboot_dv_mode == dv_mode_table[3]) {
						/*HDR10 mode*/
						dolby_vision_hdr10_policy |= HDR_BY_DV_F_SINK;
						dolby_vision_mode = uboot_dv_mode;
						dolby_vision_status = HDR_PROCESS;
						pr_info("dovi enable in uboot and mode is HDR10\n");
						last_dst_format = FORMAT_HDR10;
					} else if (uboot_dv_mode == dv_mode_table[5]) {
						/*SDR mode*/
						dolby_vision_mode = uboot_dv_mode;
						dolby_vision_status = SDR_PROCESS;
						pr_info("dovi enable in uboot and mode is SDR\n");
						last_dst_format = FORMAT_SDR;
					} else {
						/*STANDARD RGB444 mode*/
						dolby_vision_mode = uboot_dv_mode;
						dolby_vision_status = DV_PROCESS;
						dolby_vision_ll_policy = DOLBY_VISION_LL_DISABLE;
						last_dst_format = FORMAT_DOVI;
						pr_info("dovi enable in uboot and mode is DV ST\n");
					}
				}
				dolby_vision_target_mode = dolby_vision_mode;
			}
		} else {
				/* core1a */
				dv_mem_power_off(VPU_DOLBY1A);
				dv_mem_power_off(VPU_PRIME_DOLBY_RAM);
				VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0x55555455);
				/* core2 */
				dv_mem_power_off(VPU_DOLBY2);
				VSYNC_WR_DV_REG(DOLBY_CORE2A_CLKGATE_CTRL, 0x55555555);
				/* core3 */
				dv_mem_power_off(VPU_DOLBY_CORE3);
				VSYNC_WR_DV_REG(DOLBY_CORE3_CLKGATE_CTRL, 0x55555555);
				pr_info("g12 dovi disable in uboot\n");
			}
	} else if (is_meson_tm2()) {
		if (!dolby_vision_on_in_uboot) {
			/* core1a */
			dv_mem_power_off(VPU_DOLBY1A);
			dv_mem_power_off(VPU_PRIME_DOLBY_RAM);
			VSYNC_WR_DV_REG(DOLBY_CORE1_CLKGATE_CTRL, 0x55555455);
			/* core1b */
			dv_mem_power_off(VPU_DOLBY1B);
			VSYNC_WR_DV_REG(DOLBY_CORE1_1_CLKGATE_CTRL, 0x55555455);
			/* core2 */
			dv_mem_power_off(VPU_DOLBY2);
			VSYNC_WR_DV_REG(DOLBY_CORE2A_CLKGATE_CTRL, 0x55555555);
			/* core3 */
			dv_mem_power_off(VPU_DOLBY_CORE3);
			VSYNC_WR_DV_REG(DOLBY_CORE3_CLKGATE_CTRL, 0x55555555);
			/* tv core */
			VSYNC_WR_DV_REG(DOLBY_TV_AXI2DMA_CTRL0, 0x01000042);
			VSYNC_WR_DV_REG_BITS(DOLBY_TV_SWAP_CTRL7, 0xf, 4, 4);
			dv_mem_power_off(VPU_DOLBY0);
			VSYNC_WR_DV_REG(DOLBY_TV_CLKGATE_CTRL, 0x55555555);
			pr_info("tm2 dovi disable in uboot\n");
		}
	}
	return 0;
}

static ssize_t amdolby_vision_dv_mode_show(struct class *cla,
			struct class_attribute *attr, char *buf)
{
	pr_info("usage: echo mode > /sys/class/amdolby_vision/dv_mode\n");
	pr_info("\tDOLBY_VISION_OUTPUT_MODE_BYPASS		0\n");
	pr_info("\tDOLBY_VISION_OUTPUT_MODE_IPT			1\n");
	pr_info("\tDOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL	2\n");
	pr_info("\tDOLBY_VISION_OUTPUT_MODE_HDR10		3\n");
	pr_info("\tDOLBY_VISION_OUTPUT_MODE_SDR10		4\n");
	pr_info("\tDOLBY_VISION_OUTPUT_MODE_SDR8		5\n");
	if (is_dolby_vision_enable())
		pr_info("current dv_mode = %s\n", dv_mode_str[get_dolby_vision_mode()]);
	else
		pr_info("current dv_mode = off\n");
	return 0;
}

static ssize_t amdolby_vision_dv_mode_store
		(struct class *cla,
		 struct class_attribute *attr,
		 const char *buf, size_t count)
{
	size_t r;
	int val;

	r = kstrtoint(buf, 0, &val);
	if (r != 0) return -EINVAL;

	if (val >= 0 && val < 6)
		set_dolby_vision_mode(dv_mode_table[val]);
	else if (val & 0x200)
		dolby_vision_dump_struct();
	else if (val & 0x70)
		dolby_vision_dump_setting(val);
	return count;
}

static void parse_param(char *buf_orig, char **parm)
{
	char *ps, *token;
	unsigned int n = 0;
	char delim1[3] = " ";
	char delim2[2] = "\n";

	ps = buf_orig;
	strcat(delim1, delim2);
	while (1) {
		token = strsep(&ps, delim1);
		if (!token) break;
		if (*token == '\0') continue;
		parm[n++] = token;
	}
}

static ssize_t amdolby_vision_reg_store
		(struct class *cla,
		 struct class_attribute *attr,
		 const char *buf, size_t count)
{
	char *buf_orig, *parm[8] = {NULL};
	long val = 0;
	unsigned int reg_addr, reg_val;

	if (!buf) return count;

	buf_orig = kstrdup(buf, GFP_KERNEL);
	parse_param(buf_orig, (char **)&parm);
	if (!strcmp(parm[0], "rv")) {
		if (kstrtoul(parm[1], 16, &val) < 0) {
			kfree(buf_orig);
			buf_orig =  NULL;
			return -EINVAL;
		}
		reg_addr = val;
		reg_val = READ_VPP_DV_REG(reg_addr);
		pr_info("reg[0x%04x]=0x%08x\n", reg_addr, reg_val);
	} else if (!strcmp(parm[0], "wv")) {
		if (kstrtoul(parm[1], 16, &val) < 0) {
			kfree(buf_orig);
			buf_orig =  NULL;
			return -EINVAL;
		}
		reg_addr = val;
		if (kstrtoul(parm[2], 16, &val) < 0) {
			kfree(buf_orig);
			buf_orig =  NULL;
			return -EINVAL;
		}
		reg_val = val;
		WRITE_VPP_DV_REG(reg_addr, reg_val);
	}
	kfree(buf_orig);
	buf_orig =	NULL;
	return count;

}

static ssize_t amdolby_vision_core1_switch_show
		(struct class *cla,
		 struct class_attribute *attr, char *buf)
{
	return snprintf(buf, 40, "%d\n", core1_switch);
}

static ssize_t amdolby_vision_core1_switch_store
		(struct class *cla,
		 struct class_attribute *attr,
		 const char *buf, size_t count)
{
	size_t r;
	u32 reg = 0, mask = 0xfaa1f00, set = 0;

	r = kstrtoint(buf, 0, &core1_switch);
	if (r != 0) return -EINVAL;

	if (is_meson_tm2_stbmode()) {
		reg = VSYNC_RD_DV_REG(DOLBY_PATH_CTRL);
		switch (core1_switch) {
		case NO_SWITCH:
			reg &= ~mask;
			set = reg | 0x0c880c00;
			VSYNC_WR_DV_REG(DOLBY_PATH_CTRL, set);
			break;
		case SWITCH_BEFORE_DVCORE_1:
			reg &= ~mask;
			set = reg | 0x0c881c00;
			VSYNC_WR_DV_REG(DOLBY_PATH_CTRL, set);
			break;
		case SWITCH_BEFORE_DVCORE_2:
			reg &= ~mask;
			set = reg | 0x0c820300;
			VSYNC_WR_DV_REG(DOLBY_PATH_CTRL, set);
			break;
		case SWITCH_AFTER_DVCORE:
			reg &= ~mask;
			set = reg | 0x03280c00;
			VSYNC_WR_DV_REG(DOLBY_PATH_CTRL, set);
			break;
		}
	}
	return count;
}

static ssize_t amdolby_vision_core3_switch_show
		(struct class *cla,
		 struct class_attribute *attr, char *buf)
{
	return snprintf(buf, 40, "%d\n", core3_switch);
}

static ssize_t amdolby_vision_dv_support_info_show
	(struct class *cla,
	 struct class_attribute *attr, char *buf)
{
	pr_dolby_dbg("show dv capability %d\n", support_info);
	return snprintf(buf, 40, "%d\n", support_info);
}

static ssize_t amdolby_vision_core3_switch_store
		(struct class *cla,
		 struct class_attribute *attr,
		 const char *buf, size_t count)
{
	size_t r;

	r = kstrtoint(buf, 0, &core3_switch);
	if (r != 0) return -EINVAL;

	if (is_meson_tm2_stbmode()) {
		switch (core3_switch) {
		case CORE3_AFTER_WM:
			VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 0, 24, 2);
			break;
		case CORE3_AFTER_OSD1_HDR:
			VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 1, 24, 2);
			break;
		case CORE3_AFTER_VD2_HDR:
			VSYNC_WR_DV_REG_BITS(VPP_DOLBY_CTRL, 2, 24, 2);
			break;
		}
	}
	return count;
}

static ssize_t dv_video_on_show
		(struct class *cla,
		 struct class_attribute *attr,
		 char *buf)
{
	ssize_t len = 0;

	len += sprintf(buf + len, "%d\n", is_dolby_vision_video_on());
	return len;
}

/* One coherent read; identity is unknown unless video core processing is on. */
static ssize_t backend_state_show(struct class *cla,
				 struct class_attribute *attr, char *buf)
{
	unsigned long flags;
	ssize_t len;

	spin_lock_irqsave(&dv_backend_lock, flags);
	len = scnprintf(buf, PAGE_SIZE, "%llu %d %u\n",
			(unsigned long long)dv_backend_epoch,
			READ_ONCE(dolby_vision_on) && READ_ONCE(dolby_vision_core1_on) ?
			dv_backend_applied : -1,
			READ_ONCE(dv_new_backend_available) &&
			!READ_ONCE(dv_new_runtime_failed));
	spin_unlock_irqrestore(&dv_backend_lock, flags);
	return len;
}

static struct class_attribute amdolby_vision_class_attrs[] = {
	__ATTR(backend_state, 0444, backend_state_show, NULL),
	__ATTR(ko_info, 0444,
	amdolby_vision_ko_info_show, NULL),
	__ATTR(debug, 0644,
	amdolby_vision_debug_show, amdolby_vision_debug_store),
	__ATTR(dv_mode, 0644,
	amdolby_vision_dv_mode_show, amdolby_vision_dv_mode_store),
	__ATTR(dv_reg, 0220,
	NULL, amdolby_vision_reg_store),
	__ATTR(core1_switch, 0644,
	amdolby_vision_core1_switch_show, amdolby_vision_core1_switch_store),
	__ATTR(core3_switch, 0644,
	amdolby_vision_core3_switch_show, amdolby_vision_core3_switch_store),
	__ATTR(support_info, 0444,
	       amdolby_vision_dv_support_info_show, NULL),
	__ATTR(dv_video_on, 0444,
	       dv_video_on_show, NULL),
	__ATTR_NULL
};

static struct dv_device_data_s dolby_vision_gxm = {
	.cpu_id = _CPU_MAJOR_ID_GXM,
};

static struct dv_device_data_s dolby_vision_txlx = {
	.cpu_id = _CPU_MAJOR_ID_TXLX,
};

static struct dv_device_data_s dolby_vision_g12 = {
	.cpu_id = _CPU_MAJOR_ID_G12,
};

static struct dv_device_data_s dolby_vision_tm2 = {
	.cpu_id = _CPU_MAJOR_ID_TM2,
};

static struct dv_device_data_s dolby_vision_tm2_revb = {
	.cpu_id = _CPU_MAJOR_ID_TM2_REVB,
};

static struct dv_device_data_s dolby_vision_sc2 = {
	.cpu_id = _CPU_MAJOR_ID_SC2,
};

static const struct of_device_id amlogic_dolby_vision_match[] = {
	{
		.compatible = "amlogic, dolby_vision_gxm",
		.data = &dolby_vision_gxm,
	},
	{
		.compatible = "amlogic, dolby_vision_txlx",
		.data = &dolby_vision_txlx,
	},
	{
		.compatible = "amlogic, dolby_vision_g12a",
		.data = &dolby_vision_g12,
	},
	{
		.compatible = "amlogic, dolby_vision_g12b",
		.data = &dolby_vision_g12,
	},
	{
		.compatible = "amlogic, dolby_vision_sm1",
		.data = &dolby_vision_g12,
	},
	{
		.compatible = "amlogic, dolby_vision_tm2",
		.data = &dolby_vision_tm2,
	},
	{
		.compatible = "amlogic, dolby_vision_tm2_revb",
		.data = &dolby_vision_tm2_revb,
	},
	{
		.compatible = "amlogic, dolby_vision_sc2",
		.data = &dolby_vision_sc2,
	},
	{},
};

static int amdolby_vision_probe(struct platform_device *pdev)
{
	int ret = 0;
	int i = 0;
	struct amdolby_vision_dev_s *devp = &amdolby_vision_dev;
	unsigned int val;

	pr_info("\n amdolby_vision probe start & ver: %s\n", DRIVER_VER);
	if (pdev->dev.of_node) {
		const struct of_device_id *match;
		struct dv_device_data_s *dv_meson;
		struct device_node *of_node = pdev->dev.of_node;

		match = of_match_node(amlogic_dolby_vision_match, of_node);
		if (match) {
			dv_meson = (struct dv_device_data_s *)match->data;
			if (dv_meson) {
				memcpy(&dv_meson_dev, dv_meson, sizeof(struct dv_device_data_s));
			} else {
				pr_err("%s data NOT match\n", __func__);
				dolby_vision_probe_ok = 0;
				return -ENODEV;
			}
		} else {
			pr_err("%s NOT match\n", __func__);
			dolby_vision_probe_ok = 0;
			return -ENODEV;
		}
		ret = of_property_read_u32(of_node, "tv_mode", &val);
		if (ret)
			pr_info("Can't find tv_mode.\n");
		else
		{
			if (!!val) {
 				pr_err("%s tv_mode not supported\n", __func__);
				dolby_vision_probe_ok = 0;
				return -ENODEV;
			}	
		}
	}
	pr_info("\n cpu_id=%d\n", dv_meson_dev.cpu_id);
	memset(devp, 0, (sizeof(struct amdolby_vision_dev_s)));

	ret = alloc_chrdev_region(&devp->devno, 0, 1, AMDOLBY_VISION_NAME);
	if (ret < 0)
		goto fail_alloc_region;
	devp->clsp = class_create(THIS_MODULE, AMDOLBY_VISION_CLASS_NAME);
	if (IS_ERR(devp->clsp)) {
		ret = PTR_ERR(devp->clsp);
		goto fail_create_class;
	}
	for (i = 0;  amdolby_vision_class_attrs[i].attr.name; i++) {
		if (class_create_file(devp->clsp,
			&amdolby_vision_class_attrs[i]) < 0)
			goto fail_class_create_file;
	}
	cdev_init(&devp->cdev, &amdolby_vision_fops);
	devp->cdev.owner = THIS_MODULE;
	ret = cdev_add(&devp->cdev, devp->devno, 1);
	if (ret)
		goto fail_add_cdev;

	devp->dev = device_create(devp->clsp, NULL, devp->devno,
			NULL, AMDOLBY_VISION_NAME);
	if (IS_ERR(devp->dev)) {
		ret = PTR_ERR(devp->dev);
		goto fail_create_device;
	}
	dolby_vision_addr();
	dolby_vision_init_receiver(pdev);
	init_waitqueue_head(&devp->dv_queue);
	pr_info("%s: ok\n", __func__);
	dolby_vision_check_enable();
	dolby_vision_probe_ok = 1;
	return 0;

fail_create_device:
	pr_info("[amdolby_vision.] : amdolby_vision device create error.\n");
	cdev_del(&devp->cdev);
fail_add_cdev:
	pr_info("[amdolby_vision.] : amdolby_vision add device error.\n");
fail_class_create_file:
	pr_info("[amdolby_vision.] : amdolby_vision class create file error.\n");
	for (i = 0; amdolby_vision_class_attrs[i].attr.name; i++) {
		class_remove_file(devp->clsp,
		&amdolby_vision_class_attrs[i]);
	}
	class_destroy(devp->clsp);
fail_create_class:
	pr_info("[amdolby_vision.] : amdolby_vision class create error.\n");
	unregister_chrdev_region(devp->devno, 1);
fail_alloc_region:
	pr_info("[amdolby_vision.] : amdolby_vision alloc error.\n");
	pr_info("[amdolby_vision.] : amdolby_vision_init.\n");
	dolby_vision_probe_ok = 0;

	return ret;
}

static int __exit amdolby_vision_remove(struct platform_device *pdev)
{
	struct amdolby_vision_dev_s *devp = &amdolby_vision_dev;
	int i;

	for (i = 0; i < 2; i++) {
		if (md_buf[i]) {
			vfree(md_buf[i]);
			md_buf[i] = NULL;
		}
		if (comp_buf[i]) {
			vfree(comp_buf[i]);
			comp_buf[i] = NULL;
		}
		if (drop_md_buf[i]) {
			vfree(drop_md_buf[i]);
			drop_md_buf[i] = NULL;
		}
		if (drop_comp_buf[i]) {
			vfree(drop_comp_buf[i]);
			drop_comp_buf[i] = NULL;
		}
	}

	device_destroy(devp->clsp, devp->devno);
	cdev_del(&devp->cdev);
	class_destroy(devp->clsp);
	unregister_chrdev_region(devp->devno, 1);
	pr_info("[ amdolby_vision.] :  amdolby_vision_exit.\n");
	return 0;
}

static struct platform_driver aml_amdolby_vision_driver = {
	.driver = {
		.owner = THIS_MODULE,
		.name = "aml_amdolby_vision_driver",
		.of_match_table = amlogic_dolby_vision_match,
	},
	.probe = amdolby_vision_probe,
	.remove = __exit_p(amdolby_vision_remove),
};

static int __init get_dolby_uboot_status(char *str)
{
	char uboot_dolby_status[DV_NAME_LEN_MAX] = {0};

	snprintf(uboot_dolby_status, DV_NAME_LEN_MAX, "%s", str);
	pr_info("get_dolby_on: %s\n", uboot_dolby_status);

	if (!strcmp(uboot_dolby_status, "1")) {
		dolby_vision_on_in_uboot = 1;
		dolby_vision_enable = 1;
	}
	return 0;
}

__setup("dolby_vision_on=", get_dolby_uboot_status);

static int __init amdolby_vision_init(void)
{
	pr_info("%s:module init\n", __func__);

	if (platform_driver_register(&aml_amdolby_vision_driver)) {
		pr_err("failed to register amdolby_vision module\n");
		return -ENODEV;
	}
	return 0;
}

static void __exit amdolby_vision_exit(void)
{
	pr_info("%s:module exit\n", __func__);
	platform_driver_unregister(&aml_amdolby_vision_driver);
}

module_init(amdolby_vision_init);
module_exit(amdolby_vision_exit);

MODULE_DESCRIPTION("AMLOGIC amdolby_vision driver");
MODULE_LICENSE("GPL");
