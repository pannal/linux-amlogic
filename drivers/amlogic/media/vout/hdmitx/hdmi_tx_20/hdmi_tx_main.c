/*
 * drivers/amlogic/media/vout/hdmitx/hdmi_tx_20/hdmi_tx_main.c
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

#include <linux/version.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/device.h>
#include <linux/mm.h>
#include <linux/major.h>
#include <linux/platform_device.h>
#include <linux/pinctrl/consumer.h>
#include <linux/mutex.h>
#include <linux/cdev.h>
#include <linux/ctype.h>
#include <linux/extcon.h>
#include <linux/proc_fs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/input.h>
#include <linux/irq.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_address.h>
#include <linux/reboot.h>
#include <linux/syscore_ops.h>
#include <linux/extcon.h>
#include <linux/i2c.h>

#include <linux/amlogic/cpu_version.h>
#include <linux/amlogic/media/vout/vinfo.h>
#include <linux/amlogic/media/vout/vout_notify.h>
#ifdef CONFIG_AMLOGIC_SND_SOC
#include <linux/amlogic/media/sound/aout_notify.h>
#endif
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_info_global.h>
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_tx_ddc.h>
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_tx_module.h>
#include "hdmi_tx_video_mute.h"
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_config.h>
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_tx_notify.h>
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_tx_ext.h>
#include <linux/amlogic/media/amdolbyvision/dolby_vision.h>
#include "hw/tvenc_conf.h"
#include "hw/hdmi_tx_reg.h"
#include "hw/mach_reg.h"
#include "hw/reg_sc2.h"
#include "hw/common.h"
#include "hw/hw_clk.h"
#include "hdmi_tx_hdcp.h"
#include "hdmi_tx_calibration.h"

#define HDMI_TX_COUNT 32
#define HDMI_TX_POOL_NUM  6
#define HDMI_TX_RESOURCE_NUM 4
#define HDMI_TX_PWR_CTRL_NUM	6

static struct class *hdmitx_class;
extern bool xbmc_aml_linux_force_422;
extern bool xbmc_dv_non_ipt;
extern unsigned int xbmc_dv_vp;
static int set_disp_mode_auto(void);
static int set_disp_mode_auto_locked(void);
static void hdmitx_cancel_dv_reconnect(struct hdmitx_dev *hdev);
static void hdmitx_get_edid(struct hdmitx_dev *hdev);
static void hdmitx_set_drm_pkt(struct master_display_info_s *data);
void hdmitx_set_vsif_pkt(enum eotf_type type, enum mode_type
	tunnel_mode, struct dv_vsif_para *data, bool switch_to_sdr);
static void hdmitx_set_hdr10plus_pkt(unsigned int flag,
	struct hdr10plus_para *data);
static void hdmitx_set_cuva_hdr_vsif(struct cuva_hdr_vsif_para *data);
static void hdmitx_set_cuva_hdr_vs_emds(struct cuva_hdr_vs_emds_para *data);
static void hdmitx_set_emp_pkt(unsigned char *data,
	unsigned int type, unsigned int size);
static int check_fbc_special(unsigned char *edid_dat);
static struct vinfo_s *hdmitx_get_current_vinfo(void);
static void hdmitx_fmt_attr(struct hdmitx_dev *hdev);
static void clear_rx_vinfo(struct hdmitx_dev *hdev);
static void edidinfo_attach_to_vinfo(struct hdmitx_dev *hdev);
static void edidinfo_detach_to_vinfo(struct hdmitx_dev *hdev);
static bool is_cur_tmds_div40(struct hdmitx_dev *hdev, bool programmed);
static void hdmitx_resend_div40(struct hdmitx_dev *hdev);
static unsigned int hdmitx_get_frame_duration(void);
static void hdmitx_close_hdr_work(struct hdmitx_dev *hdev);
static void hdmitx_hdr_prearm_close(struct hdmitx_dev *hdev);
static void hdmitx_hdr_prearm_abort(struct hdmitx_dev *hdev);
static void hdmitx_hdr_commit(struct hdmitx_dev *hdev, int ret,
			      int link);

static DEFINE_MUTEX(setclk_mutex);
static DEFINE_MUTEX(getedid_mutex);

/* Bumped by syscore resume on each wake from suspend to RAM, before
 * devices or IRQs resume. A modeset records the generation it started
 * in, under setclk_mutex, so late resume can tell an output set up
 * during this wake.
 */
static unsigned int hdmitx_wake_gen;
static unsigned int hdmitx_setup_gen;

static struct hdmitx_dev hdmitx_device = {
	.frac_rate_policy = 1,
	.cec_func_config = 0x7f
};

static const struct dv_info dv_dummy;
static int log_level;
static bool dovi_tv_led_bt2020 = false;
static bool dovi_tv_led_no_colorimetry = false;
/* for SONY-KD-55A8F TV, need to mute more frames
 * when switch DV(LL)->HLG
 */
static int hdr_mute_frame = 20;
static bool hdr10plus_vsif_hold;
/* Native HDR10 -> BT.2020 SDR exit owes a delayed DRM disable (edid_spinlock). */
static bool hdr_bt2020_exit;
/* A BT.2020 SDR -> BT.709 exit worker is queued or running. */
static bool hdr_sdr2020_709_queued;
static unsigned int hdr_bt2020_exits;
/* Colour format of the last successful modeset, -1 while none is applied. */
static int hdmitx_wire_cs = -1;

static void hdmitx_wire_cs_applied(struct hdmitx_dev *hdev)
{
	WRITE_ONCE(hdmitx_wire_cs, hdev->para ? (int)hdev->para->cs : -1);
}

static void hdmitx_hdr_fail(struct hdmitx_dev *hdev, const char *reason)
{
	if (!hdev->hdr_bypass.failed)
		pr_err("hdmitx: native HDR tracking disabled: %s\n", reason);
	hdev->hdr_bypass.failed = true;
}

/* These dispatch fields are protected by edid_spinlock, including admission. */
static bool hdmitx_hdr_advance(struct hdmitx_dev *hdev, u64 *generation)
{
	if (*generation == U64_MAX) {
		hdmitx_hdr_fail(hdev, "generation overflow");
		return false;
	}
	++*generation;
	return true;
}

static void hdmitx_hdr_forget(struct hdmitx_dev *hdev)
{
	hdev->hdr_bypass.endpoint = 0;
	hdev->hdr_bypass.zero_active = false;
	hdmitx_hdr_advance(hdev, &hdev->hdr_bypass.requests);
}

static bool hdmitx_queue_hdr(struct hdmitx_dev *hdev, bool zero)
{
	struct hdmitx_hdr_bypass *b = &hdev->hdr_bypass;
	bool queued;

	if (b->closing)
		return false;
	if (!b->initialized) {
		hdmitx_hdr_fail(hdev, "admission before initialization");
		return false;
	}
	if (!zero) {
		b->legacy_demand = true;
		b->zero_active = false;
		hdmitx_hdr_advance(hdev, &b->requests);
	}
	if (b->outstanding == UINT_MAX) {
		hdmitx_hdr_fail(hdev, "dispatch overflow");
		return false;
	}
	if (b->outstanding > 2) {
		hdmitx_hdr_fail(hdev, "invalid dispatch count");
		return false;
	}
	if (zero && (b->failed || b->outstanding || b->legacy_demand || b->owed)) {
		hdmitx_hdr_fail(hdev, "zero admission while busy");
		return false;
	}
	++b->outstanding;
	if (zero) {
		b->zero_next = true;
		b->zero_active = true;
		b->zero_request = b->requests;
		b->zero_gen = atomic_read(&b->transport_gen);
	}
	queued = schedule_work(&hdev->work_hdr);
	if (queued && b->outstanding > 2)
		hdmitx_hdr_fail(hdev, "more than running plus pending");
	if (!queued) {
		--b->outstanding;
		if (zero) {
			b->zero_next = false;
			b->zero_active = false;
			hdmitx_hdr_fail(hdev, "idle zero queue rejected");
		} else if (!b->outstanding) {
			hdmitx_hdr_fail(hdev, "coalesced without a reservation");
		}
	}
	return queued;
}

static void hdmitx_close_hdr_work(struct hdmitx_dev *hdev)
{
	unsigned long flags;
	bool initialized;

	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	hdev->hdr_bypass.closing = true;
	initialized = hdev->hdr_bypass.initialized;
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	if (initialized && cancel_work_sync(&hdev->work_hdr)) {
		spin_lock_irqsave(&hdev->edid_spinlock, flags);
		if (!hdev->hdr_bypass.outstanding)
			hdmitx_hdr_fail(hdev, "cancel without reservation");
		else
			--hdev->hdr_bypass.outstanding;
		hdev->hdr_bypass.zero_next = false;
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	}
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	hdr_sdr2020_709_queued = false;
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	hdmitx_hdr_prearm_close(hdev);
}

/*
 * hdr_bypass.untrusted = sticky || dirty packets.  Transport-class untracked
 * control stays sticky until a successful full modeset rebuilds the transport;
 * debug register access and generation overflow stay sticky until reboot.  A
 * packet class is dirty only until a write that fully defines its registers
 * again.  Leaf lock: untracked writers run in hardirq.
 */
static DEFINE_SPINLOCK(hdmitx_hdr_trust_lock);
static bool hdmitx_hdr_sticky_untrusted;
static bool hdmitx_hdr_sticky_permanent;
static unsigned int hdmitx_hdr_dirty_pkts;

static void hdmitx_hdr_set_sticky(struct hdmitx_dev *hdev)
{
	unsigned long flags;

	spin_lock_irqsave(&hdmitx_hdr_trust_lock, flags);
	hdmitx_hdr_sticky_untrusted = true;
	hdmitx_hdr_sticky_permanent = true;
	WRITE_ONCE(hdev->hdr_bypass.untrusted, true);
	spin_unlock_irqrestore(&hdmitx_hdr_trust_lock, flags);
}

void hdmitx_hdr_transport_changed(struct hdmitx_dev *hdev)
{
	if (atomic_inc_return(&hdev->hdr_bypass.transport_gen) <= 0) {
		hdmitx_hdr_set_sticky(hdev);
		pr_err("hdmitx: HDR transport generation overflow\n");
	}
}

void hdmitx_hdr_link_changed(struct hdmitx_dev *hdev)
{
	if (atomic_inc_return(&hdev->hdr_bypass.link_gen) <= 0) {
		hdmitx_hdr_set_sticky(hdev);
		pr_err("hdmitx: HDR link generation overflow\n");
	}
	hdmitx_hdr_transport_changed(hdev);
}

/*
 * Hardware generation for the same-mode refresh: bumped by every transport
 * or untracked control change except packet-only AVI/VSIF field writes,
 * which the refresh itself rewrites.
 */
static atomic_t hdmitx_same_mode_hw_gen = ATOMIC_INIT(0);

void hdmitx_same_mode_hw_changed(void)
{
	atomic_inc(&hdmitx_same_mode_hw_gen);
}

static void hdmitx_hdr_mark_untrusted(struct hdmitx_dev *hdev, void *caller,
	unsigned int pkts)
{
	unsigned long flags;
	bool was;

	spin_lock_irqsave(&hdmitx_hdr_trust_lock, flags);
	was = READ_ONCE(hdev->hdr_bypass.untrusted);
	if (pkts)
		hdmitx_hdr_dirty_pkts |= pkts;
	else
		hdmitx_hdr_sticky_untrusted = true;
	WRITE_ONCE(hdev->hdr_bypass.untrusted, true);
	spin_unlock_irqrestore(&hdmitx_hdr_trust_lock, flags);
	if (!was)
		pr_debug("hdmitx: native HDR bypass ineligible after untracked control from %pS\n",
			 caller);
	hdmitx_hdr_transport_changed(hdev);
}

void hdmitx_hdr_transport_untrusted(struct hdmitx_dev *hdev)
{
	hdmitx_same_mode_hw_changed();
	hdmitx_hdr_mark_untrusted(hdev, __builtin_return_address(0), 0);
}

/* Raw register access: nothing short of a reboot redefines what it wrote. */
void hdmitx_hdr_debug_untrusted(struct hdmitx_dev *hdev)
{
	unsigned long flags;

	spin_lock_irqsave(&hdmitx_hdr_trust_lock, flags);
	hdmitx_hdr_sticky_permanent = true;
	spin_unlock_irqrestore(&hdmitx_hdr_trust_lock, flags);
	hdmitx_same_mode_hw_changed();
	hdmitx_hdr_mark_untrusted(hdev, __builtin_return_address(0), 0);
}

void hdmitx_hdr_packet_untrusted(struct hdmitx_dev *hdev, unsigned int pkt)
{
	hdmitx_hdr_mark_untrusted(hdev, __builtin_return_address(0),
		pkt & HDMITX_HDR_PKT_ALL);
}

/*
 * The caller has just rewritten every field of @pkt that an untracked writer
 * can change.  Restores trust only if nothing sticky or still dirty remains;
 * eligibility itself is re-established by the next hdmitx_hdr_commit().
 */
void hdmitx_hdr_packet_clean(struct hdmitx_dev *hdev, unsigned int pkt)
{
	unsigned long flags;
	bool restored = false;

	spin_lock_irqsave(&hdmitx_hdr_trust_lock, flags);
	if (hdmitx_hdr_dirty_pkts & pkt) {
		hdmitx_hdr_dirty_pkts &= ~pkt;
		if (!hdmitx_hdr_dirty_pkts && !hdmitx_hdr_sticky_untrusted &&
		    READ_ONCE(hdev->hdr_bypass.untrusted)) {
			WRITE_ONCE(hdev->hdr_bypass.untrusted, false);
			restored = true;
		}
	}
	spin_unlock_irqrestore(&hdmitx_hdr_trust_lock, flags);
	if (restored)
		pr_info("hdmitx: native HDR bypass packet state rewritten; trust restored\n");
}

/*
 * A successful full modeset has just reprogrammed PHY, timing, AVI and packet
 * enables, so transport-class sticky untrust is redefined.  Packet classes
 * still dirty and permanent untrust remain.
 */
static void hdmitx_hdr_transport_rebuilt(struct hdmitx_dev *hdev)
{
	unsigned long flags;
	bool restored = false;

	spin_lock_irqsave(&hdmitx_hdr_trust_lock, flags);
	if (hdmitx_hdr_sticky_untrusted && !hdmitx_hdr_sticky_permanent) {
		hdmitx_hdr_sticky_untrusted = false;
		if (!hdmitx_hdr_dirty_pkts &&
		    READ_ONCE(hdev->hdr_bypass.untrusted)) {
			WRITE_ONCE(hdev->hdr_bypass.untrusted, false);
			restored = true;
		}
	}
	spin_unlock_irqrestore(&hdmitx_hdr_trust_lock, flags);
	if (restored)
		pr_info("hdmitx: native HDR bypass transport rebuilt; trust restored\n");
}

struct vout_device_s hdmitx_vdev = {
	.dv_info = &hdmitx_device.rxcap.dv_info,
	.fresh_tx_hdr_pkt = hdmitx_set_drm_pkt,
	.fresh_tx_vsif_pkt = hdmitx_set_vsif_pkt,
	.fresh_tx_hdr10plus_pkt = hdmitx_set_hdr10plus_pkt,
	.fresh_tx_cuva_hdr_vsif = hdmitx_set_cuva_hdr_vsif,
	.fresh_tx_cuva_hdr_vs_emds = hdmitx_set_cuva_hdr_vs_emds,
	.fresh_tx_emp_pkt = hdmitx_set_emp_pkt,
};

struct hdmi_config_platform_data *hdmi_pdata;

static const unsigned int hdmi_cable[] = {
	EXTCON_DISP_HDMI,
	EXTCON_NONE,
};

struct extcon_dev *hdmitx_extcon_hdmi;
struct extcon_dev *hdmitx_extcon_audio;
struct extcon_dev *hdmitx_extcon_power;
struct extcon_dev *hdmitx_extcon_hdr;
struct extcon_dev *hdmitx_extcon_rxsense;
struct extcon_dev *hdmitx_extcon_hdcp;
struct extcon_dev *hdmitx_extcon_cedst;

/* For compliance with p/q/r/s, need both extcon and hdmi_event
 * there're mixed android/kernel combination, android P/Q
 * only listen to extcon; while R/S only listen to uevent
 */
static struct hdmitx_uevent hdmi_events[] = {
	{
		.type = HDMITX_HPD_EVENT,
		.env = "hdmitx_hpd=",
	},
	{
		.type = HDMITX_HDCP_EVENT,
		.env = "hdmitx_hdcp=",
	},
	{
		.type = HDMITX_AUDIO_EVENT,
		.env = "hdmitx_audio=",
	},
	{
		.type = HDMITX_HDCPPWR_EVENT,
		.env = "hdmitx_hdcppwr=",
	},
	{
		.type = HDMITX_HDR_EVENT,
		.env = "hdmitx_hdr=",
	},
	{
		.type = HDMITX_RXSENSE_EVENT,
		.env = "hdmitx_rxsense=",
	},
	{
		.type = HDMITX_CEDST_EVENT,
		.env = "hdmitx_cedst=",
	},
	{ /* end of hdmi_events[] */
		.type = HDMITX_NONE_EVENT,
	},
};

/* indicate plugout before systemcontrol boot  */
static bool plugout_mute_flg;
static char hdmichecksum[11] = {
	'i', 'n', 'v', 'a', 'l', 'i', 'd', 'c', 'r', 'c', '\0'
};

static char invalidchecksum[11] = {
	'i', 'n', 'v', 'a', 'l', 'i', 'd', 'c', 'r', 'c', '\0'
};

static char emptychecksum[11] = {0};

int hdmitx_set_uevent(enum hdmitx_event type, int val)
{
	char env[MAX_UEVENT_LEN];
	struct hdmitx_uevent *event = hdmi_events;
	struct hdmitx_dev *hdev = &hdmitx_device;
	char *envp[2];
	int ret = -1;

	for (event = hdmi_events; event->type != HDMITX_NONE_EVENT; event++) {
		if (type == event->type)
			break;
	}
	if (event->type == HDMITX_NONE_EVENT)
		return ret;
	if (event->state == val)
		return ret;

	event->state = val;
	memset(env, 0, sizeof(env));
	envp[0] = env;
	envp[1] = NULL;
	snprintf(env, MAX_UEVENT_LEN, "%s%d", event->env, val);

	ret = kobject_uevent_env(&hdev->hdtx_dev->kobj, KOBJ_CHANGE, envp);
	/* pr_info("%s[%d] %s %d\n", __func__, __LINE__, env, ret); */
	return ret;
}

/* There are 3 callback functions for front HDR/DV/HDR10+ modules to notify
 * hdmi drivers to send out related HDMI infoframe
 * hdmitx_set_drm_pkt() is for HDR 2084 SMPTE, HLG, etc.
 * hdmitx_set_vsif_pkt() is for DV
 * hdmitx_set_hdr10plus_pkt is for HDR10+
 * Front modules may call the 2nd, and next call the 1st, and the realted flags
 * are remained the same. So, add hdr_status_pos and place it in the above 3
 * functions to record the position.
 */
int hdr_status_pos;

static inline void hdmitx_notify_hpd(int hpd, void *p)
{
	if (hpd)
		hdmitx_event_notify(HDMITX_PLUG, p);
	else
		hdmitx_event_notify(HDMITX_UNPLUG, NULL);
}
#ifdef CONFIG_AMLOGIC_LEGACY_EARLY_SUSPEND
#include <linux/amlogic/pm.h>
static void hdmitx_early_suspend(struct early_suspend *h)
{
	struct hdmitx_dev *phdmi = (struct hdmitx_dev *)h->param;
	struct hdmitx_dev *hdev = phdmi;
	bool need_rst_ratio = hdmitx_find_vendor_ratio(hdev);
	unsigned int mute_us =
		hdev->debug_param.avmute_frame * hdmitx_get_frame_duration();

	phdmi->ready = 0;
	phdmi->hpd_lock = 1;
	hdmitx_cancel_dv_reconnect(hdev);
	hdmitx_hdr_prearm_close(hdev);
	hdev->hwop.cntlmisc(hdev, MISC_SUSFLAG, 1);
	usleep_range(10000, 10010);
	phdmi->hwop.cntlmisc(phdmi, MISC_AVMUTE_OP, SET_AVMUTE);
	/* delay 100ms after avmute is a empirical value,
	 * mute_us is for debug, at least 16ms for 60fps
	 */
	if (hdev->debug_param.avmute_frame > 0)
		msleep(mute_us / 1000);
	else
		msleep(100);
	pr_info(SYS "HDMITX: Early Suspend\n");
	phdmi->hwop.cntl((struct hdmitx_dev *)h->param,
		HDMITX_EARLY_SUSPEND_RESUME_CNTL, HDMITX_EARLY_SUSPEND);
	phdmi->cur_VIC = HDMI_Unknown;
	phdmi->output_blank_flag = 0;
	phdmi->hwop.cntlddc(phdmi, DDC_HDCP_MUX_INIT, 1);
	phdmi->hwop.cntlddc(phdmi, DDC_HDCP_OP, HDCP14_OFF);
	hdmitx_set_drm_pkt(NULL);
	hdmitx_set_vsif_pkt(0, 0, NULL, true);
	hdmitx_set_hdr10plus_pkt(0, NULL);
	clear_rx_vinfo(hdev);
	hdmitx_edid_clear(hdev);
	hdmitx_edid_ram_buffer_clear(hdev);
	edidinfo_detach_to_vinfo(hdev);
	extcon_set_state_sync(hdmitx_extcon_power, EXTCON_DISP_HDMI,
			      HDMI_SUSPEND);
	hdmitx_set_uevent(HDMITX_HDCPPWR_EVENT, HDMI_SUSPEND);
	extcon_set_state_sync(hdmitx_extcon_audio, EXTCON_DISP_HDMI, 0);
	hdmitx_set_uevent(HDMITX_AUDIO_EVENT, 0);
	phdmi->hwop.cntlconfig(&hdmitx_device, CONF_CLR_AVI_PACKET, 0);
	phdmi->hwop.cntlconfig(&hdmitx_device, CONF_CLR_VSDB_PACKET, 0);
	/*close vpu clk*/
	if (phdmi->hdmitx_clk_tree.hdmi_clk_vapb != NULL)
		clk_disable_unprepare(phdmi->hdmitx_clk_tree.hdmi_clk_vapb);
	if (phdmi->hdmitx_clk_tree.hdmi_clk_vpu != NULL)
		clk_disable_unprepare(phdmi->hdmitx_clk_tree.hdmi_clk_vpu);
	/* for huawei TV, it will display green screen pattern under
	 * 4k50/60hz y420 deep color when receive amvute. After disable
	 * phy of box, TV will continue mute and stay in still frame
	 * mode for a few frames, if it receives scdc clk raito change
	 * during this period, it may recognize it as signal unstable
	 * instead of no signal, and keep mute pattern for several
	 * seconds. Here keep hdmi output disabled for a few frames
	 * so let TV exit its still frame mode and not show pattern
	 */
	if (need_rst_ratio) {
		usleep_range(120000, 120010);
		hdev->hwop.cntlddc(hdev, DDC_SCDC_DIV40_SCRAMB, 0);
	}
	/* enable hpd event to get EDID, because phy addr
	 * needs to be updated for CEC under early suspend. meanwhile
	 * systemcontrol not respond hpd event under early suspend
	 * so that hdmitx output will keep disabled.
	 */
	phdmi->hpd_lock = 0;
}

static int hdmitx_is_hdmi_vmode(char *mode_name)
{
	enum hdmi_vic vic = hdmitx_edid_vic_tab_map_vic(mode_name);

	if (vic == HDMI_Unknown)
		return 0;

	return 1;
}

static void hdmitx_late_resume(struct early_suspend *h)
{
	const struct vinfo_s *info = hdmitx_get_current_vinfo();
	struct hdmitx_dev *phdmi = (struct hdmitx_dev *)h->param;
	bool restored, pending;

	/*open vpu clk*/
	if (phdmi->hdmitx_clk_tree.hdmi_clk_vapb != NULL)
		clk_prepare_enable(phdmi->hdmitx_clk_tree.hdmi_clk_vapb);

	if (phdmi->hdmitx_clk_tree.hdmi_clk_vpu != NULL)
		clk_prepare_enable(phdmi->hdmitx_clk_tree.hdmi_clk_vpu);

	/* hdmi_wq is not freezable, so an HPD pulse latched during suspend
	 * runs the plugin work during device resume, usually before this
	 * handler. Setting up that live link again (fake HPLL on the running
	 * PHY, modeset, controller reset) can leave HDMI 2.0 sinks in
	 * scrambled modes without signal. Keep an output set up during this
	 * wake, and leave the setup to plugin work that is still pending.
	 * Hold setclk_mutex until the fallback is done, so the plugin work
	 * cannot set the mode in between.
	 */
	mutex_lock(&setclk_mutex);
	restored = phdmi->ready && phdmi->cur_VIC != HDMI_Unknown &&
		   phdmi->cur_VIC != HDMI_VIC_FAKE &&
		   hdmitx_setup_gen == READ_ONCE(hdmitx_wake_gen) &&
		   phdmi->hwop.cntlmisc(phdmi, MISC_HPD_GPI_ST, 0);
	pending = !restored && (phdmi->hdmitx_event & HDMI_TX_HPD_PLUGIN);
	if (restored)
		pr_info(SYS "late resume: keep output set since wake, VIC %d\n",
			phdmi->cur_VIC);
	else if (pending)
		pr_info(SYS "late resume: leave setup to pending plugin\n");

	if (!restored && info && (hdmitx_is_hdmi_vmode(info->name) == 1))
		phdmi->hwop.cntlmisc(&hdmitx_device, MISC_HPLL_FAKE, 0);

	phdmi->hpd_lock = 0;

	/* update status for hpd and switch/state */
	hdmitx_device.hpd_state = !!(hdmitx_device.hwop.cntlmisc(&hdmitx_device,
		MISC_HPD_GPI_ST, 0));
	if (hdmitx_device.hpd_state)
		hdmitx_device.already_used = 1;

	pr_info("hdmitx hpd state: %d\n", hdmitx_device.hpd_state);

	/*force to get EDID after resume for Amplifer Power case*/
	if (hdmitx_device.hpd_state && !restored && !pending)
		hdmitx_get_edid(phdmi);
	hdmitx_notify_hpd(hdmitx_device.hpd_state,
			  hdmitx_device.edid_parsing ?
			  hdmitx_device.edid_ptr : NULL);

	if (!restored && !pending) {
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AUDIO_MUTE_OP, AUDIO_MUTE);
		set_disp_mode_auto_locked();
	}

	extcon_set_state_sync(hdmitx_extcon_hdmi, EXTCON_DISP_HDMI,
		hdmitx_device.hpd_state);
	hdmitx_set_uevent(HDMITX_HPD_EVENT, hdmitx_device.hpd_state);
	extcon_set_state_sync(hdmitx_extcon_power, EXTCON_DISP_HDMI,
			      HDMI_WAKEUP);
	hdmitx_set_uevent(HDMITX_HDCPPWR_EVENT, HDMI_WAKEUP);
	extcon_set_state_sync(hdmitx_extcon_audio, EXTCON_DISP_HDMI,
		hdmitx_device.hpd_state);
	hdmitx_set_uevent(HDMITX_AUDIO_EVENT, hdmitx_device.hpd_state);

	pr_info("amhdmitx: late resume module %d\n", __LINE__);
	/* The controller reset would disturb the link kept above. */
	if (!restored)
		phdmi->hwop.cntl((struct hdmitx_dev *)h->param,
			HDMITX_EARLY_SUSPEND_RESUME_CNTL, HDMITX_LATE_RESUME);
	mutex_unlock(&setclk_mutex);
	phdmi->hwop.cntlmisc(phdmi, MISC_SUSFLAG, 0);
	pr_info(SYS "HDMITX: Late Resume\n");
}

static void hdmitx_syscore_resume(void)
{
	hdmitx_hdr_link_changed(&hdmitx_device);
	WRITE_ONCE(hdmitx_wake_gen, hdmitx_wake_gen + 1);
}

static struct syscore_ops hdmitx_syscore_ops = {
	.resume = hdmitx_syscore_resume,
};

/* Set avmute_set signal to HDMIRX */
static int hdmitx_reboot_notifier(struct notifier_block *nb,
	unsigned long action, void *data)
{
	struct hdmitx_dev *hdev = container_of(nb, struct hdmitx_dev, nb);
	unsigned int mute_us =
		hdev->debug_param.avmute_frame * hdmitx_get_frame_duration();

	hdev->ready = 0;
	/* Suppress HPD events during reboot/shutdown to prevent the
	 * plugin handler from starting a mode reinitialization that
	 * races with driver teardown and causes a deadlock.
	 */
	hdev->hpd_lock = 1;
	cancel_delayed_work_sync(&hdev->work_hpd_plugin);
	cancel_delayed_work_sync(&hdev->work_hpd_plugout);
	hdmitx_close_hdr_work(hdev);
	hdmitx_cancel_dv_reconnect(hdev);
	hdev->hwop.cntlmisc(hdev, MISC_AVMUTE_OP, SET_AVMUTE);
	if (hdev->debug_param.avmute_frame > 0)
		msleep(mute_us / 1000);
	else
		msleep(100);
	hdev->hwop.cntlmisc(hdev, MISC_TMDS_PHY_OP, TMDS_PHY_DISABLE);
	hdev->hwop.cntl(hdev, HDMITX_EARLY_SUSPEND_RESUME_CNTL,
		HDMITX_EARLY_SUSPEND);

	return NOTIFY_OK;
}

static struct early_suspend hdmitx_early_suspend_handler = {
	.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN - 10,
	.suspend = hdmitx_early_suspend,
	.resume = hdmitx_late_resume,
	.param = &hdmitx_device,
};
#endif

#define INIT_FLAG_VDACOFF		0x1
	/* unplug powerdown */
#define INIT_FLAG_POWERDOWN	  0x2

#define INIT_FLAG_NOT_LOAD 0x80

static unsigned char init_flag;
#undef DISABLE_AUDIO

int get_cur_vout_index(void)
/*
 * return value: 1, vout; 2, vout2;
 */
{
	int vout_index = 1;
	return vout_index;
}

static bool hdmitx_native_dv_tunnel(const struct hdmitx_dev *hdev)
{
	return !xbmc_dv_non_ipt &&
		(hdev->hdmi_current_eotf_type == EOTF_T_DOLBYVISION ||
		 hdev->hdmi_current_eotf_type == EOTF_T_LL_MODE ||
		 hdev->hdmi_current_eotf_type == EOTF_T_DV_AHEAD);
}

/* A Y420VDB advertises only the offset VIC. A capability map adds the
 * offset VIC alongside the normal one. dc_cap alone cannot tell them apart.
 * Keep fmt_attr as the user's preference for the next timing or receiver.
 */
static enum hdmi_vic hdmitx_apply_edid_color(struct hdmitx_dev *hdev,
					    enum hdmi_vic vic)
{
	const struct rx_cap *rx = &hdev->rxcap;
	struct hdmi_format_para *p = hdev->para, *target;
	enum hdmi_vic base = vic & HDMITX_VIC_MASK;
	enum hdmi_vic y420 = base + HDMITX_VIC420_OFFSET;
	enum hdmi_color_depth depth = p->cd;
	enum hdmi_color_space cs = p->cs;
	enum hdmi_vic output;
	unsigned int max_khz, pixel_khz, i;
	bool has_base = false, has_420 = false, fits_base, can_422;

	if (!hdev->edid_parsing || vic == HDMI_Unknown ||
	    vic >= HDMITX_VIC420_FAKE_OFFSET)
		return vic;

	for (i = 0; i < rx->VIC_count && i < VIC_MAX_NUM; i++) {
		if (rx->VIC[i] == base)
			has_base = true;
		if (rx->VIC[i] == y420)
			has_420 = true;
	}
	if (!has_base && !has_420)
		return vic;

	pixel_khz = p->tmds_clk;
	max_khz = (rx->Max_TMDS_Clock2 ? rx->Max_TMDS_Clock2 :
		   rx->Max_TMDS_Clock1) * 5000;
	fits_base = has_base && (!max_khz || pixel_khz <= max_khz);
	can_422 = fits_base && (rx->native_Mode & BIT(4));

	/* A retained 420 suffix can belong to the previous sink or colour
	 * preference. Re-evaluate an explicit preference against this receiver
	 * at this timing.
	 */
	if (vic == y420 && cs == COLORSPACE_YUV420 && fits_base) {
		if (strstr(hdev->fmt_attr, "rgb"))
			cs = COLORSPACE_RGB444;
		else if (can_422 && strstr(hdev->fmt_attr, "422"))
			cs = COLORSPACE_YUV422;
		else if (strstr(hdev->fmt_attr, "444"))
			cs = COLORSPACE_YUV444;
	}

	if (has_420 && (!has_base || cs == COLORSPACE_YUV420 ||
			(cs == COLORSPACE_YUV422 && !can_422))) {
		output = y420;
		cs = COLORSPACE_YUV420;
		/* The TX PLL supports 8/10/12 bpc. TMDS = pixel clock * bpc / 16. */
		if (!strstr(hdev->fmt_attr, "bit"))
			depth = COLORDEPTH_36B;
		if (depth >= COLORDEPTH_36B && rx->dc_36bit_420 &&
		    pixel_khz * 3 <= max_khz * 4)
			depth = COLORDEPTH_36B;
		else if (depth >= COLORDEPTH_30B && rx->dc_30bit_420 &&
			 pixel_khz * 5 <= max_khz * 8)
			depth = COLORDEPTH_30B;
		else
			depth = COLORDEPTH_24B;
	} else {
		output = base;
		/* A new receiver may only advertise the base VIC while the
		 * active timing still has the previous receiver's 420 suffix.
		 */
		if (cs == COLORSPACE_YUV420)
			cs = can_422 ? COLORSPACE_YUV422 : COLORSPACE_RGB444;
		if (cs == COLORSPACE_YUV422 && !(rx->native_Mode & BIT(4)))
			cs = COLORSPACE_RGB444;
		if (cs == COLORSPACE_RGB444 && cs != p->cs)
			depth = COLORDEPTH_24B;
	}

	if (vic == output && p->vic == output && p->cs == cs && p->cd == depth)
		return vic;
	target = hdmi_get_fmt_paras(output);
	if (target->vic != output)
		return vic;
	target->cr = p->cr;
	target->cs = cs;
	target->cd = depth;
	hdev->para = target;
	return output;
}

/* HDMI 2.0 TX ceiling: 600 MHz TMDS character rate, 18 Gbit/s. */
#define HDMITX_MAX_TMDS_KHZ 600000

/* 4:2:2 always uses 24-bit pixels. 4:2:0 sends two pixels per character. */
static unsigned int hdmitx_tmds_khz(unsigned int pixel_khz,
				    enum hdmi_color_space cs,
				    enum hdmi_color_depth cd)
{
	unsigned int bpc;

	if (cs == COLORSPACE_YUV422)
		return pixel_khz;
	switch (cd) {
	case COLORDEPTH_30B:
		bpc = 10;
		break;
	case COLORDEPTH_36B:
		bpc = 12;
		break;
	case COLORDEPTH_48B:
		bpc = 16;
		break;
	default:
		bpc = 8;
		break;
	}
	if (cs == COLORSPACE_YUV420)
		return pixel_khz * bpc / 16;
	return pixel_khz * bpc / 8;
}

/* The lower of the TX ceiling and the receiver's advertised limit. */
static unsigned int hdmitx_max_tmds_khz(const struct hdmitx_dev *hdev)
{
	const struct rx_cap *rx = &hdev->rxcap;
	unsigned int rx_khz = (rx->Max_TMDS_Clock2 ? rx->Max_TMDS_Clock2 :
			       rx->Max_TMDS_Clock1) * 5000;

	if (hdev->edid_parsing && rx_khz && rx_khz < HDMITX_MAX_TMDS_KHZ)
		return rx_khz;
	return HDMITX_MAX_TMDS_KHZ;
}

/* Lower a colour request to max_khz, or leave it alone and return false.
 * 4:4:4 with an explicit depth keeps that depth, up to 12-bit, in 4:2:2 when
 * the receiver accepts 4:2:2, so 12-bit 4:2:2 is the 2160p50/60 ceiling. Any
 * other request keeps its chroma at a lower depth.
 */
static bool hdmitx_fit_tmds(const struct hdmitx_dev *hdev, unsigned int max_khz,
			    enum hdmi_color_space *cs, enum hdmi_color_depth *cd)
{
	const unsigned int pixel_khz = hdev->para->tmds_clk;
	enum hdmi_color_space fit_cs = *cs;
	enum hdmi_color_depth fit_cd = *cd;

	if (fit_cs == COLORSPACE_YUV444 && strstr(hdev->fmt_attr, "bit") &&
	    hdev->edid_parsing && (hdev->rxcap.native_Mode & BIT(4)) &&
	    hdmitx_tmds_khz(pixel_khz, COLORSPACE_YUV422, fit_cd) <= max_khz) {
		/* 4:2:2 carries at most 12 bits per component. */
		fit_cs = COLORSPACE_YUV422;
		if (fit_cd > COLORDEPTH_36B)
			fit_cd = COLORDEPTH_36B;
	}
	while (fit_cd > COLORDEPTH_24B &&
	       hdmitx_tmds_khz(pixel_khz, fit_cs, fit_cd) > max_khz)
		fit_cd--;
	if (hdmitx_tmds_khz(pixel_khz, fit_cs, fit_cd) > max_khz)
		return false;
	*cs = fit_cs;
	*cd = fit_cd;
	return true;
}

/* Keep ordinary output within the receiver's TMDS limit. Where no colour
 * reaches that limit, as at 2160p60 on an HDMI 1.4 receiver, still keep the
 * TX within the 18 Gbit/s it can generate. fmt_attr stays the user's
 * preference.
 */
static void hdmitx_fit_tmds_budget(struct hdmitx_dev *hdev)
{
	struct hdmi_format_para *p = hdev->para;
	const unsigned int max_khz = hdmitx_max_tmds_khz(hdev);
	const unsigned int need_khz = hdmitx_tmds_khz(p->tmds_clk, p->cs, p->cd);
	enum hdmi_color_space cs = p->cs;
	enum hdmi_color_depth cd = p->cd;

	if (need_khz <= max_khz)
		return;
	if (!hdmitx_fit_tmds(hdev, max_khz, &cs, &cd) &&
	    (need_khz <= HDMITX_MAX_TMDS_KHZ ||
	     !hdmitx_fit_tmds(hdev, HDMITX_MAX_TMDS_KHZ, &cs, &cd))) {
		pr_info("hdmitx: VIC %d needs %u kHz TMDS, above the %u kHz limit, and no colour fits\n",
			p->vic, need_khz, max_khz);
		return;
	}
	p->cs = cs;
	p->cd = cd;
	pr_info("hdmitx: VIC %d needs %u kHz TMDS, above the %u kHz limit: sending %s,%s at %u kHz\n",
		p->vic, need_khz, max_khz, hdmi_get_str_cs(p),
		hdmi_get_str_cd(p), hdmitx_tmds_khz(p->tmds_clk, cs, cd));
}

/* The low-latency Dolby Vision 4:4:4 tunnel carries 12-bit YCbCr. Where that
 * exceeds the TMDS limit, such as at 2160p50/60, use the 4:2:2 12-bit tunnel:
 * the Dolby Vision core output is the same for both.
 */
static enum mode_type hdmitx_fit_dv_tunnel(const struct hdmitx_dev *hdev,
					   enum mode_type tunnel)
{
	if (tunnel == YUV444_10_12BIT &&
	    hdmitx_tmds_khz(hdev->para->tmds_clk, COLORSPACE_YUV444,
			    COLORDEPTH_36B) > hdmitx_max_tmds_khz(hdev))
		return YUV422_BIT12;
	return tunnel;
}

/* No Dolby Vision tunnel is 4:2:0, but the mode name or fmt_attr can still ask
 * for it. The 4:2:0 VIC halves the HDMI pixel clock, so send the tunnel on the
 * normal VIC, unless the receiver only lists the timing in 4:2:0.
 */
static enum hdmi_vic hdmitx_dv_tunnel_vic(const struct hdmitx_dev *hdev,
					  enum hdmi_vic vic)
{
	const struct rx_cap *rx = &hdev->rxcap;
	enum hdmi_vic base = vic & HDMITX_VIC_MASK;
	unsigned int i;

	if (vic < HDMITX_VIC420_OFFSET || vic >= HDMITX_VIC420_FAKE_OFFSET)
		return vic;
	if (!hdev->edid_parsing)
		return base;
	for (i = 0; i < rx->VIC_count && i < VIC_MAX_NUM; i++) {
		if (rx->VIC[i] == base)
			return base;
	}
	return vic;
}

static  int  set_disp_mode(const char *mode)
{
	int ret =  -1;
	enum hdmi_vic vic = HDMI_1080p60;
	struct hdmi_format_para *para = NULL;
	struct hdmitx_dev *hdev = &hdmitx_device;

	hdmitx_hdr_transport_untrusted(hdev);
	para = hdmi_get_fmt_name(mode, hdev->fmt_attr);
	hdev->para = para;

	vic = hdmitx_edid_get_VIC(&hdmitx_device, mode, 1);
	if (strncmp(mode, "2160p30hz", strlen("2160p30hz")) == 0)
		vic = HDMI_4k2k_30;
	else if (strncmp(mode, "2160p25hz", strlen("2160p25hz")) == 0)
		vic = HDMI_4k2k_25;
	else if (strncmp(mode, "2160p24hz", strlen("2160p24hz")) == 0)
		vic = HDMI_4k2k_24;
	else if (strncmp(mode, "smpte24hz", strlen("smpte24hz")) == 0)
		vic = HDMI_4k2k_smpte_24;
	else
		;/* nothing */

	if (strncmp(mode, "1080p60hz", strlen("1080p60hz")) == 0)
		vic = HDMI_1080p60;
	if (strncmp(mode, "1080p50hz", strlen("1080p50hz")) == 0)
		vic = HDMI_1080p50;

	hdmitx_device.cur_VIC = HDMI_Unknown;
	WRITE_ONCE(hdmitx_wire_cs, -1);
	if (!hdmitx_native_dv_tunnel(hdev)) {
		vic = hdmitx_apply_edid_color(hdev, vic);
		hdmitx_fit_tmds_budget(hdev);
	}
	ret = hdmitx_set_display(&hdmitx_device, vic);
	if (ret >= 0) {
		hdmitx_device.hwop.cntl(&hdmitx_device,
			HDMITX_AVMUTE_CNTL, AVMUTE_CLEAR);
		hdmitx_device.cur_VIC = vic;
		hdmitx_wire_cs_applied(&hdmitx_device);
		hdmitx_device.audio_param_update_flag = 1;
		hdmitx_device.auth_process_timer = AUTH_PROCESS_TIME;
	}

	if (hdmitx_device.cur_VIC == HDMI_Unknown) {
		if (hdmitx_device.hpdmode == 2) {
			/* edid will be read again when hpd is muxed and
			 * it is high
			 */
			hdmitx_edid_clear(&hdmitx_device);
			hdmitx_device.mux_hpd_if_pin_high_flag = 0;
		}
		if (hdmitx_device.hwop.cntl) {
			hdmitx_device.hwop.cntl(&hdmitx_device,
				HDMITX_HWCMD_TURNOFF_HDMIHW,
				(hdmitx_device.hpdmode == 2)?1:0);
		}
	}
	return ret;
}

static void hdmitx_pre_display_init(void)
{
	hdmitx_device.cur_VIC = HDMI_Unknown;
	hdmitx_device.auth_process_timer = AUTH_PROCESS_TIME;
	hdmitx_device.hwop.cntlconfig(&hdmitx_device,
		CONF_AUDIO_MUTE_OP, AUDIO_MUTE);
	hdmitx_device.hwop.cntlddc(&hdmitx_device, DDC_HDCP_MUX_INIT, 1);
	hdmitx_device.hwop.cntlddc(&hdmitx_device, DDC_HDCP_OP, HDCP14_OFF);
	/* msleep(10); */
	hdmitx_device.hwop.cntlmisc(&hdmitx_device, MISC_TMDS_PHY_OP,
		TMDS_PHY_DISABLE);
	hdmitx_device.hwop.cntlconfig(&hdmitx_device,
		CONF_CLR_AVI_PACKET, 0);
	hdmitx_device.hwop.cntlconfig(&hdmitx_device,
		CONF_CLR_VSDB_PACKET, 0);
}

/*
 * The modeset's own TMDS PHY disable is one link edge belonging to the
 * transaction it commits. Adopt exactly that edge; any earlier or concurrent
 * HPD/EDID edge still leaves the commit's link snapshot stale.
 */
static int hdmitx_hdr_pre_display_init(struct hdmitx_dev *hdev, int link)
{
	int before = atomic_read(&hdev->hdr_bypass.link_gen);

	hdmitx_pre_display_init();
	if (before == link && before != INT_MAX &&
	    atomic_read(&hdev->hdr_bypass.link_gen) == before + 1)
		return before + 1;
	return link;
}

/* fr_tab[]
 * 1080p24hz, 24:1
 * 1080p23.976hz, 2997:125
 * 25/50/100/200hz, no change
 */
static struct frac_rate_table fr_tab[] = {
	{"24hz", 24, 1, 2997, 125},
	{"30hz", 30, 1, 2997, 100},
	{"60hz", 60, 1, 2997, 50},
	{"120hz", 120, 1, 2997, 25},
	{"240hz", 120, 1, 5994, 25},
	{NULL},
};

static void recalc_vinfo_sync_duration(struct vinfo_s *info, unsigned int frac)
{
	struct frac_rate_table *fr = &fr_tab[0];

	pr_info(SYS "recalc before %s %d %d, frac %d\n", info->name,
		info->sync_duration_num, info->sync_duration_den, info->frac);

	while (fr->hz) {
		if (strstr(info->name, fr->hz)) {
			if (frac) {
				info->sync_duration_num = fr->sync_num_dec;
				info->sync_duration_den = fr->sync_den_dec;
				info->frac = 1;
			} else {
				info->sync_duration_num = fr->sync_num_int;
				info->sync_duration_den = fr->sync_den_int;
				info->frac = 0;
			}
			break;
		}
		fr++;
	}

	pr_info(SYS "recalc after %s %d %d, frac %d\n", info->name,
		info->sync_duration_num, info->sync_duration_den, info->frac);
}

static void hdmi_physical_size_update(struct hdmitx_dev *hdev)
{
	unsigned int width, height;
	struct vinfo_s *info = NULL;

	info = hdmitx_get_current_vinfo();
	if ((info == NULL) || (info->name == NULL)) {
		pr_info(SYS "cann't get valid mode\n");
		return;
	}

	if (info->mode == VMODE_HDMI) {
		width = hdev->rxcap.physical_width;
		height = hdev->rxcap.physical_height;
		if ((width == 0) || (height == 0)) {
			info->screen_real_width = info->aspect_ratio_num;
			info->screen_real_height = info->aspect_ratio_den;
		} else {
			info->screen_real_width = width;
			info->screen_real_height = height;
		}
		pr_info(SYS "update physical size: %d %d\n",
			info->screen_real_width, info->screen_real_height);
	}

}

static void hdrinfo_to_vinfo(struct vinfo_s *info, struct hdmitx_dev *hdev)
{
	memcpy(&info->hdr_info, &hdev->rxcap.hdr_info, sizeof(struct hdr_info));
	info->hdr_info.colorimetry_support = hdev->rxcap.colorimetry_data;
	pr_info(SYS "update rx hdr info %x\n",
		info->hdr_info.hdr_support);
}

static void rxlatency_to_vinfo(struct vinfo_s *info, struct rx_cap *rx)
{
	if (!info || !rx)
		return;
	info->rx_latency.vLatency = rx->vLatency;
	info->rx_latency.aLatency = rx->aLatency;
	info->rx_latency.i_vLatency = rx->i_vLatency;
	info->rx_latency.i_aLatency = rx->i_aLatency;
}

static void edidinfo_attach_to_vinfo(struct hdmitx_dev *hdev)
{
	struct vinfo_s *info = NULL;

	/* get current vinfo */
	info = hdmitx_get_current_vinfo();
	if ((info == NULL) || (info->name == NULL))
		return;

	if ((strncmp(info->name, "480cvbs", 7) == 0) ||
		(strncmp(info->name, "576cvbs", 7) == 0) ||
		(strncmp(info->name, "null", 4) == 0))
		return;

	hdrinfo_to_vinfo(info, hdev);
	rxlatency_to_vinfo(info, &hdev->rxcap);
	hdmitx_vdev.dv_info = &hdmitx_device.rxcap.dv_info;
}

static void edidinfo_detach_to_vinfo(struct hdmitx_dev *hdev)
{
	struct vinfo_s *info = NULL;

	/* get current vinfo */
	info = hdmitx_get_current_vinfo();
	if ((info == NULL) || (info->name == NULL))
		return;

	edidinfo_attach_to_vinfo(hdev);
	hdmitx_vdev.dv_info = &dv_dummy;
}

struct hdmitx_same_mode {
	bool valid;
	int hw_gen, link_gen;
	unsigned int wake_gen;
	struct hdmi_format_para *para;
	enum hdmi_vic vic;
	unsigned int frac, phy, req_cs, req_cd, cs, cd, cr;
	unsigned int num, den, clock, sspll;
};

/*
 * Default-off: let an attr "now" refresh skip the modeset when the last
 * modeset's transport is provably unchanged. All protected by setclk_mutex.
 */
static bool seamless_mode_refresh;
static struct hdmitx_same_mode hdmitx_same_mode;
static unsigned int same_mode_last, same_mode_refreshes, same_mode_modesets;
/* Plugin work publishes hpd_state after its modeset, under setclk_mutex. */
static bool hdmitx_same_mode_plugin;

static unsigned int hdmitx_same_mode_mismatch(struct hdmitx_dev *hdev,
	const struct hdmitx_same_mode *s, bool same_mode_ok, bool was_ready,
	struct hdmi_format_para *para, enum hdmi_vic vic,
	struct vinfo_s *info, unsigned int gen)
{
	return !READ_ONCE(seamless_mode_refresh) << 0 | !same_mode_ok << 1 |
		!s->valid << 2 | !was_ready << 3 | !hdev->hpd_state << 4 |
		(s->hw_gen != atomic_read(&hdmitx_same_mode_hw_gen)) << 5 |
		(s->link_gen != atomic_read(&hdev->hdr_bypass.link_gen)) << 6 |
		(s->wake_gen != gen || hdmitx_setup_gen != gen) << 7 |
		(vic == HDMI_Unknown || s->vic != vic ||
		 hdev->cur_VIC != vic) << 8 |
		(!hdev->cur_video_param ||
		 hdev->cur_video_param->VIC != vic) << 9 |
		(!para || s->para != para) << 10 |
		(s->frac != hdev->frac_rate_policy ||
		 s->phy != hdev->phy_idx || s->sspll != hdev->sspll) << 11 |
		(para && (s->req_cs != para->cs || s->req_cd != para->cd ||
			  s->cr != para->cr)) << 12 |
		(s->num != info->sync_duration_num ||
		 s->den != info->sync_duration_den ||
		 s->clock != info->video_clk) << 13 |
		(hdev->flag_3dfp || hdev->flag_3dtb || hdev->flag_3dss) << 14;
}

/* hw_gen is sampled after the modeset, so its own bumps are absorbed. */
static void hdmitx_same_mode_record(struct hdmitx_dev *hdev,
	struct vinfo_s *info, unsigned int gen, int link,
	unsigned int req_cs, unsigned int req_cd)
{
	struct hdmitx_same_mode *s = &hdmitx_same_mode;
	struct hdmi_format_para *p = hdev->para;

	if (!p || !hdev->cur_video_param || hdev->cur_VIC == HDMI_Unknown ||
	    hdev->cur_video_param->VIC != hdev->cur_VIC ||
	    (!hdev->hpd_state && !hdmitx_same_mode_plugin) ||
	    link != atomic_read(&hdev->hdr_bypass.link_gen) ||
	    hdev->flag_3dfp || hdev->flag_3dtb || hdev->flag_3dss)
		return;
	s->hw_gen = atomic_read(&hdmitx_same_mode_hw_gen);
	s->link_gen = link;
	s->wake_gen = gen;
	s->para = p;
	s->vic = hdev->cur_VIC;
	s->frac = hdev->frac_rate_policy;
	s->phy = hdev->phy_idx;
	s->sspll = hdev->sspll;
	s->req_cs = req_cs;
	s->req_cd = req_cd;
	s->cs = p->cs;
	s->cd = p->cd;
	s->cr = p->cr;
	s->num = info->sync_duration_num;
	s->den = info->sync_duration_den;
	s->clock = info->video_clk;
	s->valid = true;
}

static bool hdmitx_dv_core_enabled(void)
{
#ifdef CONFIG_AMLOGIC_MEDIA_ENHANCEMENT_DOLBYVISION
	return is_dolby_vision_enable();
#else
	return true;
#endif
}

static int __set_disp_mode_auto_locked(bool same_mode_ok)
{
	int ret =  -1;
	const unsigned int gen = READ_ONCE(hdmitx_wake_gen);

	struct vinfo_s *info = NULL;
	struct hdmitx_dev *hdev = &hdmitx_device;
	int link = atomic_read(&hdev->hdr_bypass.link_gen);
	struct hdmi_format_para *para = NULL;
	unsigned char mode[32];
	enum hdmi_vic vic = HDMI_Unknown;
	int colour_depths[] = { 8, 10, 12, 16 };
	char* colour_sampling[] = {"RGB","YUV422","YUV444","YUV420"};
	const struct hdmitx_same_mode snap = hdmitx_same_mode;
	const bool was_ready = hdev->ready;
	unsigned int req_cs, req_cd;

	hdmitx_same_mode.valid = false;
	hdmitx_hdr_transport_changed(hdev);
	memset(mode, 0, sizeof(mode));
	hdev->ready = 0;

	/* get current vinfo */
	info = hdmitx_get_current_vinfo();
	if ((info == NULL) || (info->name == NULL))
		return -1;

	pr_info(SYS "get current mode: %s\n", info->name);

	/*update hdmi checksum to vout*/
	memcpy(info->hdmichecksum, hdev->rxcap.chksum, 10);

	hdmi_physical_size_update(hdev);

	/* If info->name equals to cvbs, then set mode to I mode to hdmi
	 */
	if ((strncmp(info->name, "480cvbs", 7) == 0) ||
		(strncmp(info->name, "576cvbs", 7) == 0) ||
		(strncmp(info->name, "ntsc_m", 6) == 0) ||
		(strncmp(info->name, "pal_m", 5) == 0) ||
		(strncmp(info->name, "pal_n", 5) == 0) ||
		(strncmp(info->name, "panel", 5) == 0) ||
		(strncmp(info->name, "null", 4) == 0)) {
		pr_info(SYS "%s not valid hdmi mode\n", info->name);
		hdev->hwop.cntlconfig(hdev, CONF_CLR_AVI_PACKET, 0);
		hdev->hwop.cntlconfig(hdev, CONF_CLR_VSDB_PACKET, 0);
		hdev->hwop.cntlmisc(hdev, MISC_TMDS_PHY_OP, TMDS_PHY_DISABLE);
		hdev->para = hdmi_get_fmt_name("invalid", hdev->fmt_attr);
		if (hdev->cedst_policy)
			cancel_delayed_work(&hdev->work_cedst);
		return -1;
	}
	strncpy(mode, info->name, sizeof(mode));
	mode[31] = '\0';
	if (strstr(mode, "fp")) {
		int i = 0;

		for (; mode[i]; i++) {
			if ((mode[i] == 'f') && (mode[i + 1] == 'p')) {
				/* skip "f", 1080fp60hz -> 1080p60hz */
				do {
					mode[i] = mode[i + 1];
					i++;
				} while (mode[i]);
				break;
			}
		}
	}

	/* In the file hdmi_common/hdmi_parameters.c,
	 * the data array all_fmt_paras[] treat 2160p60hz and 2160p60hz420
	 * as two different modes, such Scrambler
	 * So if node "attr" contains 420, need append 420 to mode.
	 */
	if (strstr(hdev->fmt_attr, "420")) {
		if (!strstr(mode, "420"))
			strncat(mode, "420", 3);
	}

	para = hdmi_get_fmt_name(mode, hdev->fmt_attr);
	hdev->para = para;
	vic = hdmitx_edid_get_VIC(hdev, mode, 1);

	pr_info("set_disp_mode_auto - eotf type [%d] tunnel mode [%d] vic [%d] cd [%d] cs [%s] force_422 [%d] dv_non_ipt [%d]\n",
		hdev->hdmi_current_eotf_type, hdev->hdmi_current_tunnel_mode, vic,
		colour_depths[para->cd - COLORDEPTH_24B], colour_sampling[para->cs],
		xbmc_aml_linux_force_422, xbmc_dv_non_ipt);

	// When DV is active but outputting non-IPT (HDR10/SDR), the EOTF may
	// still reflect the previous IPT mode (stale).  Treat it as non-DV so
	// the switch statements below apply normal colour params instead of
	// DV tunnel mode overrides.
	// Likewise once DV has been disabled: a DV->HDR10 VS10 switch never
	// sends a NULL DV VSIF, so the recorded EOTF can stay DV after Kodi
	// turns DV off and would otherwise force the RGB/444 8-bit tunnel.
	int effective_eotf = (xbmc_dv_non_ipt || !hdmitx_dv_core_enabled()) ?
		EOTF_T_NULL : hdev->hdmi_current_eotf_type;
	const bool dv_eff = effective_eotf == EOTF_T_DOLBYVISION ||
		effective_eotf == EOTF_T_LL_MODE ||
		effective_eotf == EOTF_T_DV_AHEAD;
	enum mode_type tunnel =
		hdmitx_fit_dv_tunnel(hdev, hdev->hdmi_current_tunnel_mode);

	// force colour subsampling when DV mode
	switch (effective_eotf) {
		case EOTF_T_DOLBYVISION:
		case EOTF_T_LL_MODE:
		case EOTF_T_DV_AHEAD:
			{
				int cs = para->cs;
				switch (tunnel) {
					case RGB_8BIT:
					case RGB_10_12BIT:
						para->cs = COLORSPACE_YUV444;
						break;
					case YUV422_BIT12:
						para->cs = COLORSPACE_YUV422;
						break;
					case YUV444_10_12BIT:
						para->cs = COLORSPACE_YUV444;
						break;
					default:
						break;
				}
				if (cs != para->cs)
					pr_info("hdmitx: display colour subsampling is forced to %s by Dolby Vision tunneling\n",
						colour_sampling[para->cs]);
			}
			break;
		default:
			break;
	}

	// parse and set maximum colourdepth given by edid
	// check for colour subsampling limit
	switch (effective_eotf) {
		case EOTF_T_DOLBYVISION:
		case EOTF_T_LL_MODE:
		case EOTF_T_DV_AHEAD:
			{
				const struct dv_info *dv_info = &hdev->rxcap.dv_info;
				int cd = para->cd;
				switch (tunnel) {
					case RGB_8BIT:
							para->cd = COLORDEPTH_24B;
						break;
					case RGB_10_12BIT:
					case YUV444_10_12BIT:
					{
						if (dv_info->ver == 2) {
							if ((dv_info->sup_10b_12b_444 == 1) && (xbmc_dv_vp == 0))
								para->cd = COLORDEPTH_30B;
							else if (((dv_info->sup_10b_12b_444 == 2) && (xbmc_dv_vp == 0)) || (xbmc_dv_vp == 4) || (xbmc_dv_vp == 5))
								para->cd = COLORDEPTH_36B;
						}
						break;
					}
					case YUV422_BIT12:
						para->cd = COLORDEPTH_36B;
						break;
					default:
						break;
				}

				if (cd != para->cd)
					pr_info("hdmitx: display colourdepth is forced to %d bits because of Dolby Vision sink capability\n",
						colour_depths[para->cd - COLORDEPTH_24B]);
			}
			break;
		default:
			if (strstr(hdev->fmt_attr,"bit") != NULL) {
				pr_info("hdmitx: display colourdepth is forced by attr to %d bits (VIC: %d)\n",
					colour_depths[para->cd - COLORDEPTH_24B], vic);
			} else {
				if (hdev->rxcap.ColorDeepSupport & 0x78 && hdev->para->cs != COLORSPACE_YUV420) {
					enum hdmi_color_depth cd;
					for (cd = COLORDEPTH_36B; cd >= COLORDEPTH_24B; cd--) {
						if (hdev->rxcap.ColorDeepSupport & (1 << (cd - 1))) {
							para->cd = cd;
							break;
						}
					}
				} else if (hdev->rxcap.hf_ieeeoui == HF_IEEEOUI) {
					if (hdev->rxcap.dc_36bit_420)
						para->cd = COLORDEPTH_36B;
					else if (hdev->rxcap.dc_30bit_420)
						para->cd = COLORDEPTH_30B;
					else
						para->cd = COLORDEPTH_24B;
				}

				switch (vic & 0xff) {
					case HDMI_3840x2160p50_16x9:
					case HDMI_3840x2160p60_16x9:
					case HDMI_4096x2160p50_256x135:
					case HDMI_4096x2160p60_256x135:
					case HDMI_3840x2160p50_64x27:
					case HDMI_3840x2160p60_64x27:
						if (para->cs == COLORSPACE_RGB444 || para->cs == COLORSPACE_YUV444)
						{
							para->cd = COLORDEPTH_24B;
							pr_info("hdmitx: display colourdepth is forced to %d bits because of current colour sampling\n",
								colour_depths[para->cd - COLORDEPTH_24B]);
						}
						break;
					default:
						break;
				break;
			}
			if (hdev->flag_3dfp) {
				para->cd = COLORDEPTH_24B;
				pr_info("hdmitx: display colourdepth is forced to %d bits because of 3dfp mode (VIC: %d)\n",
					colour_depths[para->cd - COLORDEPTH_24B], vic);
			} else
				pr_info("hdmitx: display colourdepth is auto set to %d bits (VIC: %d)\n",
					colour_depths[para->cd - COLORDEPTH_24B], vic);
		}
	}

	// Explicit 422 forcing takes priority over DV tunnel mode override.
	// This handles VS10 HDR10 output where the DV module is active but
	// outputs HDR10 format — the stale EOTF would otherwise force 444/8bit.
	if (xbmc_aml_linux_force_422) {
		para->cs = COLORSPACE_YUV422;
		para->cd = COLORDEPTH_36B;
	}

	/* Same DV decision as the tunnel overrides above: a stale DV EOTF with
	 * the DV core off must still get the EDID colour and TMDS budget fit.
	 */
	if (!dv_eff) {
		vic = hdmitx_apply_edid_color(hdev, vic);
		hdmitx_fit_tmds_budget(hdev);
		para = hdev->para;
	} else {
		vic = hdmitx_dv_tunnel_vic(hdev, vic);
	}

	pr_info("set_disp_mode_auto - cd [%d] cs [%s]\n",
		colour_depths[para->cd - COLORDEPTH_24B], colour_sampling[para->cs]);

	if (strncmp(info->name, "2160p30hz", strlen("2160p30hz")) == 0) {
		vic = HDMI_4k2k_30;
	} else if (strncmp(info->name, "2160p25hz",
		strlen("2160p25hz")) == 0) {
		vic = HDMI_4k2k_25;
	} else if (strncmp(info->name, "2160p24hz",
		strlen("2160p24hz")) == 0) {
		vic = HDMI_4k2k_24;
	} else if (strncmp(info->name, "smpte24hz",
		strlen("smpte24hz")) == 0)
		vic = HDMI_4k2k_smpte_24;
	else {
	/* nothing */
	}

	/*
	 * Compare after hdmitx_apply_edid_color()/hdmitx_fit_tmds_budget():
	 * the fit is a pure function of para, fmt_attr and the cached EDID
	 * (an EDID change bumps link_gen), so an unchanged request fits to
	 * the same cs/cd as the recorded modeset. The snapshot's cs/cd are
	 * what hdmitx_set_display() finally applied, including the DV tunnel
	 * fit, and are restored as-is on a refresh.
	 */
	req_cs = para->cs;
	req_cd = para->cd;
	same_mode_last = hdmitx_same_mode_mismatch(hdev, &snap, same_mode_ok,
		was_ready, para, vic, info, gen);
	if (!same_mode_last) {
		const bool dv = dv_eff;

		/* Re-apply what set_display resolved, e.g. an RGB-only sink. */
		para->cs = snap.cs;
		para->cd = snap.cd;
		/* The Dolby Vision driver owns VSIF and AVI while DV is active. */
		if (!dv) {
			unsigned long flags;

			/* Serialise AVI/packet RMWs with the vsync DRM writer. */
			spin_lock_irqsave(&hdev->edid_spinlock, flags);
			hdmitx_hw_same_mode_refresh(hdev);
			hdmitx_refresh_display_pkts(hdev, vic);
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		}
		hdev->cur_VIC = vic;
		hdmitx_wire_cs_applied(hdev);
		hdev->output_blank_flag = 1;
		hdev->ready = 1;
		edidinfo_attach_to_vinfo(hdev);
		memcpy(hdev->backup_fmt_attr, hdev->fmt_attr, 16);
		hdev->backup_frac_rate_policy = hdev->frac_rate_policy;
		hdev->backup_phy_idx = hdev->phy_idx;
		hdmitx_hdr_commit(hdev, 0, link);
		hdmitx_same_mode_record(hdev, info, gen, link, req_cs, req_cd);
		same_mode_refreshes++;
		pr_info("hdmitx: same-transport refresh (dv=%d)\n", dv);
		return 0;
	}
	same_mode_modesets++;
	hdmitx_hdr_prearm_abort(hdev);

	link = hdmitx_hdr_pre_display_init(hdev, link);

	hdev->cur_VIC = HDMI_Unknown;
	WRITE_ONCE(hdmitx_wire_cs, -1);
/* if vic is HDMI_Unknown, hdmitx_set_display will disable HDMI */
	ret = hdmitx_set_display(hdev, vic);

	if (ret >= 0) {
		hdev->hwop.cntl(hdev, HDMITX_AVMUTE_CNTL, AVMUTE_CLEAR);
		hdev->cur_VIC = vic;
		hdmitx_wire_cs_applied(hdev);
		hdev->audio_param_update_flag = 1;
		hdev->auth_process_timer = AUTH_PROCESS_TIME;
		hdmitx_setup_gen = gen;
	}
	if (hdev->cur_VIC == HDMI_Unknown) {
		if (hdev->hpdmode == 2) {
			/* edid will be read again when hpd is muxed
			 * and it is high
			 */
			hdmitx_edid_clear(hdev);
			hdev->mux_hpd_if_pin_high_flag = 0;
		}
		/* If current display is NOT panel, needn't TURNOFF_HDMIHW */
		if (strncmp(mode, "panel", 5) == 0) {
			hdev->hwop.cntl(hdev, HDMITX_HWCMD_TURNOFF_HDMIHW,
				(hdev->hpdmode == 2)?1:0);
		}
	}
	hdmitx_set_audio(hdev, &(hdev->cur_audio_param));
	if (hdev->cedst_policy) {
		cancel_delayed_work(&hdev->work_cedst);
		queue_delayed_work(hdev->cedst_wq, &hdev->work_cedst, 0);
	}
	hdev->output_blank_flag = 1;
	hdev->ready = 1;
	edidinfo_attach_to_vinfo(hdev);
	/* backup values need to be updated to latest values */
	memcpy(hdev->backup_fmt_attr, hdev->fmt_attr, 16);
	hdev->backup_frac_rate_policy = hdev->frac_rate_policy;
	hdev->backup_phy_idx = hdev->phy_idx;
	if (ret >= 0 && hdev->cur_VIC != HDMI_Unknown)
		hdmitx_hdr_transport_rebuilt(hdev);
	hdmitx_hdr_commit(hdev, ret, link);
	if (ret >= 0)
		hdmitx_same_mode_record(hdev, info, gen, link, req_cs, req_cd);
	return ret;
}

static int set_disp_mode_auto_locked(void)
{
	return __set_disp_mode_auto_locked(false);
}

/* HPD work already holds setclk_mutex; vout/sysfs callers enter here. */
static int set_disp_mode_auto(void)
{
	int ret;

	/*
	 * vout re-sets the same mode whenever the attr text differs (e.g.
	 * "422,12bit,now" vs ",422,12bit"). Allow the guarded same-transport
	 * fast path here; every transport/hw/link mismatch still modesets and
	 * vout MODE_CHANGE notifiers still run.
	 */
	mutex_lock(&setclk_mutex);
	ret = __set_disp_mode_auto_locked(true);
	mutex_unlock(&setclk_mutex);
	return ret;
}

/*disp_mode attr*/
static ssize_t show_disp_mode(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "VIC:%d\n",
		hdmitx_device.cur_VIC);
	return pos;
}

static ssize_t store_disp_mode(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	mutex_lock(&setclk_mutex);
	set_disp_mode(buf);
	mutex_unlock(&setclk_mutex);
	return count;
}

static ssize_t show_attr(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	if (!memcmp(hdmitx_device.fmt_attr, "default,", 7)) {
		memset(hdmitx_device.fmt_attr, 0,
			sizeof(hdmitx_device.fmt_attr));
		hdmitx_fmt_attr(&hdmitx_device);
	}
	pos += snprintf(buf + pos, PAGE_SIZE, "%s", hdmitx_device.fmt_attr);
	return pos;
}

ssize_t store_attr(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	char *now;
	enum hdmi_color_space active_cs;

	mutex_lock(&setclk_mutex);
	/* A refresh must not discard the explicit colour/depth selection. */
	if (sysfs_streq(buf, "now")) {
		__set_disp_mode_auto_locked(true);
		goto out;
	}

	active_cs = hdmitx_device.para->cs;
	strncpy(hdmitx_device.fmt_attr, buf, sizeof(hdmitx_device.fmt_attr));
	hdmitx_device.fmt_attr[15] = '\0';
	if (strstr(hdmitx_device.fmt_attr, "rgb"))
		hdmitx_device.para->cs = COLORSPACE_RGB444;
	else if (strstr(hdmitx_device.fmt_attr, "422"))
		hdmitx_device.para->cs = COLORSPACE_YUV422;
	else if (strstr(hdmitx_device.fmt_attr, "444"))
		hdmitx_device.para->cs = COLORSPACE_YUV444;
	else if (strstr(hdmitx_device.fmt_attr, "420"))
		hdmitx_device.para->cs = COLORSPACE_YUV420;
	else
		hdmitx_device.para->cs = COLORSPACE_YUV422;

	/* attr is also written without a modeset. Keep the effective colour
	 * for consumers such as audio ACR until the new timing is applied.
	 */
	if (hdmitx_device.ready && hdmitx_device.edid_parsing &&
	    hdmitx_device.cur_VIC != HDMI_Unknown &&
	    hdmitx_device.cur_VIC < HDMITX_VIC420_FAKE_OFFSET &&
	    !hdmitx_native_dv_tunnel(&hdmitx_device)) {
		if (hdmitx_device.cur_VIC >= HDMITX_VIC420_OFFSET)
			hdmitx_device.para->cs = COLORSPACE_YUV420;
		else if (hdmitx_device.para->cs == COLORSPACE_YUV422 &&
			 !(hdmitx_device.rxcap.native_Mode & BIT(4)))
			hdmitx_device.para->cs = active_cs;
	}
	/* Nor a colour the active timing cannot carry at the active depth. */
	if (hdmitx_device.ready && hdmitx_device.cur_VIC != HDMI_Unknown &&
	    !hdmitx_native_dv_tunnel(&hdmitx_device) &&
	    hdmitx_tmds_khz(hdmitx_device.para->tmds_clk,
			    hdmitx_device.para->cs, hdmitx_device.para->cd) >
	    hdmitx_max_tmds_khz(&hdmitx_device))
		hdmitx_device.para->cs = active_cs;

	now = strstr(hdmitx_device.fmt_attr, "now");
	if (now) {
		/* Keep the refresh command out of the saved mode attributes. */
		memset(now, ' ', 3);
		__set_disp_mode_auto_locked(true);
	}
out:
	mutex_unlock(&setclk_mutex);

	return count;
}
/*aud_mode attr*/

void setup_attr(const char *buf)
{
	char attr[16] = {0};

	hdmitx_hdr_transport_untrusted(&hdmitx_device);
	memcpy(attr, buf, sizeof(attr));
	memcpy(hdmitx_device.fmt_attr, attr, sizeof(hdmitx_device.fmt_attr));
}
EXPORT_SYMBOL(setup_attr);

void get_attr(char attr[16])
{
	memcpy(attr, hdmitx_device.fmt_attr, sizeof(hdmitx_device.fmt_attr));
}
EXPORT_SYMBOL(get_attr);

/* for android application data exchange / swap */
static char *tmp_swap;
static DEFINE_MUTEX(mutex_swap);

static ssize_t store_swap(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	pr_info("store_swap: %s\n", buf);
	mutex_lock(&mutex_swap);

	kfree(tmp_swap);
	tmp_swap = kzalloc(count + 1, GFP_KERNEL);
	if (!tmp_swap) {
		mutex_unlock(&mutex_swap);
		return count;
	}
	memcpy(tmp_swap, buf, count);
	tmp_swap[count] = '\0'; /* padding end string */
	mutex_unlock(&mutex_swap);
	return count;
}

static ssize_t show_swap(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int i = 0;
	int n = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;
	struct rx_cap *prxcap = &hdev->rxcap;
	struct hdcprp14_topo *topo14 = &hdev->topo_info->topo.topo14;

	mutex_lock(&mutex_swap);

	if (!tmp_swap ||
		(!hdev->edid_parsing && !strstr(tmp_swap, "hdcp.topo"))) {
		mutex_unlock(&mutex_swap);
		return n;
	}

	/* VSD: Video Short Descriptor */
	if (strstr(tmp_swap, "edid.vsd"))
		for (i = 0; i < prxcap->vsd.len; i++)
			n += snprintf(buf + n, PAGE_SIZE - n, "%02x",
				prxcap->vsd.raw[i]);
	/* ASD: Audio Short Descriptor */
	if (strstr(tmp_swap, "edid.asd"))
		for (i = 0; i < prxcap->asd.len; i++)
			n += snprintf(buf + n, PAGE_SIZE - n, "%02x",
				prxcap->asd.raw[i]);
	/* CEC: Physical Address */
	if (strstr(tmp_swap, "edid.cec"))
		n += snprintf(buf + n, PAGE_SIZE - n, "%x%x%x%x",
			hdev->hdmi_info.vsdb_phy_addr.a,
			hdev->hdmi_info.vsdb_phy_addr.b,
			hdev->hdmi_info.vsdb_phy_addr.c,
			hdev->hdmi_info.vsdb_phy_addr.d);
	/* HDCP TOPO */
	if (strstr(tmp_swap, "hdcp.topo")) {
		char *tmp = (char *)topo14;

		pr_info("max_cascade_exceeded %d\n",
			topo14->max_cascade_exceeded);
		pr_info("depth %d\n", topo14->depth);
		pr_info("max_devs_exceeded %d\n", topo14->max_devs_exceeded);
		pr_info("device_count %d\n", topo14->device_count);
		for (i = 0; i < sizeof(struct hdcprp14_topo); i++)
			n += snprintf(buf + n, PAGE_SIZE - n, "%02x", tmp[i]);
	}

	kfree(tmp_swap);
	tmp_swap = NULL;

	mutex_unlock(&mutex_swap);
	return n;
}

static ssize_t show_aud_mode(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return 0;
}

static ssize_t store_aud_mode(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	/* set_disp_mode(buf); */
	struct hdmitx_audpara *audio_param =
		&(hdmitx_device.cur_audio_param);
	if (strncmp(buf, "32k", 3) == 0)
		audio_param->sample_rate = FS_32K;
	else if (strncmp(buf, "44.1k", 5) == 0)
		audio_param->sample_rate = FS_44K1;
	else if (strncmp(buf, "48k", 3) == 0)
		audio_param->sample_rate = FS_48K;
	else {
		hdmitx_device.force_audio_flag = 0;
		return count;
	}
	audio_param->type = CT_PCM;
	audio_param->channel_num = CC_2CH;
	audio_param->sample_size = SS_16BITS;

	hdmitx_device.audio_param_update_flag = 1;
	hdmitx_device.force_audio_flag = 1;

	return count;
}

/*edid attr*/
static ssize_t show_edid(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return hdmitx_edid_dump(&hdmitx_device, buf, PAGE_SIZE);
}

static int dump_edid_data(unsigned int type, char *path)
{
	struct file *filp = NULL;
	loff_t pos = 0;
	char line[128] = {0};
	mm_segment_t old_fs = get_fs();
	unsigned int i = 0, j = 0, k = 0, size = 0, block_cnt = 0;

	set_fs(KERNEL_DS);
	filp = filp_open(path, O_RDWR|O_CREAT, 0666);
	if (IS_ERR(filp)) {
		pr_info("[%s] failed to open/create file: |%s|\n",
			__func__, path);
		goto PROCESS_END;
	}

	block_cnt = hdmitx_device.EDID_buf[0x7e] + 1;
	if ((hdmitx_device.EDID_buf[0x7e] != 0) &&
		(hdmitx_device.EDID_buf[128 + 4] == 0xe2) &&
		(hdmitx_device.EDID_buf[128 + 5] == 0x78))
		block_cnt = hdmitx_device.EDID_buf[128 + 6] + 1;
	if (type == 1) {
		/* dump as bin file*/
		size = vfs_write(filp, hdmitx_device.EDID_buf,
							block_cnt*128, &pos);
	} else if (type == 2) {
		/* dump as txt file*/

		for (i = 0; i < block_cnt; i++) {
			for (j = 0; j < 8; j++) {
				for (k = 0; k < 16; k++) {
					snprintf((char *)&line[k*6], 7,
					"0x%02x, ",
					hdmitx_device.EDID_buf[i*128+j*16+k]);
				}
				line[16*6-1] = '\n';
				line[16*6] = 0x0;
				pos = (i*8+j)*16*6;
				size += vfs_write(filp, line, 16*6, &pos);
			}
		}
	}

	pr_info("[%s] write %d bytes to file %s\n", __func__, size, path);

	vfs_fsync(filp, 0);
	filp_close(filp, NULL);

PROCESS_END:
	set_fs(old_fs);
	return 0;
}

static int load_edid_data(unsigned int type, char *path)
{
	struct file *filp = NULL;
	loff_t pos = 0;
	mm_segment_t old_fs = get_fs();

	struct kstat stat;
	unsigned int length = 0, max_len = EDID_MAX_BLOCK * 128;
	char *buf = NULL;

	set_fs(KERNEL_DS);

	filp = filp_open(path, O_RDONLY, 0444);
	if (IS_ERR(filp)) {
		pr_info("[%s] failed to open file: |%s|\n", __func__, path);
		goto PROCESS_END;
	}

	vfs_stat(path, &stat);

	length = (stat.size > max_len)?max_len:stat.size;

	buf = kmalloc(length, GFP_KERNEL);
	if (buf == NULL)
		goto PROCESS_END;

	vfs_read(filp, buf, length, &pos);

	memcpy(hdmitx_device.EDID_buf, buf, length);

	kfree(buf);
	filp_close(filp, NULL);

	pr_info("[%s] %d bytes loaded from file %s\n", __func__, length, path);

	hdmitx_edid_clear(&hdmitx_device);
	hdmitx_edid_parse(&hdmitx_device);
	pr_info("[%s] new edid loaded!\n", __func__);

PROCESS_END:
	set_fs(old_fs);
	return 0;
}

static ssize_t store_edid(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned int argn = 0;
	char *p = NULL, *para = NULL, *argv[8] = {NULL};
	unsigned int path_length = 0;

	hdmitx_hdr_transport_untrusted(&hdmitx_device);
	p = kstrdup(buf, GFP_KERNEL);
	if (p == NULL)
		return count;

	do {
		para = strsep(&p, " ");
		if (para != NULL) {
			argv[argn] = para;
			argn++;
			if (argn > 7)
				break;
		}
	} while (para != NULL);

	if (buf[0] == 'h') {
		int i;

		pr_info(EDID "EDID hash value:\n");
		for (i = 0; i < 20; i++)
			pr_info("%02x", hdmitx_device.EDID_hash[i]);
		pr_info("\n");
	}
	if (buf[0] == 'd') {
		int ii, jj;
		unsigned long block_idx;
		int ret;

		ret = kstrtoul(buf+1, 16, &block_idx);
		if (block_idx < EDID_MAX_BLOCK) {
			for (ii = 0; ii < 8; ii++) {
				for (jj = 0; jj < 16; jj++) {
					pr_info(EDID "%02x ",
		hdmitx_device.EDID_buf[block_idx*128+ii*16+jj]);
				}
				pr_info("\n");
			}
		pr_info("\n");
	}
	}
	if (buf[0] == 'e') {
		int ii, jj;
		unsigned long block_idx;
		int ret;

		ret = kstrtoul(buf+1, 16, &block_idx);
		if (block_idx < EDID_MAX_BLOCK) {
			for (ii = 0; ii < 8; ii++) {
				for (jj = 0; jj < 16; jj++) {
					pr_info(EDID "%02x ",
		hdmitx_device.EDID_buf1[block_idx*128+ii*16+jj]);
				}
				pr_info("\n");
			}
			pr_info("\n");
		}
	}

	if (!strncmp(argv[0], "save", strlen("save"))) {
		unsigned int type = 0;

		if (argn != 3) {
			pr_info("[%s] cmd format: save bin/txt edid_file_path\n",
						__func__);
			goto PROCESS_END;
		}
		if (!strncmp(argv[1], "bin", strlen("bin")))
			type = 1;
		else if (!strncmp(argv[1], "txt", strlen("txt")))
			type = 2;

		if ((type == 1) || (type == 2)) {
			/* clean '\n' from file path*/
			path_length = strlen(argv[2]);
			if (argv[2][path_length-1] == '\n')
				argv[2][path_length-1] = 0x0;

			dump_edid_data(type, argv[2]);
		}
	} else if (!strncmp(argv[0], "load", strlen("load"))) {
		if (argn != 2) {
			pr_info("[%s] cmd format: load edid_file_path\n",
						__func__);
			goto PROCESS_END;
		}

		/* clean '\n' from file path*/
		path_length = strlen(argv[1]);
		if (argv[1][path_length-1] == '\n')
			argv[1][path_length-1] = 0x0;
		load_edid_data(0, argv[1]);
	}

PROCESS_END:
	kfree(p);
	return 16;
}

/* rawedid attr */
static ssize_t show_rawedid(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	int pos = 0;
	int i;
	struct hdmitx_dev *hdev = &hdmitx_device;
	int num;
	int block_no = 0;

	/* prevent null prt */
	if (!hdev->edid_ptr)
		hdev->edid_ptr = hdev->EDID_buf;
	block_no = hdev->edid_ptr[126];
	if (block_no == 1)
		if ((hdev->edid_ptr[128 + 4] == 0xe2) &&
			(hdev->edid_ptr[128 + 5] == 0x78))
			block_no = hdev->edid_ptr[128 + 6];		//EEODB extend block

	if (block_no < 8)
		num = (block_no + 1) * 0x80;
	else
		num = 8 * 128;

	for (i = 0; i < num; i++)
		pos += snprintf(buf+pos, PAGE_SIZE, "%02x", hdev->edid_ptr[i]);

	pos += snprintf(buf+pos, PAGE_SIZE, "\n");

	return pos;
}

/*
 * edid_parsing attr
 * If RX edid data are all correct, HEAD(00 ff ff ff ff ff ff 00), checksum,
 * version, etc), then return "ok". Otherwise, "ng"
 * Actually, in some old televisions, EDID is stored in EEPROM.
 * some bits in EEPROM may reverse with time.
 * But it does not affect  edid_parsing.
 * Therefore, we consider the RX edid data are all correct, return "OK"
 */
static ssize_t show_edid_parsing(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (hdmitx_edid_notify_ng(hdev->edid_ptr))
		pos += snprintf(buf + pos, PAGE_SIZE, "ng\n");
	else
		pos += snprintf(buf + pos, PAGE_SIZE, "ok\n");
	return pos;
}

/*
 * sink_type attr
 * sink, or repeater
 */
static ssize_t show_sink_type(struct device *dev, struct device_attribute *attr,
	char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (!hdev->hpd_state) {
		pos += snprintf(buf+pos, PAGE_SIZE, "none\n");
		return pos;
	}

	if (hdev->hdmi_info.vsdb_phy_addr.b)
		pos += snprintf(buf+pos, PAGE_SIZE, "repeater\n");
	else
		pos += snprintf(buf+pos, PAGE_SIZE, "sink\n");

	return pos;
}

/*
 * hdcp_repeater attr
 * For hdcp 22, hdcp_tx22 will write to store_hdcp_repeater
 * For hdcp 14, directly get bcaps bit
 */
static ssize_t show_hdcp_repeater(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (hdev->hdcp_mode == 1)
		hdev->hdcp_bcaps_repeater = hdev->hwop.cntlddc(hdev,
			DDC_HDCP14_GET_BCAPS_RP, 0);

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\n", hdev->hdcp_bcaps_repeater);

	return pos;
}

static ssize_t store_hdcp_repeater(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (hdev->hdcp_mode == 2)
		hdev->hdcp_bcaps_repeater = (buf[0] == '1');

	return count;
}

/*
 * hdcp_topo_info attr
 * For hdcp 22, hdcp_tx22 will write to store_hdcp_topo_info
 * For hdcp 14, directly get from HW
 */

static ssize_t show_hdcp_topo_info(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;
	struct hdcprp_topo *topoinfo = hdev->topo_info;

	if (!hdev->hdcp_mode) {
		pos += snprintf(buf+pos, PAGE_SIZE, "hdcp mode: 0\n");
		return pos;
	}
	if (!topoinfo)
		return pos;

	if (hdev->hdcp_mode == 1) {
		memset(topoinfo, 0, sizeof(struct hdcprp_topo));
		hdev->hwop.cntlddc(hdev, DDC_HDCP14_GET_TOPO_INFO,
			(unsigned long)&topoinfo->topo.topo14);
	}

	pos += snprintf(buf+pos, PAGE_SIZE, "hdcp mode: %s\n",
		hdev->hdcp_mode == 1 ? "14" : "22");
	if (hdev->hdcp_mode == 2) {
		topoinfo->hdcp_ver = HDCPVER_22;
		pos += snprintf(buf+pos, PAGE_SIZE, "max_devs_exceeded: %d\n",
			topoinfo->topo.topo22.max_devs_exceeded);
		pos += snprintf(buf+pos, PAGE_SIZE,
			"max_cascade_exceeded: %d\n",
			topoinfo->topo.topo22.max_cascade_exceeded);
		pos += snprintf(buf+pos, PAGE_SIZE, "v2_0_repeater_down: %d\n",
			topoinfo->topo.topo22.v2_0_repeater_down);
		pos += snprintf(buf+pos, PAGE_SIZE, "v1_X_device_down: %d\n",
			topoinfo->topo.topo22.v1_X_device_down);
		pos += snprintf(buf+pos, PAGE_SIZE, "device_count: %d\n",
			topoinfo->topo.topo22.device_count);
		pos += snprintf(buf+pos, PAGE_SIZE, "depth: %d\n",
			topoinfo->topo.topo22.depth);
		return pos;
	}
	if (hdev->hdcp_mode == 1) {
		topoinfo->hdcp_ver = HDCPVER_14;
		pos += snprintf(buf+pos, PAGE_SIZE, "max_devs_exceeded: %d\n",
			topoinfo->topo.topo14.max_devs_exceeded);
		pos += snprintf(buf+pos, PAGE_SIZE,
			"max_cascade_exceeded: %d\n",
			topoinfo->topo.topo14.max_cascade_exceeded);
		pos += snprintf(buf+pos, PAGE_SIZE, "device_count: %d\n",
			topoinfo->topo.topo14.device_count);
		pos += snprintf(buf+pos, PAGE_SIZE, "depth: %d\n",
			topoinfo->topo.topo14.depth);
		return pos;
	}

	return pos;
}

static ssize_t store_hdcp_topo_info(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	struct hdcprp_topo *topoinfo = hdev->topo_info;
	int cnt;

	if (!topoinfo)
		return count;

	if (hdev->hdcp_mode == 2) {
		memset(topoinfo, 0, sizeof(struct hdcprp_topo));
		cnt = sscanf(buf, "%x %x %x %x %x %x",
			(int *)&topoinfo->topo.topo22.max_devs_exceeded,
			(int *)&topoinfo->topo.topo22.max_cascade_exceeded,
			(int *)&topoinfo->topo.topo22.v2_0_repeater_down,
			(int *)&topoinfo->topo.topo22.v1_X_device_down,
			(int *)&topoinfo->topo.topo22.device_count,
			(int *)&topoinfo->topo.topo22.depth);
		if (cnt < 0)
			return count;
	}

	return count;
}

static ssize_t show_hdcp22_type(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\n", hdmitx_device.hdcp22_type);

	return pos;
}

static ssize_t store_hdcp22_type(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int type = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (buf[0] == '1')
		type = 1;
	else
		type = 0;
	hdev->hdcp22_type = type;

	pr_info("hdmitx: set hdcp22 content type %d\n", type);
	hdev->hwop.cntlddc(hdev, DDC_HDCP_SET_TOPO_INFO, type);

	return count;
}

static ssize_t show_hdcp22_base(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "0x%x\n", get_hdcp22_base());

	return pos;
}

/*
 * Bumped by every audio mute/unmute so prearm only undoes its own mute.
 * Leaf lock (callers include the vsync IRQ): the generation, tx_aud_cfg
 * and the hardware mute change together.
 */
static DEFINE_SPINLOCK(hdmitx_audio_op_lock);
static unsigned int hdmitx_audio_cfg_gen;

static void hdmitx_audio_mute_apply(unsigned int flag)
{
	hdmitx_device.tx_aud_cfg = flag;
	hdmitx_audio_cfg_gen++;
	if (flag == 0)
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AUDIO_MUTE_OP, AUDIO_MUTE);
	else
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AUDIO_MUTE_OP, AUDIO_UNMUTE);
}

void hdmitx_audio_mute_op(unsigned int flag)
{
	unsigned long flags;

	if (hdmitx_device.hdmi_init != 1)
		return;

	spin_lock_irqsave(&hdmitx_audio_op_lock, flags);
	hdmitx_audio_mute_apply(flag);
	spin_unlock_irqrestore(&hdmitx_audio_op_lock, flags);
}
EXPORT_SYMBOL(hdmitx_audio_mute_op);

/* Mute if unmuted; return true and the mute's generation if it did. */
static bool hdmitx_audio_mute_own(unsigned int *gen)
{
	unsigned long flags;
	bool muted = false;

	if (hdmitx_device.hdmi_init != 1)
		return false;
	spin_lock_irqsave(&hdmitx_audio_op_lock, flags);
	if (hdmitx_device.tx_aud_cfg == 1) {
		hdmitx_audio_mute_apply(0);
		*gen = hdmitx_audio_cfg_gen;
		muted = true;
	}
	spin_unlock_irqrestore(&hdmitx_audio_op_lock, flags);
	return muted;
}

/* Unmute only if nothing changed the mute since hdmitx_audio_mute_own(). */
static void hdmitx_audio_unmute_own(unsigned int gen)
{
	unsigned long flags;

	if (hdmitx_device.hdmi_init != 1)
		return;
	spin_lock_irqsave(&hdmitx_audio_op_lock, flags);
	if (hdmitx_device.tx_aud_cfg == 0 && hdmitx_audio_cfg_gen == gen)
		hdmitx_audio_mute_apply(1);
	spin_unlock_irqrestore(&hdmitx_audio_op_lock, flags);
}

void hdmitx_video_mute_op(unsigned int flag)
{
	if (hdmitx_device.hdmi_init != 1)
		return;
	hdmitx_update_video_mute(&hdmitx_device, HDMITX_MUTE_HDR, flag == 0, true);
}
EXPORT_SYMBOL(hdmitx_video_mute_op);

/*
 *  SDR/HDR uevent
 *  1: SDR to HDR
 *  0: HDR to SDR
 *  Mode 4 (BT.2020 SDR) carries an SDR transfer, so it reports as SDR.
 */
static bool hdmitx_hdr_mode_is_hdr(unsigned int mode)
{
	return mode != 0 && mode != 4;
}

static void hdmitx_sdr_hdr_uevent(struct hdmitx_dev *hdev)
{
	bool was = hdmitx_hdr_mode_is_hdr(hdev->hdmi_last_hdr_mode);
	bool now = hdmitx_hdr_mode_is_hdr(hdev->hdmi_current_hdr_mode);

	if (!was && now) {
		/* SDR -> HDR*/
		extcon_set_state_sync(hdmitx_extcon_hdr, EXTCON_DISP_HDMI, 1);
		hdmitx_set_uevent(HDMITX_HDR_EVENT, 1);
	} else if (was && !now) {
		/* HDR -> SDR*/
		extcon_set_state_sync(hdmitx_extcon_hdr, EXTCON_DISP_HDMI, 0);
		hdmitx_set_uevent(HDMITX_HDR_EVENT, 0);
	}
	/* NOTE: for HDR <-> HLG, also need update last mode */
	hdev->hdmi_last_hdr_mode = hdev->hdmi_current_hdr_mode;
}

/* frame duration(us) for one frame */
static unsigned int hdmitx_get_frame_duration(void)
{
	unsigned int frame_duration;
	struct vinfo_s *vinfo = hdmitx_get_current_vinfo();

	if (!vinfo || !vinfo->sync_duration_num)
		return 0;

	frame_duration =
		1000000 * vinfo->sync_duration_den / vinfo->sync_duration_num;
	return frame_duration;
}

/*
 * Boot uses "422,12bit" while userspace writes ",422,12bit"; store_attr()
 * blanks an embedded "now" to spaces and echo may keep a newline. Selections
 * can thus differ only in leading/trailing separators or bytes after the
 * terminator. hdmi_parse_attr() and the modeset's strstr() checks match
 * alphanumeric tokens, so those bytes never change the selected format.
 */
static bool hdmitx_hdr_attr_sep(char c)
{
	return c == ' ' || c == ',' || c == '\n';
}

static bool hdmitx_hdr_attr_same(const char *a, const char *b)
{
	size_t la = strnlen(a, 16), lb = strnlen(b, 16);

	while (la && hdmitx_hdr_attr_sep(*a))
		a++, la--;
	while (lb && hdmitx_hdr_attr_sep(*b))
		b++, lb--;
	while (la && hdmitx_hdr_attr_sep(a[la - 1]))
		la--;
	while (lb && hdmitx_hdr_attr_sep(b[lb - 1]))
		lb--;
	return la == lb && !memcmp(a, b, la);
}

static bool hdmitx_hdr_transport_ok(struct hdmitx_dev *hdev)
{
	struct hdmitx_hdr_bypass *b = &hdev->hdr_bypass;
	struct hdmi_format_para *p = hdev->para;
	struct vinfo_s *v = hdev->vinfo;
	int gen = atomic_read(&b->transport_gen);

	return b->applied_valid && b->capabilities_valid && !READ_ONCE(b->untrusted) &&
		hdev->ready && hdev->hpd_state && p && v &&
		hdev->cur_video_param &&
		v->sync_duration_num && v->sync_duration_den && v->video_clk &&
		b->applied_gen == gen &&
		b->applied_link == atomic_read(&b->link_gen) &&
		b->vic == hdev->cur_VIC && b->vic == hdev->cur_video_param->VIC &&
		b->frac == hdev->frac_rate_policy && b->phy == hdev->phy_idx &&
		b->cs == p->cs && b->cd == p->cd && b->cr == p->cr &&
		b->num == v->sync_duration_num && b->den == v->sync_duration_den &&
		b->clock == v->video_clk &&
		hdmitx_hdr_attr_same(b->attr, hdev->fmt_attr) &&
		!hdev->flag_3dfp && !hdev->flag_3dtb && !hdev->flag_3dss &&
		gen == atomic_read(&b->transport_gen);
}

/*
 * No HPD edge since the plugin worker cleared its event: an edge between
 * its EDID read and the modeset's link snapshot is not caught by the link
 * check, but the IRQ leaves a PLUGIN or PLUGOUT event behind.
 */
static bool hdmitx_plugin_hpd_steady(struct hdmitx_dev *hdev)
{
	return READ_ONCE(hdev->rhpd_state) &&
		!(READ_ONCE(hdev->hdmitx_event) &
		  (HDMI_TX_HPD_PLUGIN | HDMI_TX_HPD_PLUGOUT));
}

/*
 * The plugin worker runs its full modeset (fresh EDID, PHY, timing, AVI)
 * before it publishes hpd_state, so the plugin flag stands in for HPD here
 * as it does for the same-mode record, provided HPD stayed up throughout
 * and the fresh EDID advertises the programmed format (the plugin modeset
 * may keep a forced mode).  Any HPD edge after the modeset's link snapshot
 * still fails the link check, and hpd_state is re-checked live by
 * hdmitx_hdr_transport_ok() before each use.
 */
static void hdmitx_hdr_commit(struct hdmitx_dev *hdev, int ret, int link)
{
	struct hdmitx_hdr_bypass *b = &hdev->hdr_bypass;
	struct hdmi_format_para *p = hdev->para;
	struct vinfo_s *v = hdev->vinfo;
	unsigned long flags;
	int gen;
	bool plugin_ok;

	plugin_ok = hdmitx_same_mode_plugin && p &&
		hdmitx_edid_check_valid_mode(hdev, p);
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	b->applied_valid = false;
	hdmitx_hdr_forget(hdev);
	gen = atomic_read(&b->transport_gen);
	if (ret >= 0 && link == atomic_read(&b->link_gen) &&
	    b->initialized && !b->closing && !b->failed && !READ_ONCE(b->untrusted) &&
	    hdev->ready && (hdev->hpd_state ||
	     (plugin_ok && hdmitx_plugin_hpd_steady(hdev))) &&
	    hdev->cur_VIC != HDMI_Unknown &&
	    p && v && hdev->cur_video_param &&
	    hdev->cur_video_param->VIC == hdev->cur_VIC) {
		b->applied_gen = gen;
		b->applied_link = link;
		b->vic = hdev->cur_VIC;
		b->frac = hdev->frac_rate_policy;
		b->phy = hdev->phy_idx;
		b->cs = p->cs;
		b->cd = p->cd;
		b->cr = p->cr;
		b->num = v->sync_duration_num;
		b->den = v->sync_duration_den;
		b->clock = v->video_clk;
		memcpy(b->attr, hdev->fmt_attr, 16);
		b->capabilities_valid = !!(hdev->rxcap.hdr_info2.hdr_support & 4);
		b->applied_valid = gen == atomic_read(&b->transport_gen) &&
			link == atomic_read(&b->link_gen) &&
			!READ_ONCE(b->untrusted);
	}
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
}

/* Diagnostic only: why the last SDR->HDR10 entry was (not) native. */
static unsigned int hdr_native_last_entry;

static unsigned int hdmitx_hdr_transport_mismatch(struct hdmitx_dev *hdev)
{
	struct hdmitx_hdr_bypass *b = &hdev->hdr_bypass;
	struct hdmi_format_para *p = hdev->para;
	struct vinfo_s *v = hdev->vinfo;

	return !b->applied_valid << 0 | !b->capabilities_valid << 1 |
		READ_ONCE(b->untrusted) << 2 | !hdev->ready << 3 |
		!hdev->hpd_state << 4 | !p << 5 | !v << 6 |
		!hdev->cur_video_param << 7 |
		(b->applied_gen != atomic_read(&b->transport_gen)) << 8 |
		(b->applied_link != atomic_read(&b->link_gen)) << 9 |
		(b->vic != hdev->cur_VIC) << 10 |
		(hdev->cur_video_param && b->vic != hdev->cur_video_param->VIC) << 11 |
		(b->frac != hdev->frac_rate_policy) << 12 |
		(b->phy != hdev->phy_idx) << 13 |
		(p && (b->cs != p->cs || b->cd != p->cd || b->cr != p->cr)) << 14 |
		(v && (b->num != v->sync_duration_num ||
		       b->den != v->sync_duration_den)) << 15 |
		(v && b->clock != v->video_clk) << 16 |
		!hdmitx_hdr_attr_same(b->attr, hdev->fmt_attr) << 17 |
		(hdev->flag_3dfp || hdev->flag_3dtb || hdev->flag_3dss) << 18;
}

/*
 * SDR endpoints are BT.709 (no DRM, mode 0) and amvecm's opt-in BT.2020
 * SDR output (tf BT2020-10, mode 4). Only the BT.2020 endpoint keeps the AVI
 * colorimetry identical to HDR10, so only it gets a native exit (*exit).
 */
static bool hdmitx_hdr_native(struct hdmitx_dev *hdev,
	struct master_display_info_s *data, enum hdmitx_hdr_origin origin,
	bool *exit)
{
	struct hdmitx_hdr_bypass *b = &hdev->hdr_bypass;
	int gen = atomic_read(&b->transport_gen);
	unsigned char endpoint = 0;
	bool fresh, repeat, idle, ok, sdr2020 = false, was709, was2020;

	if (data && !(data->features & BIT(30))) {
		unsigned int tf = (data->features >> 8) & 0xff;
		unsigned int cf = (data->features >> 16) & 0xff;

		if (tf == T_BT709 && cf == C_BT709) {
			endpoint = 1;
		} else if (tf == T_BT2020_10 && cf == C_BT2020) {
			endpoint = 1;
			sdr2020 = true;
		} else if (tf == T_SMPTE_ST_2084 && cf == C_BT2020 &&
			   origin == HDMITX_HDR_ORIGIN_PLAIN_HDR10) {
			endpoint = 2;
		}
	}
	idle = !b->outstanding && !b->legacy_demand && !b->owed;
	was709 = hdev->hdmi_last_hdr_mode == 0 &&
		hdev->hdmi_current_hdr_mode == 0 &&
		hdev->hdr_transfer_feature == T_BT709 &&
		hdev->hdr_color_feature == C_BT709;
	was2020 = hdev->hdmi_last_hdr_mode == 4 &&
		hdev->hdmi_current_hdr_mode == 4 &&
		hdev->hdr_transfer_feature == T_BT2020_10 &&
		hdev->hdr_color_feature == C_BT2020;
	fresh = endpoint == 2 && b->endpoint == 1 && b->endpoint_gen == gen &&
		(was709 || was2020) && idle;
	repeat = endpoint == 2 && b->endpoint == 2 && b->zero_active &&
		b->zero_request == b->requests && b->zero_gen == gen &&
		!b->legacy_demand && !b->owed;
	ok = b->enabled && b->initialized && !b->closing && !b->failed &&
		hdmitx_hdr_transport_ok(hdev) && !hdmitx_dv_en() &&
		!hdev->hdr10plus_feature;
	*exit = ok && sdr2020 && b->endpoint == 2 && b->endpoint_gen == gen &&
		b->zero_active && b->zero_gen == gen &&
		b->zero_request == b->requests && idle &&
		hdev->hdmi_last_hdr_mode == 1 && hdev->hdmi_current_hdr_mode == 1;
	if (endpoint == 2 && b->endpoint != 2)
		hdr_native_last_entry =
			(b->endpoint != 1) << 0 | (b->endpoint_gen != gen) << 1 |
			(hdev->hdmi_last_hdr_mode != 0 && !was2020) << 2 |
			(hdev->hdmi_current_hdr_mode != 0 && !was2020) << 3 |
			(!was709 && !was2020) << 4 |
			(b->outstanding != 0) << 5 | b->legacy_demand << 6 |
			b->owed << 7 | !b->enabled << 8 | !b->initialized << 9 |
			b->closing << 10 | b->failed << 11 |
			!hdmitx_hdr_transport_ok(hdev) << 12 |
			hdmitx_dv_en() << 13 | !!hdev->hdr10plus_feature << 14 |
			was2020 << 15 | 1U << 31;
	if (!endpoint || endpoint != b->endpoint)
		hdmitx_hdr_forget(hdev);
	b->endpoint = endpoint;
	b->endpoint_gen = gen;
	return ok && (fresh || repeat);
}

static void hdr_work_func(struct work_struct *work)
{
	struct hdmitx_dev *hdev =
		container_of(work, struct hdmitx_dev, work_hdr);
	unsigned int mute_us;
	unsigned long flags;
	struct hdmitx_hdr_bypass *b = &hdev->hdr_bypass;
	u64 assertion;
	bool zero, notify = false, released = false, exit = false;

	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (!b->outstanding || b->outstanding > 2)
		hdmitx_hdr_fail(hdev, "entry without reservation");
	assertion = b->assertions;
	zero = b->zero_next;
	b->zero_next = false;
	if (zero) {
		notify = !b->failed && !b->closing && !b->untrusted && b->zero_active &&
			b->requests == b->zero_request &&
			atomic_read(&b->transport_gen) == b->zero_gen &&
			b->endpoint == 2 && hdev->hdmi_current_hdr_mode == 1;
		if (notify)
			hdev->hdmi_last_hdr_mode = 1;
	} else {
		b->legacy_demand = false;
		exit = hdr_bt2020_exit;
	}
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	if (zero) {
		if (notify) {
			extcon_set_state_sync(hdmitx_extcon_hdr, EXTCON_DISP_HDMI, 1);
			hdmitx_set_uevent(HDMITX_HDR_EVENT, 1);
		}
		goto complete;
	}
	if (exit) {
		/* Like the BT.709 exit: zero DRM for 1.5s, then none; no mute. */
		msleep(1500);
		spin_lock_irqsave(&hdev->edid_spinlock, flags);
		if (hdr_bt2020_exit && hdev->hdmi_current_hdr_mode == 4 &&
		    hdev->hdr_transfer_feature == T_BT2020_10 &&
		    hdev->hdr_color_feature == C_BT2020) {
			pr_info("hdr_work_func: disable DRM after bt2020 sdr exit\n");
			hdev->hwop.setpacket(HDMI_PACKET_DRM, NULL, NULL);
			notify = true;
		}
		hdr_bt2020_exit = false;
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		/* The SDR transfer is back: tell userspace HDR ended, as the
		 * BT.709 exit does. Mode 4 is kept as the last mode so a
		 * native re-entry is still fresh.
		 */
		if (notify) {
			extcon_set_state_sync(hdmitx_extcon_hdr,
					      EXTCON_DISP_HDMI, 0);
			hdmitx_set_uevent(HDMITX_HDR_EVENT, 0);
		}
		goto complete;
	}

	if (hdev->hdr_transfer_feature == T_BT709 &&
		hdev->hdr_color_feature == C_BT709) {
		unsigned char DRM_HB[3] = {0x87, 0x1, 26};
		unsigned char DRM_DB[26] = {0x0};

		pr_info("hdr_work_func: send zero DRM\n");
		hdev->hwop.setpacket(HDMI_PACKET_DRM, DRM_DB, DRM_HB);

		msleep(1500);/*delay 1.5s*/
		/* disable DRM packets completely ONLY if hdr transfer
		 * feature and color feature still demand SDR.
		 */
		if (hdr_status_pos == 4) {
			/* zero hdr10+ VSIF being sent - disable it */
			pr_info("hdr_work_func: disable hdr10+ vsif\n");
			hdev->hwop.setpacket(HDMI_PACKET_VEND, NULL, NULL);
			hdr_status_pos = 0;
		}
		if (hdev->hdr_transfer_feature == T_BT709 &&
		    hdev->hdr_color_feature == C_BT709) {
			pr_info("hdr_work_func: disable DRM\n");
			hdev->hwop.setpacket(HDMI_PACKET_DRM, NULL, NULL);
			hdev->hdmi_current_hdr_mode = 0;
			hdmitx_sdr_hdr_uevent(hdev);
		} else {
			pr_info("hdr_work_func: tf=%d, cf=%d\n",
				hdev->hdr_transfer_feature,
				hdev->hdr_color_feature);
		}
	} else {
		if (hdr_mute_frame) {
			pr_info("vid mute %d frames before play hdr/hlg video\n",
				hdr_mute_frame);
			mute_us = hdr_mute_frame * hdmitx_get_frame_duration();
			usleep_range(mute_us, mute_us + 10);
			hdmitx_video_mute_op(1);
			hdmitx_audio_mute_op(1);
			released = true;
		}
		hdmitx_sdr_hdr_uevent(hdev);
	}
complete:
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	/* Any queued run consumed the request; a stale clear at worst lets a
	 * repeated packet re-queue, which coalesces with a pending run.
	 */
	if (!zero && !exit)
		hdr_sdr2020_709_queued = false;
	if (released && !b->failed && assertion == b->assertions)
		b->owed = false;
	if (zero && b->legacy_demand && b->outstanding == 1 && !b->closing)
		if (!hdmitx_queue_hdr(hdev, false))
			hdmitx_hdr_fail(hdev, "coalesced replay rejected");
	if (!b->outstanding)
		hdmitx_hdr_fail(hdev, "dispatch underflow");
	else
		--b->outstanding;
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
}

#define hdmi_debug() \
	do { \
		if (log_level == 0xff) \
			pr_info("%s[%d]\n", __func__, __LINE__); \
	} while (0)

/* Init DRM_DB[0] from Uboot status */
static void init_drm_db0(struct hdmitx_dev *hdev, unsigned char *dat)
{
	static int once_flag = 1;

	if (once_flag) {
		once_flag = 0;
		*dat = hdev->hwop.getstate(hdev, STAT_HDR_TYPE, 0);
	}
}

#define GET_LOW8BIT(a)	((a) & 0xff)
#define GET_HIGH8BIT(a)	(((a) >> 8) & 0xff)

/*
 * HDR10 pre-arm: userspace announces a plain HDR10 stream while it loads.
 * From the BT.2020 SDR endpoint only the DRM EOTF differs, so enter native
 * HDR10 behind VENC black (not AVMUTE) and let the sink switch before the
 * first frame; that frame's PQ packet then only updates metadata. Video is
 * shown once it arrives and the legacy HDR entry hold (hdr_mute_frame frames,
 * with HDMI audio muted) has passed since the PQ packet. A native entry that
 * was not pre-armed gets the same hold from its first PQ packet. Without
 * video the pre-arm times out or is cancelled back to BT.2020 SDR.
 * State is protected by edid_spinlock.
 */
enum {
	HDR_PREARM_IDLE,
	HDR_PREARM_WAITING,
	HDR_PREARM_SETTLING,
};
enum {
	HDR_PREARM_RESULT_NONE,
	HDR_PREARM_RESULT_VIDEO,
	HDR_PREARM_RESULT_OTHER_PKT,
	HDR_PREARM_RESULT_TIMEOUT,
	HDR_PREARM_RESULT_CANCEL,
	HDR_PREARM_RESULT_REJECTED,
	HDR_PREARM_RESULT_SDR_VIDEO,
	HDR_PREARM_RESULT_ENTRY_HOLD,
};
#define HDR_PREARM_TIMEOUT_MS		5000
#define HDR_PREARM_MAX_SETTLE_MS	3000
/* a new video's first pass may repeat the held BT.2020 SDR output */
#define HDR_PREARM_SDR_REPEATS		2
static unsigned int hdr_prearm_state;
static unsigned int hdr_prearm_result;
static unsigned int hdr_prearm_settle_ms;
static unsigned int hdr_prearm_sdr_repeats;
static unsigned long hdr_prearm_start;
static unsigned long hdr_prearm_due;
static bool hdr_prearm_entry_hold;
static bool hdr_prearm_audio;
static unsigned int hdr_prearm_audio_gen;
static void hdr_prearm_work_func(struct work_struct *work);
static DECLARE_DELAYED_WORK(hdr_prearm_work, hdr_prearm_work_func);

enum hdmitx_drm_req {
	HDMITX_DRM_REQ_NORMAL,
	HDMITX_DRM_REQ_PREARM,
	HDMITX_DRM_REQ_PREARM_CANCEL,
	HDMITX_DRM_REQ_PREARM_TIMEOUT,
};

static bool hdmitx_drm_is(struct master_display_info_s *data,
	unsigned int tf, unsigned int cf)
{
	return data && !(data->features & BIT(30)) &&
		((data->features >> 8) & 0xff) == tf &&
		((data->features >> 16) & 0xff) == cf;
}

/* A fresh native HDR10 entry from the BT.2020 SDR endpoint, AVI unchanged. */
static bool hdmitx_hdr_prearm_ok(struct hdmitx_dev *hdev)
{
	struct hdmitx_hdr_bypass *b = &hdev->hdr_bypass;

	return b->enabled && b->initialized && !b->closing && !b->failed &&
		hdmitx_hdr_transport_ok(hdev) && !hdmitx_dv_en() &&
		!hdev->hdr10plus_feature && hdr_status_pos != 4 &&
		(hdev->rxcap.hdr_info2.hdr_support & 0x4) &&
		b->endpoint == 1 &&
		b->endpoint_gen == atomic_read(&b->transport_gen) &&
		!b->outstanding && !b->legacy_demand && !b->owed &&
		!hdr_bt2020_exit &&
		hdev->hdmi_last_hdr_mode == 4 && hdev->hdmi_current_hdr_mode == 4 &&
		hdev->hdr_transfer_feature == T_BT2020_10 &&
		hdev->hdr_color_feature == C_BT2020;
}

/* The legacy HDR entry black: hdr_mute_frame frames of the current mode. */
static unsigned int hdmitx_hdr_hold_ms(void)
{
	u64 us;

	if (hdr_mute_frame <= 0)
		return 0;
	us = (u64)hdr_mute_frame * hdmitx_get_frame_duration();
	return min_t(u64, DIV_ROUND_UP_ULL(us, 1000), HDR_PREARM_MAX_SETTLE_MS);
}

/* Like the legacy entry, a nonzero hold also mutes HDMI audio. */
static void hdmitx_hdr_prearm_hold(struct hdmitx_dev *hdev)
{
	hdr_prearm_start = jiffies;
	hdr_prearm_settle_ms = hdmitx_hdr_hold_ms();
	hdmitx_update_video_mute(hdev, HDMITX_MUTE_PREARM, true, false);
	hdr_prearm_audio = hdr_prearm_settle_ms &&
		hdmitx_audio_mute_own(&hdr_prearm_audio_gen);
}

static void hdmitx_hdr_prearm_release(struct hdmitx_dev *hdev,
	unsigned int result)
{
	hdr_prearm_state = HDR_PREARM_IDLE;
	hdr_prearm_result = result;
	hdr_prearm_entry_hold = false;
	hdmitx_update_video_mute(hdev, HDMITX_MUTE_PREARM, false, true);
	/* Only undo our own mute: any later mute/unmute owns the state. */
	if (hdr_prearm_audio)
		hdmitx_audio_unmute_own(hdr_prearm_audio_gen);
	hdr_prearm_audio = false;
	pr_info("hdmitx: hdr prearm released (%u) after %u ms\n", result,
		jiffies_to_msecs(jiffies - hdr_prearm_start));
}

/* A native HDR10 entry that was not pre-armed: hold from its PQ packet. */
static void hdmitx_hdr_entry_hold(struct hdmitx_dev *hdev)
{
	if (hdr_prearm_state != HDR_PREARM_IDLE || hdr_mute_frame <= 0)
		return;
	hdr_prearm_state = HDR_PREARM_SETTLING;
	hdr_prearm_result = HDR_PREARM_RESULT_NONE;
	hdr_prearm_entry_hold = true;
	hdmitx_hdr_prearm_hold(hdev);
	hdr_prearm_due = jiffies + msecs_to_jiffies(hdr_prearm_settle_ms);
	mod_delayed_work(system_wq, &hdr_prearm_work,
			 msecs_to_jiffies(hdr_prearm_settle_ms));
	pr_info("hdmitx: hdr entry hold %u ms\n", hdr_prearm_settle_ms);
}

/*
 * A packet from amvecm while pre-armed. Returns true when it must be
 * swallowed: the output is already PQ and the packet only repeats the
 * BT.2020 SDR output held for the new video's first pass.
 */
static bool hdmitx_hdr_prearm_packet(struct hdmitx_dev *hdev,
	struct master_display_info_s *data)
{
	unsigned long elapsed, settle;

	if (hdr_prearm_state == HDR_PREARM_SETTLING) {
		/* A mode change ends the hold so stock handling applies. */
		if (!data || ((data->features >> 8) & 0xff) != T_SMPTE_ST_2084) {
			cancel_delayed_work(&hdr_prearm_work);
			hdmitx_hdr_prearm_release(hdev,
				HDR_PREARM_RESULT_OTHER_PKT);
		}
		return false;
	}
	if (hdr_prearm_state != HDR_PREARM_WAITING)
		return false;
	if (hdmitx_drm_is(data, T_SMPTE_ST_2084, C_BT2020)) {
		hdr_prearm_state = HDR_PREARM_SETTLING;
		elapsed = jiffies - hdr_prearm_start;
		settle = msecs_to_jiffies(hdr_prearm_settle_ms);
		settle = elapsed < settle ? settle - elapsed : 0;
		hdr_prearm_due = jiffies + settle;
		mod_delayed_work(system_wq, &hdr_prearm_work, settle);
		return false;
	}
	if (hdmitx_drm_is(data, T_BT2020_10, C_BT2020) &&
	    hdr_prearm_sdr_repeats < HDR_PREARM_SDR_REPEATS) {
		hdr_prearm_sdr_repeats++;
		return true;
	}
	hdmitx_hdr_prearm_release(hdev,
		hdmitx_drm_is(data, T_BT2020_10, C_BT2020) ?
		HDR_PREARM_RESULT_SDR_VIDEO : HDR_PREARM_RESULT_OTHER_PKT);
	return false;
}

static struct master_display_info_s hdr_prearm_pq = {
	.features = (1 << 29) | (5 << 26) | (1 << 24) |
		(C_BT2020 << 16) | (T_SMPTE_ST_2084 << 8) | (10 << 0),
};
static struct master_display_info_s hdr_prearm_sdr = {
	.features = (1 << 29) | (5 << 26) | (1 << 24) |
		(C_BT2020 << 16) | (T_BT2020_10 << 8) | (10 << 0),
};

static void hdmitx_set_drm_pkt_req(struct master_display_info_s *data,
	enum hdmitx_hdr_origin origin, enum hdmitx_drm_req req,
	bool *accepted);

struct master_display_info_s hsty_drm_config_data[8];
unsigned int hsty_drm_config_loc, hsty_drm_config_num;
struct master_display_info_s drm_config_data;
static void hdmitx_set_drm_pkt_req(struct master_display_info_s *data,
	enum hdmitx_hdr_origin origin, enum hdmitx_drm_req req,
	bool *accepted)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	struct hdr_info *hdr_info = &hdev->rxcap.hdr_info;
	unsigned char DRM_HB[3] = {0x87, 0x1, 26};
	static unsigned char DRM_DB[26] = {0x0};
	unsigned long flags = 0;
	static unsigned char clear_hdr10plus_flag = 0;
	bool zero, exit;

	hdmi_debug();
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (hdev->hdr_bypass.closing) {
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}
	switch (req) {
	case HDMITX_DRM_REQ_PREARM:
		if (hdr_prearm_state != HDR_PREARM_IDLE ||
		    !hdmitx_hdr_prearm_ok(hdev)) {
			hdr_prearm_result = HDR_PREARM_RESULT_REJECTED;
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
			return;
		}
		if (accepted)
			*accepted = true;
		hdr_prearm_state = HDR_PREARM_WAITING;
		hdr_prearm_result = HDR_PREARM_RESULT_NONE;
		hdr_prearm_sdr_repeats = 0;
		hdr_prearm_entry_hold = false;
		hdmitx_hdr_prearm_hold(hdev);
		hdr_prearm_due = jiffies +
			msecs_to_jiffies(HDR_PREARM_TIMEOUT_MS);
		mod_delayed_work(system_wq, &hdr_prearm_work,
				 msecs_to_jiffies(HDR_PREARM_TIMEOUT_MS));
		pr_info("hdmitx: hdr prearm, settle %u ms\n",
			hdr_prearm_settle_ms);
		data = &hdr_prearm_pq;
		origin = HDMITX_HDR_ORIGIN_PLAIN_HDR10;
		break;
	case HDMITX_DRM_REQ_PREARM_CANCEL:
	case HDMITX_DRM_REQ_PREARM_TIMEOUT:
		/* A timeout from an earlier pre-arm (its work was already
		 * running when that one ended) must not end this one.
		 */
		if (hdr_prearm_state == HDR_PREARM_IDLE ||
		    (req == HDMITX_DRM_REQ_PREARM_TIMEOUT &&
		     time_before(jiffies, hdr_prearm_due))) {
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
			return;
		}
		if (hdr_prearm_state != HDR_PREARM_WAITING) {
			/* A timeout that lost the race with the PQ packet: the
			 * rescheduled work ends the settle. A cancel while video
			 * is playing only shows it.
			 */
			if (req == HDMITX_DRM_REQ_PREARM_CANCEL)
				hdmitx_hdr_prearm_release(hdev,
					HDR_PREARM_RESULT_CANCEL);
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
			return;
		}
		hdmitx_hdr_prearm_release(hdev,
			req == HDMITX_DRM_REQ_PREARM_TIMEOUT ?
			HDR_PREARM_RESULT_TIMEOUT : HDR_PREARM_RESULT_CANCEL);
		/* no HDR video arrived: back to the BT.2020 SDR endpoint */
		data = &hdr_prearm_sdr;
		origin = HDMITX_HDR_ORIGIN_UNKNOWN;
		break;
	default:
		if (hdmitx_hdr_prearm_packet(hdev, data)) {
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
			return;
		}
		break;
	}
	zero = hdmitx_hdr_native(hdev, data, origin, &exit);
	if (exit) {
		hdr_bt2020_exit = true;
		hdr_bt2020_exits++;
	}
	else if (!data || (data->features & BIT(30)) ||
		 ((data->features >> 8) & 0xff) != T_BT2020_10 ||
		 ((data->features >> 16) & 0xff) != C_BT2020) {
		/* An exit cut short never reported HDR off: userspace
		 * still has HDR, so the next report must start from it.
		 * An HDR re-entry keeps mode 4 so it takes the mute that
		 * the already-queued run releases.
		 */
		if (hdr_bt2020_exit && hdev->hdmi_last_hdr_mode == 4 &&
		    (!data ||
		     (((data->features >> 8) & 0xff) != T_SMPTE_ST_2084 &&
		      ((data->features >> 8) & 0xff) != T_HLG)))
			hdev->hdmi_last_hdr_mode = 1;
		hdr_bt2020_exit = false;
	}
	if (data)
		memcpy(&drm_config_data, data,
		       sizeof(struct master_display_info_s));
	else
		memset(&drm_config_data, 0,
		       sizeof(struct master_display_info_s));
	if (hsty_drm_config_loc > 7)
		hsty_drm_config_loc = 0;
	memcpy(&hsty_drm_config_data[hsty_drm_config_loc++],
	       &drm_config_data, sizeof(struct master_display_info_s));
	if (hsty_drm_config_num < 0xfffffff0)
		hsty_drm_config_num++;
	else
		hsty_drm_config_num = 8;

	init_drm_db0(hdev, &DRM_DB[0]);
	if (hdr_status_pos == 4) {
		/* zero hdr10+ VSIF being sent - disable it */
		pr_info("hdmitx_set_drm_pkt: disable hdr10+ zero vsif\n");
		hdev->hwop.setpacket(HDMI_PACKET_VEND, NULL, NULL);
		hdr_status_pos = 0;
	}

	/*
	 *hdr_color_feature: bit 23-16: color_primaries
	 *	1:bt709  0x9:bt2020
	 *hdr_transfer_feature: bit 15-8: transfer_characteristic
	 *	1:bt709 0xe:bt2020-10 0x10:smpte-st-2084 0x12:hlg(todo)
	 */
	if (data) {
		if ((hdev->hdr_transfer_feature !=
			((data->features >> 8) & 0xff)) ||
			(hdev->hdr_color_feature !=
			((data->features >> 16) & 0xff)) ||
			(hdev->colormetry !=
			((data->features >> 30) & 0x1))) {
			hdev->hdr_transfer_feature =
				(data->features >> 8) & 0xff;
			hdev->hdr_color_feature =
				(data->features >> 16) & 0xff;
			hdev->colormetry =
				(data->features >> 30) & 0x1;
			pr_info("hdmitx_set_drm_pkt: tf=%d, cf=%d, colormetry=%d\n",
				hdev->hdr_transfer_feature,
				hdev->hdr_color_feature,
				hdev->colormetry);
		}
	} else {
		pr_info("hdmitx_set_drm_pkt: disable drm pkt\n");
	}

	hdr_status_pos = 1;
	/* if VSIF/DV or VSIF/HDR10P packet is enabled, disable it */
	if (hdmitx_dv_en()) {
		update_current_para(hdev);
		hdev->hwop.cntlconfig(hdev, CONF_AVI_RGBYCC_INDIC,
			hdev->para->cs);
/* if using VSIF/DOVI, then only clear DV_VS10_SIG, else disable VSIF */
		if (hdev->hwop.cntlconfig(hdev, CONF_CLR_DV_VS10_SIG, 0) == 0)
			hdev->hwop.setpacket(HDMI_PACKET_VEND, NULL, NULL);
	}

	/* hdr10+ content on a hdr10 sink case */
	if (hdev->hdr_transfer_feature == 0x30) {
		if (hdr_info->hdr10plus_info.ieeeoui != 0x90848B ||
		    hdr_info->hdr10plus_info.application_version != 1) {
			hdev->hdr_transfer_feature = T_SMPTE_ST_2084;
			pr_info("hdmitx_set_drm_pkt: HDR10+ not supported, treat as hdr10\n");
		}
	}

	if (!data || !hdev->rxcap.hdr_info2.hdr_support) {
		DRM_HB[1] = 0;
		DRM_HB[2] = 0;
		DRM_DB[0] = 0;
		clear_hdr10plus_flag = 1;
		hdev->colormetry = 0;
		hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM, NULL, NULL);
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AVI_BT2020, hdev->colormetry);
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}

	/*SDR*/
	if (hdev->hdr_transfer_feature == T_BT709 &&
		hdev->hdr_color_feature == C_BT709) {
		/* send zero drm only for HDR->SDR transition; mode 4 stays
		 * until the worker finishes, so queue its exit only once
		 * (the AVI colorimetry is still cleared every time).
		 */
		if ((DRM_DB[0] == 0x02) || (DRM_DB[0] == 0x03) || clear_hdr10plus_flag ||
		    hdev->hdmi_current_hdr_mode == 4) {
			bool dup = hdev->hdmi_current_hdr_mode == 4 &&
				hdr_sdr2020_709_queued;

			if (!dup)
				pr_info("hdmitx_set_drm_pkt: HDR->SDR, DRM_DB[0]=%d\n",
					DRM_DB[0]);
			hdev->colormetry = 0;
			hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020, 0);
			if (!dup && hdmitx_queue_hdr(hdev, false) &&
			    hdev->hdmi_current_hdr_mode == 4)
				hdr_sdr2020_709_queued = true;
			DRM_DB[0] = 0;
			clear_hdr10plus_flag = 0;
		}
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}

	DRM_DB[1] = 0x0;
	DRM_DB[2] = GET_LOW8BIT(data->primaries[0][0]);
	DRM_DB[3] = GET_HIGH8BIT(data->primaries[0][0]);
	DRM_DB[4] = GET_LOW8BIT(data->primaries[0][1]);
	DRM_DB[5] = GET_HIGH8BIT(data->primaries[0][1]);
	DRM_DB[6] = GET_LOW8BIT(data->primaries[1][0]);
	DRM_DB[7] = GET_HIGH8BIT(data->primaries[1][0]);
	DRM_DB[8] = GET_LOW8BIT(data->primaries[1][1]);
	DRM_DB[9] = GET_HIGH8BIT(data->primaries[1][1]);
	DRM_DB[10] = GET_LOW8BIT(data->primaries[2][0]);
	DRM_DB[11] = GET_HIGH8BIT(data->primaries[2][0]);
	DRM_DB[12] = GET_LOW8BIT(data->primaries[2][1]);
	DRM_DB[13] = GET_HIGH8BIT(data->primaries[2][1]);
	DRM_DB[14] = GET_LOW8BIT(data->white_point[0]);
	DRM_DB[15] = GET_HIGH8BIT(data->white_point[0]);
	DRM_DB[16] = GET_LOW8BIT(data->white_point[1]);
	DRM_DB[17] = GET_HIGH8BIT(data->white_point[1]);
	DRM_DB[18] = GET_LOW8BIT(data->luminance[0]);
	DRM_DB[19] = GET_HIGH8BIT(data->luminance[0]);
	DRM_DB[20] = GET_LOW8BIT(data->luminance[1]);
	DRM_DB[21] = GET_HIGH8BIT(data->luminance[1]);
	DRM_DB[22] = GET_LOW8BIT(data->max_content);
	DRM_DB[23] = GET_HIGH8BIT(data->max_content);
	DRM_DB[24] = GET_LOW8BIT(data->max_frame_average);
	DRM_DB[25] = GET_HIGH8BIT(data->max_frame_average);

	/* bt2020 + gamma transfer */
	if (hdev->hdr_transfer_feature == T_BT709 &&
		hdev->hdr_color_feature == C_BT2020) {
		if (hdev->sdr_hdr_feature == 0) {
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				NULL, NULL);
			hdmitx_device.hwop.cntlconfig(&hdmitx_device,
				CONF_AVI_BT2020, SET_AVI_BT2020);
		} else if (hdev->sdr_hdr_feature == 1) {
			memset(DRM_DB, 0, sizeof(DRM_DB));
			hdev->hwop.setpacket(HDMI_PACKET_DRM,
				DRM_DB, DRM_HB);
			hdev->hwop.cntlconfig(&hdmitx_device,
				CONF_AVI_BT2020, SET_AVI_BT2020);
		} else {
			DRM_DB[0] = 0x02; /* SMPTE ST 2084 */
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				DRM_DB, DRM_HB);
			hdmitx_device.hwop.cntlconfig(&hdmitx_device,
				CONF_AVI_BT2020, SET_AVI_BT2020);
		}
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}

	/*must clear hdr mode*/
	hdev->hdmi_current_hdr_mode = 0;

	/* SMPTE ST 2084 and (BT2020 or NON_STANDARD) */
	if (hdev->rxcap.hdr_info2.hdr_support & 0x4) {
		if (hdev->hdr_transfer_feature == T_SMPTE_ST_2084 &&
			hdev->hdr_color_feature == C_BT2020)
			hdev->hdmi_current_hdr_mode = 1;
		else if (hdev->hdr_transfer_feature == T_SMPTE_ST_2084 &&
			hdev->hdr_color_feature != C_BT2020)
			hdev->hdmi_current_hdr_mode = 2;
	}

	/* HLG */
	if (hdev->rxcap.hdr_info2.hdr_support & 0x8) {
		if (hdev->hdr_color_feature == C_BT2020 &&
			hdev->hdr_transfer_feature == T_HLG)
			hdev->hdmi_current_hdr_mode = 3;
	}

	/* BT2020-10 */
	if (hdev->hdr_color_feature == C_BT2020 &&
		hdev->hdr_transfer_feature == T_BT2020_10)
		hdev->hdmi_current_hdr_mode = 4;

	switch (hdev->hdmi_current_hdr_mode) {
	case 1:
		/*standard HDR*/
		DRM_DB[0] = 0x02; /* SMPTE ST 2084 */
		hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
			DRM_DB, DRM_HB);
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AVI_BT2020, SET_AVI_BT2020);
		break;
	case 2:
		/*non standard*/
		DRM_DB[0] = 0x02; /* no standard SMPTE ST 2084 */
		hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
			DRM_DB, DRM_HB);
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AVI_BT2020, CLR_AVI_BT2020);
		break;
	case 3:
		/*HLG*/
		DRM_DB[0] = 0x03;/* HLG is 0x03 */
		hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
			DRM_DB, DRM_HB);
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AVI_BT2020, SET_AVI_BT2020);
		break;
	case 4:
		/*BT2020-10*/
		if (exit) {
			memset(DRM_DB, 0, sizeof(DRM_DB));
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				DRM_DB, DRM_HB);
			hdmitx_device.hwop.cntlconfig(&hdmitx_device,
				CONF_AVI_BT2020, SET_AVI_BT2020);
			/* No mute: hdr_work_func ends the zero DRM and reports HDR off. */
			if (!hdmitx_queue_hdr(hdev, false)) {
				/* No worker to end the zero DRM: end it now.
				 * May run in vsync IRQ, so no uevent here;
				 * last mode stays HDR for the next report.
				 */
				hdr_bt2020_exit = false;
				hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
					NULL, NULL);
			} else {
				hdev->hdmi_last_hdr_mode = 4;
			}
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
			return;
		}
		if (hdr_bt2020_exit) {
			/* repeat before the delayed disable: keep zero DRM */
			memset(DRM_DB, 0, sizeof(DRM_DB));
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				DRM_DB, DRM_HB);
		} else {
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				NULL, NULL);
		}
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AVI_BT2020, SET_AVI_BT2020);
		break;
	case 0:
	default:
		/*other case*/
		hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM, NULL, NULL);
		hdmitx_device.hwop.cntlconfig(&hdmitx_device,
			CONF_AVI_BT2020, CLR_AVI_BT2020);
		break;
	}

	/* if sdr/hdr mode change ,notify uevent to userspace*/
	if (hdev->hdmi_current_hdr_mode != hdev->hdmi_last_hdr_mode) {
		if (zero && hdev->hdmi_current_hdr_mode == 1) {
			if (hdev->hdr_bypass.zero_active ||
			    hdmitx_queue_hdr(hdev, true)) {
				hdmitx_hdr_entry_hold(hdev);
				spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
				return;
			}
		}
		if (hdr_mute_frame) {
			hdev->hdr_bypass.owed = true;
			hdmitx_hdr_advance(hdev, &hdev->hdr_bypass.assertions);
			hdmitx_video_mute_op(0);
			hdmitx_audio_mute_op(0);
		}
		/* No running or pending work will release the mute: undo it. */
		if (!hdmitx_queue_hdr(hdev, false) &&
		    !hdev->hdr_bypass.outstanding && hdr_mute_frame) {
			hdev->hdr_bypass.owed = false;
			hdmitx_video_mute_op(1);
			hdmitx_audio_mute_op(1);
		}
	}
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
}

static void hdmitx_set_drm_pkt_from(struct master_display_info_s *data,
	enum hdmitx_hdr_origin origin)
{
	hdmitx_set_drm_pkt_req(data, origin, HDMITX_DRM_REQ_NORMAL, NULL);
}

static void hdmitx_set_drm_pkt(struct master_display_info_s *data)
{
	hdmitx_set_drm_pkt_from(data, HDMITX_HDR_ORIGIN_UNKNOWN);
}

static void hdr_prearm_work_func(struct work_struct *work)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	unsigned long flags;
	unsigned int state;

	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	state = hdr_prearm_state;
	/* A run left over from an earlier pre-arm: the newer one is queued. */
	if (time_before(jiffies, hdr_prearm_due))
		state = HDR_PREARM_IDLE;
	if (state == HDR_PREARM_SETTLING)
		hdmitx_hdr_prearm_release(hdev, hdr_prearm_entry_hold ?
					  HDR_PREARM_RESULT_ENTRY_HOLD :
					  HDR_PREARM_RESULT_VIDEO);
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	if (state == HDR_PREARM_WAITING)
		hdmitx_set_drm_pkt_req(NULL, HDMITX_HDR_ORIGIN_UNKNOWN,
				       HDMITX_DRM_REQ_PREARM_TIMEOUT, NULL);
}

/* Suspend, plugout and teardown: release only, the caller clears packets. */
static void hdmitx_hdr_prearm_close(struct hdmitx_dev *hdev)
{
	unsigned long flags;

	cancel_delayed_work_sync(&hdr_prearm_work);
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (hdr_prearm_state != HDR_PREARM_IDLE)
		hdmitx_hdr_prearm_release(hdev, HDR_PREARM_RESULT_CANCEL);
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
}

/* Full modeset or policy off: cancel, returning a waiting pre-arm to SDR. */
static void hdmitx_hdr_prearm_abort(struct hdmitx_dev *hdev)
{
	cancel_delayed_work_sync(&hdr_prearm_work);
	hdmitx_set_drm_pkt_req(NULL, HDMITX_HDR_ORIGIN_UNKNOWN,
			       HDMITX_DRM_REQ_PREARM_CANCEL, NULL);
}

/* DV or HDR10+ takes over the output: drop the pre-arm (edid_spinlock). */
static void hdmitx_hdr_prearm_other_locked(struct hdmitx_dev *hdev)
{
	if (hdr_prearm_state == HDR_PREARM_IDLE)
		return;
	cancel_delayed_work(&hdr_prearm_work);
	hdmitx_hdr_prearm_release(hdev, HDR_PREARM_RESULT_OTHER_PKT);
}

#ifdef HDMITX_NATIVE_HDR_PROVENANCE
bool hdmitx_hdr_packet_from(struct vout_device_s *provider,
	struct master_display_info_s *data, enum hdmitx_hdr_origin origin)
{
	if (provider != &hdmitx_vdev ||
	    origin != HDMITX_HDR_ORIGIN_PLAIN_HDR10)
		return false;
	hdmitx_set_drm_pkt_from(data, origin);
	return true;
}

/* Is the HDMI wire format YCbCr? The TX RGB CSC is BT.709-only. */
bool hdmitx_wire_ycbcr(struct vout_device_s *provider)
{
	int cs = READ_ONCE(hdmitx_wire_cs);

	return provider == &hdmitx_vdev && cs >= 0 && cs != COLORSPACE_RGB444;
}
#endif

static void hdmitx_read_current_para(struct hdmitx_dev *hdev, bool ordinary)
{
	struct vinfo_s *info = NULL;
	unsigned char mode[32];

	info = hdmitx_get_current_vinfo();
	if (info == NULL)
		return;

	memset(mode, 0, sizeof(mode));
	strncpy(mode, info->name, sizeof(mode) - 1);
	if (strstr(hdev->fmt_attr, "420")) {
		if (strstr(mode, "420") == NULL)
			strncat(mode, "420", 3);
	}
	hdev->para = hdmi_get_fmt_name(mode, hdev->fmt_attr);
	if (ordinary) {
		if (xbmc_aml_linux_force_422) {
			hdev->para->cs = COLORSPACE_YUV422;
			hdev->para->cd = COLORDEPTH_36B;
		}
		hdmitx_apply_edid_color(hdev, hdmitx_edid_vic_tab_map_vic(mode));
		hdmitx_fit_tmds_budget(hdev);
	}
}

/* Restore the ordinary HDMI format when leaving a Dolby Vision tunnel. */
void update_current_para(struct hdmitx_dev *hdev)
{
	hdmitx_read_current_para(hdev, true);
}

/* A reconnect must use the newly read sink capabilities. */
#ifdef CONFIG_AMLOGIC_MEDIA_ENHANCEMENT_DOLBYVISION
static bool hdmitx_sink_supports_std_dv(const struct hdmitx_dev *hdev)
{
	const struct dv_info *dv = &hdev->rxcap.dv_info;

	if (dv->ieeeoui != DV_IEEE_OUI || dv->block_flag != CORRECT)
		return false;
	return dv->ver == 0 ||
		(dv->ver == 1 && (dv->length == 0xb || dv->length == 0xe)) ||
		(dv->ver == 2 && (dv->Interface == 2 || dv->Interface == 3));
}

#endif

static bool hdmitx_dv_reconnect_allowed(const struct hdmitx_dev *hdev)
{
#ifdef CONFIG_AMLOGIC_MEDIA_ENHANCEMENT_DOLBYVISION
	int mode = get_dolby_vision_mode();

	return !hdev->hpd_lock && !hdev->bist_lock &&
		!xbmc_dv_non_ipt && !xbmc_aml_linux_force_422 &&
		is_dolby_vision_enable() && is_dolby_vision_on() &&
		(mode == DOLBY_VISION_OUTPUT_MODE_IPT ||
		 mode == DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL) &&
		hdmitx_sink_supports_std_dv(hdev);
#else
	(void)hdev;
	return false;
#endif
}

/* Called with edid_spinlock held; the VSIF callback can run in IRQ context. */
static void hdmitx_queue_dv_reconnect(struct hdmitx_dev *hdev)
{
	if (hdev->dv_reconnect_pending &&
	    hdev->hdmi_current_eotf_type == EOTF_T_DOLBYVISION &&
	    hdev->hdmi_current_tunnel_mode == RGB_8BIT &&
	    hdmitx_dv_reconnect_allowed(hdev))
		schedule_work(&hdev->work_dv_reconnect);
}

static void hdmitx_dv_reconnect_work(struct work_struct *work)
{
	struct hdmitx_dev *hdev = container_of(work, struct hdmitx_dev,
		work_dv_reconnect);
	unsigned long flags;
	bool repair = false;

	/* Serialize with unplug/plug and never sleep under edid_spinlock. */
	mutex_lock(&setclk_mutex);
	if (!hdev->hwop.cntlmisc(hdev, MISC_HPD_GPI_ST, 0))
		goto out;
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (hdev->dv_reconnect_pending && hdev->hpd_state && hdev->ready) {
		repair = hdmitx_dv_reconnect_allowed(hdev) &&
			hdev->hdmi_current_eotf_type == EOTF_T_DOLBYVISION &&
			hdev->hdmi_current_tunnel_mode == RGB_8BIT;
		/* Consume before modeset so fresh VSIFs cannot create a loop. */
		hdev->dv_reconnect_pending = false;
		if (repair)
			hdev->ready = 0;
	}
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	if (repair) {
		pr_info("DV: restoring RGB8 transport after HDMI reconnect\n");
		set_disp_mode_auto_locked();
#ifdef CONFIG_AMLOGIC_MEDIA_ENHANCEMENT_DOLBYVISION
		/* Modeset replaces AVI; request current metadata, not a saved VSIF. */
		dolby_vision_set_toggle_flag(3);
#endif
	}
out:
	mutex_unlock(&setclk_mutex);
}

static void hdmitx_cancel_dv_reconnect(struct hdmitx_dev *hdev)
{
	unsigned long flags;

	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	hdev->hpd_lock = 1;
	hdev->dv_reconnect_pending = false;
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	cancel_work_sync(&hdev->work_dv_reconnect);
	/* An in-flight modeset may have set ready again before cancellation. */
	hdev->ready = 0;
}

struct vsif_debug_save vsif_debug_info;
struct vsif_debug_save hsty_vsif_config_data[8];
unsigned int hsty_vsif_config_loc, hsty_vsif_config_num;
void hdmitx_set_vsif_pkt(enum eotf_type type,
	enum mode_type tunnel_mode, struct dv_vsif_para *data, bool signal_sdr)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	struct dv_vsif_para para = {0};
	unsigned char VEN_HB[3] = {0x81, 0x01};
	unsigned char VEN_DB1[24] = {0x00};
	unsigned char VEN_DB2[27] = {0x00};
	unsigned char len = 0;
	unsigned int vic = hdev->cur_VIC;
	unsigned int hdmi_vic_4k_flag = 0;
	static enum eotf_type ltype = EOTF_T_NULL;
	static uint8_t ltmode = -1;
	enum hdmi_tf_type hdr_type = HDMI_NONE;
	unsigned long flags = 0;

	hdmi_debug();
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (hdev->bist_lock) {
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}
	if (data == NULL)
		memcpy(&vsif_debug_info.data, &para,
		       sizeof(struct dv_vsif_para));
	else
		memcpy(&vsif_debug_info.data, data,
		       sizeof(struct dv_vsif_para));
	vsif_debug_info.type = type;
	vsif_debug_info.tunnel_mode = tunnel_mode;
	vsif_debug_info.signal_sdr = signal_sdr;
	if (type != EOTF_T_NULL)
		hdmitx_hdr_prearm_other_locked(hdev);
	/* A repeated plain NULL VSIF rewrites only the VSIF it already sent
	 * and leaves the AVI alone, so it keeps the native endpoint.
	 */
	if (type != EOTF_T_NULL || signal_sdr ||
	    hdev->hdmi_current_eotf_type != type ||
	    hdev->hdmi_current_tunnel_mode != tunnel_mode ||
	    hdev->hdmi_current_signal_sdr != signal_sdr)
		hdmitx_hdr_forget(hdev);

	if (hsty_vsif_config_loc > 7)
		hsty_vsif_config_loc = 0;
	memcpy(&hsty_vsif_config_data[hsty_vsif_config_loc++],
	       &vsif_debug_info, sizeof(struct vsif_debug_save));
	if (hsty_vsif_config_num < 0xfffffff0)
		hsty_vsif_config_num++;
	else
		hsty_vsif_config_num = 8;

	if (hdev->ready == 0) {
		ltype = EOTF_T_NULL;
		ltmode = -1;
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}
	if (hdev->rxcap.dv_info.ieeeoui != DV_IEEE_OUI) {
		if ((type == 0) && !data && signal_sdr)
			pr_info("TV not support DV, clr dv_vsif\n");
	}
	if ((hdev->chip_type) < MESON_CPU_ID_GXL) {
		pr_info("hdmitx: not support DolbyVision\n");
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}

	if ((hdev->hdmi_current_eotf_type != type) ||
		(hdev->hdmi_current_tunnel_mode != tunnel_mode) ||
		(hdev->hdmi_current_signal_sdr != signal_sdr)) {
		hdev->hdmi_current_eotf_type = type;
		hdev->hdmi_current_tunnel_mode = tunnel_mode;
		hdev->hdmi_current_signal_sdr = signal_sdr;
		pr_info("hdmitx_set_vsif_pkt: type=%d, tunnel_mode=%d, signal_sdr=%d\n",
			type, tunnel_mode, signal_sdr);
	}
	hdr_status_pos = 2;

	/* if DRM/HDR packet is enabled, disable it */
	hdr_type = hdmitx_get_cur_hdr_st();
	if ((hdr_type != HDMI_NONE) && (hdr_type != HDMI_HDR_SDR)) {
		hdmitx_hdr_forget(hdev);
		hdev->hdr_transfer_feature = T_BT709;
		hdev->hdr_color_feature = C_BT709;
		hdev->colormetry = 0;
		hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020, hdev->colormetry);
		hdmitx_queue_hdr(hdev, false);
	}

	/*ver0 and ver1_15 and ver1_12bit with ll= 0 use hdmi 1.4b VSIF*/
	if (!(type == EOTF_T_LL_MODE && hdmitx_lldv_vsif_omit()) &&
	    ((hdev->rxcap.dv_info.ver == 0) ||
	    ((hdev->rxcap.dv_info.ver == 1) &&
	    (hdev->rxcap.dv_info.length == 0xE)) ||
	    ((hdev->rxcap.dv_info.ver == 1) &&
	    (hdev->rxcap.dv_info.length == 0xB) &&
	    (hdev->rxcap.dv_info.low_latency == 0)))) {
		if ((vic == HDMI_3840x2160p30_16x9) ||
		    (vic == HDMI_3840x2160p25_16x9) ||
		    (vic == HDMI_3840x2160p24_16x9) ||
		    (vic == HDMI_4096x2160p24_256x135))
			hdmi_vic_4k_flag = 1;

		switch (type) {
		case EOTF_T_DOLBYVISION:
			len = 0x18;
			hdev->dv_src_feature = 1;
			break;
		case EOTF_T_HDR10:
		case EOTF_T_SDR:
		case EOTF_T_NULL:
		default:
			len = 0x05;
			hdev->dv_src_feature = 0;
			break;
		}

		VEN_HB[2] = len;
		VEN_DB1[0] = 0x03;
		VEN_DB1[1] = 0x0c;
		VEN_DB1[2] = 0x00;
		VEN_DB1[3] = 0x00;

		if (hdmi_vic_4k_flag) {
			VEN_DB1[3] = 0x20;
			if (vic == HDMI_3840x2160p30_16x9)
				VEN_DB1[4] = 0x1;
			else if (vic == HDMI_3840x2160p25_16x9)
				VEN_DB1[4] = 0x2;
			else if (vic == HDMI_3840x2160p24_16x9)
				VEN_DB1[4] = 0x3;
			else/*vic == HDMI_4096x2160p24_256x135*/
				VEN_DB1[4] = 0x4;
		}
		if (type == EOTF_T_DV_AHEAD) {
			hdev->hwop.setpacket(HDMI_PACKET_VEND, VEN_DB1, VEN_HB);
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
			return;
		}
		if (type == EOTF_T_DOLBYVISION) {
			/*first disable drm package*/
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				NULL, NULL);
			hdev->hwop.setpacket(HDMI_PACKET_VEND, VEN_DB1, VEN_HB);

			if (dovi_tv_led_no_colorimetry) {
				/* Clear the Colorimetry flags for TV-LED config */
				hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020, 
					SET_AVI_NO_CM);
			} else {
				if (dovi_tv_led_bt2020) {
					/* Dolby Vision Source System-on-Chip Platform Kit Version 2.6:
				 	* 4.4.1 Expected AVI-IF for Dolby Vision output, need BT2020 for DV
				 	*/
					hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
						SET_AVI_BT2020);/*BT.2020*/
				} else {
					/* BT.2020 flag should not be used for TV-LED config */
					hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
						CLR_AVI_BT2020);
				}
			}

			if (tunnel_mode == RGB_8BIT) {
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC,
					COLORSPACE_RGB444);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_Q01,
					RGB_RANGE_FUL);
			} else {
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC,
					COLORSPACE_YUV422);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_YQ01,
					YCC_RANGE_FUL);
			}
		} else {
			if (hdmi_vic_4k_flag)
				hdev->hwop.setpacket(
					HDMI_PACKET_VEND, VEN_DB1, VEN_HB);
			else
				hdev->hwop.setpacket(
					HDMI_PACKET_VEND, NULL, NULL);
			if (signal_sdr) {
				pr_info("hdmitx: H14b VSIF, switching signal to SDR\n");
				update_current_para(hdev);
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC, hdev->para->cs);
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_Q01, RGB_RANGE_DEFAULT);
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_YQ01, YCC_RANGE_LIM);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
					CLR_AVI_BT2020);/*BT709*/
			}
		}

	}
	/*ver1_12  with low_latency = 1 and ver2 use Dolby VSIF*/
	if ((hdev->rxcap.dv_info.ver == 2) ||
	    ((hdev->rxcap.dv_info.ver == 1) &&
	    (hdev->rxcap.dv_info.length == 0xB) &&
	    (hdev->rxcap.dv_info.low_latency == 1)) ||
	    (type == EOTF_T_LL_MODE)) {
		if (data == NULL)
			data = &para;
		len = 0x1b;

		switch (type) {
		case EOTF_T_DOLBYVISION:
		case EOTF_T_LL_MODE:
			hdev->dv_src_feature = 1;
			break;
		case EOTF_T_HDR10:
		case EOTF_T_SDR:
		case EOTF_T_NULL:
		default:
			hdev->dv_src_feature = 0;
			break;
		}
		VEN_HB[2] = len;
		VEN_DB2[0] = 0x46;
		VEN_DB2[1] = 0xd0;
		VEN_DB2[2] = 0x00;
		if (data->ver2_l11_flag == 1) {
		        VEN_DB2[3] = (data->vers.ver2_l11.low_latency) |
				(data->vers.ver2_l11.dobly_vision_signal << 1);
		        VEN_DB2[4] = (data->vers.ver2_l11.eff_tmax_PQ_hi)
				| (data->vers.ver2_l11.auxiliary_MD_present << 6)
				| (data->vers.ver2_l11.backlt_ctrl_MD_present << 7)
				| 0x20; /*L11_MD_Present*/
			VEN_DB2[5] = data->vers.ver2_l11.eff_tmax_PQ_low;
			VEN_DB2[6] = data->vers.ver2_l11.auxiliary_runmode;
			VEN_DB2[7] = data->vers.ver2_l11.auxiliary_runversion;
			VEN_DB2[8] = data->vers.ver2_l11.auxiliary_debug0;
			VEN_DB2[9] = (data->vers.ver2_l11.content_type)
				| (data->vers.ver2_l11.content_sub_type << 4);
			VEN_DB2[10] = (data->vers.ver2_l11.intended_white_point)
				| (data->vers.ver2_l11.crf << 4);
			VEN_DB2[11] = data->vers.ver2_l11.l11_byte2;
			VEN_DB2[12] = data->vers.ver2_l11.l11_byte3;
		} else {
			VEN_DB2[3] = (data->vers.ver2.low_latency) |
				(data->vers.ver2.dobly_vision_signal << 1);
			VEN_DB2[4] = (data->vers.ver2.eff_tmax_PQ_hi)
				| (data->vers.ver2.auxiliary_MD_present << 6)
				| (data->vers.ver2.backlt_ctrl_MD_present << 7);
			VEN_DB2[5] = data->vers.ver2.eff_tmax_PQ_low;
			VEN_DB2[6] = data->vers.ver2.auxiliary_runmode;
			VEN_DB2[7] = data->vers.ver2.auxiliary_runversion;
			VEN_DB2[8] = data->vers.ver2.auxiliary_debug0;
		}
		if (type == EOTF_T_DV_AHEAD) {
			hdev->hwop.setpacket(HDMI_PACKET_VEND, VEN_DB2, VEN_HB);
			spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
			return;
		}
		/*Dolby Vision standard case*/
		if (type == EOTF_T_DOLBYVISION) {
			/*first disable drm package*/
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				NULL, NULL);
			hdev->hwop.setpacket(HDMI_PACKET_VEND, VEN_DB2, VEN_HB);

			if (dovi_tv_led_no_colorimetry) {
				/* Clear the Colorimetry flags for TV-LED config */
				hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020, 
					SET_AVI_NO_CM);
			} else {
				if (dovi_tv_led_bt2020) {
					/* Dolby Vision Source System-on-Chip Platform Kit Version 2.6:
				 	* 4.4.1 Expected AVI-IF for Dolby Vision output, need BT2020 for DV
				 	*/
					hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
						SET_AVI_BT2020);/*BT.2020*/
				} else {
					/* BT.2020 flag should not be used for TV-LED config */
					hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
						CLR_AVI_BT2020);
				}
			}

			if (tunnel_mode == RGB_8BIT) {/*RGB444*/
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC,
					COLORSPACE_RGB444);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_Q01,
					RGB_RANGE_FUL);
			} else {/*YUV422*/
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC,
					COLORSPACE_YUV422);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_YQ01,
					YCC_RANGE_FUL);
			}
		}
		/*Dolby Vision low-latency case*/
		else if  (type == EOTF_T_LL_MODE) {
			/*first disable drm package*/
			hdmitx_device.hwop.setpacket(HDMI_PACKET_DRM,
				NULL, NULL);
			hdev->hwop.setpacket(HDMI_PACKET_VEND, VEN_DB2, VEN_HB);
			/* Dolby vision HDMI Signaling Case25,
			 * UCD323 not declare bt2020 colorimetry,
			 * need to forcely send BT.2020
			 */
			hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
				SET_AVI_BT2020);/*BT2020*/
			/* Signal what the modeset sends for this tunnel. */
			tunnel_mode = hdmitx_fit_dv_tunnel(hdev, tunnel_mode);
			if (tunnel_mode == RGB_10_12BIT) {/*10/12bit RGB444*/
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC,
					COLORSPACE_RGB444);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_Q01,
					RGB_RANGE_LIM);
			} else if (tunnel_mode == YUV444_10_12BIT) {
				/*10/12bit YUV444*/
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC,
					COLORSPACE_YUV444);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_YQ01,
					YCC_RANGE_LIM);
			} else {/*YUV422*/
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC,
					COLORSPACE_YUV422);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_YQ01,
					YCC_RANGE_LIM);
			}
		}
		/*SDR case*/
		else {
			pr_info("hdmitx: Dolby VSIF, VEN_DB2[3]) = %d\n",
				VEN_DB2[3]);
			hdev->hwop.setpacket(
				HDMI_PACKET_VEND, VEN_DB2, VEN_HB);
			if (signal_sdr) {
				pr_info("hdmitx: Dolby VSIF, switching signal to SDR\n");
				update_current_para(hdev);
				pr_info("vic:%d, cd:%d, cs:%d, cr:%d\n",
					hdev->para->vic, hdev->para->cd,
					hdev->para->cs, hdev->para->cr);
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_RGBYCC_INDIC, hdev->para->cs);
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_Q01, RGB_RANGE_DEFAULT);
				hdev->hwop.cntlconfig(hdev,
					CONF_AVI_YQ01, YCC_RANGE_LIM);
				hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
				CLR_AVI_BT2020);/*BT709*/
			}
		}
	}
	hdmitx_queue_dv_reconnect(hdev);
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
}

struct hdr10plus_para hdr10p_config_data;
struct hdr10plus_para hsty_hdr10p_config_data[8];
unsigned int hsty_hdr10p_config_loc, hsty_hdr10p_config_num;
static void hdmitx_set_hdr10plus_pkt(unsigned int flag,
	struct hdr10plus_para *data)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	unsigned char VEN_HB[3] = {0x81, 0x01, 0x1b};
	unsigned char VEN_DB[27] = {0x00};

	hdmi_debug();
	if (hdev->bist_lock)
		return;
	if (data && flag == HDR10_PLUS_ENABLE_VSIF) {
		unsigned long flags;

		/* HDR10+ instead of the pre-armed HDR10 ends the wait; once
		 * the PQ packet arrived the settle hold still runs.
		 */
		spin_lock_irqsave(&hdev->edid_spinlock, flags);
		if (hdr_prearm_state == HDR_PREARM_WAITING)
			hdmitx_hdr_prearm_other_locked(hdev);
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	}
	if (data)
		memcpy(&hdr10p_config_data, data,
		       sizeof(struct hdr10plus_para));
	else
		memset(&hdr10p_config_data, 0,
		       sizeof(struct hdr10plus_para));
	if (hsty_hdr10p_config_loc > 7)
		hsty_hdr10p_config_loc = 0;
	memcpy(&hsty_hdr10p_config_data[hsty_hdr10p_config_loc++],
	       &hdr10p_config_data, sizeof(struct hdr10plus_para));
	if (hsty_hdr10p_config_num < 0xfffffff0)
		hsty_hdr10p_config_num++;
	else
		hsty_hdr10p_config_num = 8;

	if (flag == HDR10_PLUS_ZERO_VSIF || !data || !flag) {
		unsigned long flags;
		bool zero = flag == HDR10_PLUS_ZERO_VSIF;

		/* Transition-only: the AVI colorimetry changes under any
		 * native endpoint, so serialise with it and drop it.
		 */
		spin_lock_irqsave(&hdev->edid_spinlock, flags);
		hdmitx_hdr_forget(hdev);
		if (zero) {
			/* needed during hdr10+ to sdr transition */
			pr_info("hdmitx_set_hdr10plus_pkt: zero vsif\n");
			hdev->hwop.setpacket(HDMI_PACKET_VEND, VEN_DB, VEN_HB);
		} else {
			pr_info("hdmitx_set_hdr10plus_pkt: null vsif\n");
			hdev->hwop.setpacket(HDMI_PACKET_VEND, NULL, NULL);
		}
		hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
			CLR_AVI_BT2020);
		hdev->hdr10plus_feature = 0;
		if (zero)
			hdr_status_pos = 4;
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}

	if (hdr10plus_vsif_hold && flag == 1) {
		if (hdev->hdr10plus_feature != 1)
			pr_info("hdmitx_set_hdr10plus_pkt: held (mode switch)\n");
		hdev->hdr10plus_feature = 1;
		hdr_status_pos = 3;
		return;
	}

	if (hdev->hdr10plus_feature != 1)
		pr_info("hdmitx_set_hdr10plus_pkt: flag = %d\n", flag);
	hdev->hdr10plus_feature = 1;
	hdr_status_pos = 3;

	VEN_DB[0] = 0x8b;
	VEN_DB[1] = 0x84;
	VEN_DB[2] = 0x90;

	VEN_DB[3] = ((data->application_version & 0x3) << 6) |
		 ((data->targeted_max_lum & 0x1f) << 1);
	VEN_DB[4] = data->average_maxrgb;
	VEN_DB[5] = data->distribution_values[0];
	VEN_DB[6] = data->distribution_values[1];
	VEN_DB[7] = data->distribution_values[2];
	VEN_DB[8] = data->distribution_values[3];
	VEN_DB[9] = data->distribution_values[4];
	VEN_DB[10] = data->distribution_values[5];
	VEN_DB[11] = data->distribution_values[6];
	VEN_DB[12] = data->distribution_values[7];
	VEN_DB[13] = data->distribution_values[8];
	VEN_DB[14] = ((data->num_bezier_curve_anchors & 0xf) << 4) |
		((data->knee_point_x >> 6) & 0xf);
	VEN_DB[15] = ((data->knee_point_x & 0x3f) << 2) |
		((data->knee_point_y >> 8) & 0x3);
	VEN_DB[16] = data->knee_point_y  & 0xff;
	VEN_DB[17] = data->bezier_curve_anchors[0];
	VEN_DB[18] = data->bezier_curve_anchors[1];
	VEN_DB[19] = data->bezier_curve_anchors[2];
	VEN_DB[20] = data->bezier_curve_anchors[3];
	VEN_DB[21] = data->bezier_curve_anchors[4];
	VEN_DB[22] = data->bezier_curve_anchors[5];
	VEN_DB[23] = data->bezier_curve_anchors[6];
	VEN_DB[24] = data->bezier_curve_anchors[7];
	VEN_DB[25] = data->bezier_curve_anchors[8];
	VEN_DB[26] = ((data->graphics_overlay_flag & 0x1) << 7)|
		((data->no_delay_flag & 0x1) << 6);

	hdev->hwop.setpacket(HDMI_PACKET_VEND, VEN_DB, VEN_HB);
	hdev->hwop.cntlconfig(hdev, CONF_AVI_BT2020,
			SET_AVI_BT2020);

}

static void hdmitx_set_cuva_hdr_vsif(struct cuva_hdr_vsif_para *data)
{
	unsigned long flags = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;
	unsigned char ven_hb[3] = {0x81, 0x01, 0x1b};
	unsigned char ven_db[27] = {0x00};

	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (!data) {
		hdev->hwop.setpacket(HDMI_PACKET_VEND, NULL, NULL);
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}
	ven_db[0] = GET_OUI_BYTE0(CUVA_IEEEOUI);
	ven_db[1] = GET_OUI_BYTE1(CUVA_IEEEOUI);
	ven_db[2] = GET_OUI_BYTE2(CUVA_IEEEOUI);
	ven_db[3] = data->system_start_code;
	ven_db[4] = (data->version_code & 0xf) << 4;
	hdev->hwop.setpacket(HDMI_PACKET_VEND, ven_db, ven_hb);
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
}

struct hdmi_packet_t {
	u8 hb[3];
	u8 pb[28];
	u8 no_used; /* padding to 32 bytes */
};

static void hdmitx_set_cuva_hdr_vs_emds(struct cuva_hdr_vs_emds_para *data)
{
	struct hdmi_packet_t vs_emds[3];
	unsigned long flags;
	struct hdmitx_dev *hdev = &hdmitx_device;
	static unsigned char *virt_ptr;
	static unsigned char *virt_ptr_align32bit;
	unsigned long phys_ptr;

	memset(vs_emds, 0, sizeof(vs_emds));
	hdmi_debug();

	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (!data) {
		hdev->hwop.cntlconfig(hdev, CONF_EMP_NUMBER, 0);
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
		return;
	}

	vs_emds[0].hb[0] = 0x7f;
	vs_emds[0].hb[1] = 1 << 7;
	vs_emds[0].hb[2] = 0; /* Sequence_Index */
	vs_emds[0].pb[0] = (1 << 7) | (1 << 4) | (1 << 2) | (1 << 1);
	vs_emds[0].pb[1] = 0; /* rsvd */
	vs_emds[0].pb[2] = 0; /* Organization_ID */
	vs_emds[0].pb[3] = 0; /* Data_Set_Tag_MSB */
	vs_emds[0].pb[4] = 2; /* Data_Set_Tag_LSB */
	vs_emds[0].pb[5] = 0; /* Data_Set_Length_MSB */
	vs_emds[0].pb[6] = 0x38; /* Data_Set_Length_LSB */
	vs_emds[0].pb[7] = GET_OUI_BYTE0(CUVA_IEEEOUI);
	vs_emds[0].pb[8] = GET_OUI_BYTE1(CUVA_IEEEOUI);
	vs_emds[0].pb[9] = GET_OUI_BYTE2(CUVA_IEEEOUI);
	vs_emds[0].pb[10] = data->system_start_code;
	vs_emds[0].pb[11] = ((data->version_code & 0xf) << 4) |
			     ((data->min_maxrgb_pq >> 8) & 0xf);
	vs_emds[0].pb[12] = data->min_maxrgb_pq & 0xff;
	vs_emds[0].pb[13] = (data->avg_maxrgb_pq >> 8) & 0xf;
	vs_emds[0].pb[14] = data->avg_maxrgb_pq & 0xff;
	vs_emds[0].pb[15] = (data->var_maxrgb_pq >> 8) & 0xf;
	vs_emds[0].pb[16] = data->var_maxrgb_pq & 0xff;
	vs_emds[0].pb[17] = (data->max_maxrgb_pq >> 8) & 0xf;
	vs_emds[0].pb[18] = data->max_maxrgb_pq & 0xff;
	vs_emds[0].pb[19] = (data->targeted_max_lum_pq >> 8) & 0xf;
	vs_emds[0].pb[20] = data->targeted_max_lum_pq & 0xff;
	vs_emds[0].pb[21] = ((data->transfer_character & 1) << 7) |
			     ((data->base_enable_flag & 0x1) << 6) |
			     ((data->base_param_m_p >> 8) & 0x3f);
	vs_emds[0].pb[22] = data->base_param_m_p & 0xff;
	vs_emds[0].pb[23] = data->base_param_m_m & 0x3f;
	vs_emds[0].pb[24] = (data->base_param_m_a >> 8) & 0x3;
	vs_emds[0].pb[25] = data->base_param_m_a & 0xff;
	vs_emds[0].pb[26] = (data->base_param_m_b >> 8) & 0x3;
	vs_emds[0].pb[27] = data->base_param_m_b & 0xff;
	vs_emds[1].hb[0] = 0x7f;
	vs_emds[1].hb[1] = 0;
	vs_emds[1].hb[2] = 1; /* Sequence_Index */
	vs_emds[1].pb[0] = data->base_param_m_n & 0x3f;
	vs_emds[1].pb[1] = (((data->base_param_k[0] & 3) << 4) |
			   ((data->base_param_k[1] & 3) << 2) |
			   ((data->base_param_k[2] & 3) << 0));
	vs_emds[1].pb[2] = data->base_param_delta_enable_mode & 0x7;
	vs_emds[1].pb[3] = data->base_param_enable_delta & 0x7f;
	vs_emds[1].pb[4] = (((data->_3spline_enable_num & 0x3) << 3) |
			    ((data->_3spline_enable_flag & 1)  << 2) |
			    (data->_3spline_data[0].th_enable_mode & 0x3));
	vs_emds[1].pb[5] = data->_3spline_data[0].th_enable_mb;
	vs_emds[1].pb[6] = (data->_3spline_data[0].th_enable >> 8) & 0xf;
	vs_emds[1].pb[7] = data->_3spline_data[0].th_enable & 0xff;
	vs_emds[1].pb[8] =
		(data->_3spline_data[0].th_enable_delta[0] >> 8) & 0x3;
	vs_emds[1].pb[9] = data->_3spline_data[0].th_enable_delta[0] & 0xff;
	vs_emds[1].pb[10] =
		(data->_3spline_data[0].th_enable_delta[1] >> 8) & 0x3;
	vs_emds[1].pb[11] = data->_3spline_data[0].th_enable_delta[1] & 0xff;
	vs_emds[1].pb[12] = data->_3spline_data[0].enable_strength;
	vs_emds[1].pb[13] = data->_3spline_data[1].th_enable_mode & 0x3;
	vs_emds[1].pb[14] = data->_3spline_data[1].th_enable_mb;
	vs_emds[1].pb[15] = (data->_3spline_data[1].th_enable >> 8) & 0xf;
	vs_emds[1].pb[16] = data->_3spline_data[1].th_enable & 0xff;
	vs_emds[1].pb[17] =
		(data->_3spline_data[1].th_enable_delta[0] >> 8) & 0x3;
	vs_emds[1].pb[18] = data->_3spline_data[1].th_enable_delta[0] & 0xff;
	vs_emds[1].pb[19] =
		(data->_3spline_data[1].th_enable_delta[1] >> 8) & 0x3;
	vs_emds[1].pb[20] = data->_3spline_data[1].th_enable_delta[1] & 0xff;
	vs_emds[1].pb[21] = data->_3spline_data[1].enable_strength;
	vs_emds[1].pb[22] = data->color_saturation_num;
	vs_emds[1].pb[23] = data->color_saturation_gain[0];
	vs_emds[1].pb[24] = data->color_saturation_gain[1];
	vs_emds[1].pb[25] = data->color_saturation_gain[2];
	vs_emds[1].pb[26] = data->color_saturation_gain[3];
	vs_emds[1].pb[27] = data->color_saturation_gain[4];
	vs_emds[2].hb[0] = 0x7f;
	vs_emds[2].hb[1] = (1 << 6);
	vs_emds[2].hb[2] = 2; /* Sequence_Index */
	vs_emds[2].pb[0] = data->color_saturation_gain[5];
	vs_emds[2].pb[1] = data->color_saturation_gain[6];
	vs_emds[2].pb[2] = data->color_saturation_gain[7];
	vs_emds[2].pb[3] = data->graphic_src_display_value;
	vs_emds[2].pb[4] = 0; /* Reserved */
	vs_emds[2].pb[5] = data->max_display_mastering_lum >> 8;
	vs_emds[2].pb[6] = data->max_display_mastering_lum & 0xff;

	if (!virt_ptr) { /* init virt_ptr and virt_ptr_align32bit */
		virt_ptr = kzalloc((sizeof(vs_emds) + 0x1f), GFP_KERNEL);
		virt_ptr_align32bit = (unsigned char *)
			((((unsigned long)virt_ptr) + 0x1f) & (~0x1f));
	}
	memcpy(virt_ptr_align32bit, vs_emds, sizeof(vs_emds));
	phys_ptr = virt_to_phys(virt_ptr_align32bit);

	if (!data)
		pr_info("emp_pkt data is null: %lx\n", phys_ptr);
	else
		pr_info("emp_pkt phys_ptr: %lx\n", phys_ptr);

	hdev->hwop.cntlconfig(hdev, CONF_EMP_NUMBER,
			      sizeof(vs_emds) / (sizeof(struct hdmi_packet_t)));
	hdev->hwop.cntlconfig(hdev, CONF_EMP_PHY_ADDR, phys_ptr);
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
}

#define  EMP_FIRST 0x80
#define  EMP_LAST 0x40
struct emp_debug_save emp_config_data;
static void hdmitx_set_emp_pkt(unsigned char *data, unsigned int type,
	unsigned int size)
{
	unsigned int number;
	unsigned int remainder;
	unsigned char *virt_ptr;
	unsigned char *virt_ptr_align32bit;
	unsigned long phys_ptr;
	unsigned int i;
	struct hdmitx_dev *hdev = &hdmitx_device;
	unsigned int DS_Type = 0;
	unsigned char AFR = 0;
	unsigned char VFR = 0;
	unsigned char Sync = 0;
	unsigned char  New = 0;
	unsigned char  End = 0;
	unsigned int Organzation_ID = 0;
	unsigned int Data_Set_Tag = 0;
	unsigned int Data_Set_Lemgth = 0;

	hdmi_debug();

	if (!data) {
		pr_info("the data is null\n");
		return;
	}

	emp_config_data.type = type;
	emp_config_data.size = size;
	if (size <= 128)
		memcpy(emp_config_data.data, data, size);
	else
		memcpy(emp_config_data.data, data, 128);

	if (hdmitx_device.chip_type < MESON_CPU_ID_G12A) {
		pr_info("this chip doesn't support emp function\n");
		return;
	}

	if (size <= 21) {
		number = 1;
		remainder = size;
	} else {
		number = ((size-21)/28) + 2;
		remainder = (size - 21) % 28;
	}

	virt_ptr = kzalloc(sizeof(unsigned char)*(number + 0x1f),
		GFP_KERNEL);
	if (virt_ptr == NULL)
		return;
	pr_info("emp_pkt virt_ptr: %p\n", virt_ptr);
	virt_ptr_align32bit = (unsigned char *)
		((((unsigned long)virt_ptr) + 0x1f) & (~0x1f));
	pr_info("emp_pkt virt_ptr_align32bit: %p\n", virt_ptr_align32bit);

	memset(virt_ptr_align32bit, 0, sizeof(unsigned char)*(number + 0x1f));

	switch (type) {
	case VENDOR_SPECIFIC_EM_DATA:
		break;
	case COMPRESS_VIDEO_TRAMSPORT:
		break;
	case HDR_DYNAMIC_METADATA:
			DS_Type = 1;
			Sync = 1;
			VFR = 1;
			AFR = 0;
			New = 0x1; /*todo*/
			End = 0x1; /*todo*/
			Organzation_ID = 2;
		break;
	case VIDEO_TIMING_EXTENDED:
		break;
	default:
		break;
	}

	for (i = 0; i < number; i++) {
		/*HB[0]-[2]*/
		virt_ptr_align32bit[i * 32 + 0] = 0x7F;
		if (i == 0)
			virt_ptr_align32bit[i * 32 + 1] |=  EMP_FIRST;
		if (i == number)
			virt_ptr_align32bit[i * 32 + 1] |= EMP_LAST;
		virt_ptr_align32bit[i * 32 + 2] = number;
		/*PB[0]-[6]*/
		if (i == 0) {
			virt_ptr_align32bit[3] = (New << 7) | (End << 6) |
				(DS_Type << 4) | (AFR << 3) |
				(VFR << 2) | (Sync << 1);
			virt_ptr_align32bit[4] = 0;/*Rsvd*/
			virt_ptr_align32bit[5] = Organzation_ID;
			virt_ptr_align32bit[6] = (Data_Set_Tag >> 8) & 0xFF;
			virt_ptr_align32bit[7] = Data_Set_Tag & 0xFF;
			virt_ptr_align32bit[8] = (Data_Set_Lemgth >> 8)
				& 0xFF;
			virt_ptr_align32bit[9] = Data_Set_Lemgth & 0xFF;
		}
		if (number == 1) {
			memcpy(&virt_ptr_align32bit[10], &data[0],
				sizeof(unsigned char) * remainder);
		} else {
			if ((i == 0)) {
			/*MD: first package need PB[7]-[27]*/
				memcpy(&virt_ptr_align32bit[10], &data[0],
					sizeof(unsigned char) * 21);
			} else if (i != number) {
			/*MD: following package need PB[0]-[27]*/
				memcpy(&virt_ptr_align32bit[i * 32 + 10],
					&data[(i - 1) * 28 + 21],
					sizeof(unsigned char) * 28);
			} else {
			/*MD: the last package need PB[0] to end */
				memcpy(&virt_ptr_align32bit[0],
					&data[(i - 1) * 28 + 21],
					sizeof(unsigned char) * remainder);
			}
		}
			/*PB[28]*/
		virt_ptr_align32bit[i * 32 + 31] = 0;
	}

	phys_ptr = virt_to_phys(virt_ptr_align32bit);
	pr_info("emp_pkt phys_ptr: %lx\n", phys_ptr);

	hdev->hwop.cntlconfig(hdev, CONF_EMP_NUMBER, number);
	hdev->hwop.cntlconfig(hdev, CONF_EMP_PHY_ADDR, phys_ptr);
}

/*config attr*/
static ssize_t show_config(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	unsigned char *conf;
	struct hdmitx_dev *hdev = &hdmitx_device;
	int colour_depths[] = { 8, 10, 12, 16 };
	char* pix_fmt[] = {"RGB","YUV422","YUV444","YUV420"};
	char* eotf_hdr[] = {"unknown", "HDR10","HLG","HDR","SDR"};
	char* eotf_DV[] = {"unknown", "DV-Std","DV-LL"};
	char* eotf_hdr10p[] = {"unknown", "HDR10+"};
	char* eotf = eotf_hdr[4];
	char* range[] = {"default","limited","full"};
	char* colourimetry[] = {"default", "BT.601", "BT.709", "xvYCC601","xvYCC709",
	"sYCC601","Adobe_YCC601","Adobe_RGB","BT.2020c","BT.2020nc","P3 D65","P3 DCI"};
	unsigned int reg_hdmi_pll = P_HHI_HDMI_PLL_CNTL;
	unsigned int reg_vid_pll = P_HHI_VID_PLL_CLK_DIV;

	pos += snprintf(buf+pos, PAGE_SIZE, "cur_VIC: %d\n", hdev->cur_VIC);
	if (hdev->cur_video_param)
		pos += snprintf(buf+pos, PAGE_SIZE,
			"cur_video_param->VIC=%d\n",
			hdev->cur_video_param->VIC);
	if (hdev->para) {
		struct hdmi_format_para *para;
		int cs = hdmitx_rd_reg(HDMITX_DWC_FC_AVICONF0) & 0x3;
		int cd = (hdmitx_rd_reg(HDMITX_DWC_TX_INVID0) & 0x6) >> 1;
		para = hdev->para;

		// YUV422
		if (cs == COLORSPACE_YUV422)
			cd = (~cd & 0x3);

		if (hdmitx_hdr10p_en())
			eotf = eotf_hdr10p[hdmitx_get_cur_hdr10p_st() & ~HDMI_HDR10P_TYPE];
		else if (!xbmc_dv_non_ipt && hdmitx_dv_en())
			eotf = eotf_DV[hdmitx_get_cur_dv_st() & ~HDMI_DV_TYPE];
		else if (hdmitx_hdr_en())
			eotf = eotf_hdr[hdmitx_get_cur_hdr_st() & ~HDMI_HDR_TYPE];

		pos += snprintf(buf+pos, PAGE_SIZE, "VIC: %d %s\n",
				hdmitx_device.cur_VIC, para->name);
		pos += snprintf(buf + pos, PAGE_SIZE, "Colour depth: %d-bit\nColourspace: %s\nColour range: %s\nEOTF: %s\nYCC colour range: %s\n",
				colour_depths[cd],
				pix_fmt[cs],
				range[(hdmitx_rd_reg(HDMITX_DWC_FC_AVICONF2) & 0xc) >> 2],
				eotf,
				range[((hdmitx_rd_reg(HDMITX_DWC_FC_AVICONF3) & 0xc) >> 2) + 1]);
        if (((hdmitx_rd_reg(HDMITX_DWC_FC_AVICONF1) & 0xc0) >> 6) < 0x3)
			pos += snprintf(buf + pos, PAGE_SIZE, "Colourimetry: %s\n",
					colourimetry[(hdmitx_rd_reg(HDMITX_DWC_FC_AVICONF1) & 0xc0) >> 6]);
        else
			pos += snprintf(buf + pos, PAGE_SIZE, "Colourimetry: %s\n",
					colourimetry[((hdmitx_rd_reg(HDMITX_DWC_FC_AVICONF2) & 0x70) >> 4) + 3]);

		if (hdev->chip_type >= MESON_CPU_ID_SC2) {
			reg_hdmi_pll = P_ANACTRL_HDMIPLL_CTRL0;
			reg_vid_pll = P_CLKCTRL_VID_PLL_CLK_DIV;
		}

		pos += snprintf(buf + pos, PAGE_SIZE, "PLL clock: 0x%08x, Vid clock div 0x%08x\n",
				hd_read_reg(reg_hdmi_pll),
				hd_read_reg(reg_vid_pll));
	}

	switch (hdev->tx_aud_cfg) {
	case 0:
		conf = "off";
		break;
	case 1:
		conf = "on";
		break;
	case 2:
		conf = "auto";
		break;
	default:
		conf = "none";
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "audio config: %s\n", conf);

	switch (hdev->hdmi_audio_off_flag) {
	case 0:
		conf = "on";
		break;
	case 1:
		conf = "off";
		break;
	default:
		conf = "none";
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "audio on/off: %s\n", conf);

	switch (hdev->tx_aud_src) {
	case 0:
		conf = "SPDIF";
		break;
	case 1:
		conf = "I2S";
		break;
	default:
		conf = "none";
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "audio source: %s\n", conf);

	switch (hdev->cur_audio_param.type) {
	case CT_REFER_TO_STREAM:
		conf = "refer to stream header";
		break;
	case CT_PCM:
		conf = "L-PCM";
		break;
	case CT_AC_3:
		conf = "AC-3";
		break;
	case CT_MPEG1:
		conf = "MPEG1";
		break;
	case CT_MP3:
		conf = "MP3";
		break;
	case CT_MPEG2:
		conf = "MPEG2";
		break;
	case CT_AAC:
		conf = "AAC";
		break;
	case CT_DTS:
		conf = "DTS";
		break;
	case CT_ATRAC:
		conf = "ATRAC";
		break;
	case CT_ONE_BIT_AUDIO:
		conf = "One Bit Audio";
		break;
	case CT_DOLBY_D:
		conf = "Dobly Digital+";
		break;
	case CT_DTS_HD:
		conf = "DTS_HD";
		break;
	case CT_MAT:
		conf = "MAT";
		break;
	case CT_DST:
		conf = "DST";
		break;
	case CT_WMA:
		conf = "WMA";
		break;
	case CT_DTS_HD_MA:
		conf = "DTS_HD_MA";
		break;
	default:
		conf = "MAX";
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "audio type: %s\n", conf);

	switch (hdev->cur_audio_param.channel_num) {
	case CC_REFER_TO_STREAM:
		conf = "refer to stream header";
		break;
	case CC_2CH:
		conf = "2 channels";
		break;
	case CC_3CH:
		conf = "3 channels";
		break;
	case CC_4CH:
		conf = "4 channels";
		break;
	case CC_5CH:
		conf = "5 channels";
		break;
	case CC_6CH:
		conf = "6 channels";
		break;
	case CC_7CH:
		conf = "7 channels";
		break;
	case CC_8CH:
		conf = "8 channels";
		break;
	default:
		conf = "MAX";
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "audio channel num: %s\n", conf);

	switch (hdev->cur_audio_param.sample_rate) {
	case FS_REFER_TO_STREAM:
		conf = "refer to stream header";
		break;
	case FS_32K:
		conf = "32kHz";
		break;
	case FS_44K1:
		conf = "44.1kHz";
		break;
	case FS_48K:
		conf = "48kHz";
		break;
	case FS_88K2:
		conf = "88.2kHz";
		break;
	case FS_96K:
		conf = "96kHz";
		break;
	case FS_176K4:
		conf = "176.4kHz";
		break;
	case FS_192K:
		conf = "192kHz";
		break;
	case FS_768K:
		conf = "768kHz";
		break;
	default:
		conf = "MAX";
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "audio sample rate: %s\n", conf);

	switch (hdev->cur_audio_param.sample_size) {
	case SS_REFER_TO_STREAM:
		conf = "refer to stream header";
		break;
	case SS_16BITS:
		conf = "16bit";
		break;
	case SS_20BITS:
		conf = "20bit";
		break;
	case SS_24BITS:
		conf = "24bit";
		break;
	default:
		conf = "MAX";
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "audio sample size: %s\n", conf);

	if (hdev->flag_3dfp)
		conf = "FramePacking";
	else if (hdev->flag_3dss)
		conf = "SidebySide";
	else if (hdev->flag_3dtb)
		conf = "TopButtom";
	else
		conf = "off";
	pos += snprintf(buf+pos, PAGE_SIZE, "3D config: %s\n", conf);
	return pos;
}

static ssize_t store_config(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int ret = 0;
	struct master_display_info_s data = {0};
	struct hdr10plus_para hdr_data = {0x1, 0x2, 0x3};

	hdmitx_hdr_transport_untrusted(&hdmitx_device);
	pr_info("hdmitx: config: %s\n", buf);

	if (strncmp(buf, "unplug_powerdown", 16) == 0) {
		if (buf[16] == '0')
			hdmitx_device.unplug_powerdown = 0;
		else
			hdmitx_device.unplug_powerdown = 1;
	} else if (strncmp(buf, "3d", 2) == 0) {
		/* Second, set 3D parameters */
		if (strncmp(buf+2, "tb", 2) == 0) {
			hdmitx_device.flag_3dtb = 1;
			hdmitx_device.flag_3dss = 0;
			hdmitx_device.flag_3dfp = 0;
			hdmi_set_3d(&hdmitx_device, T3D_TAB, 0);
		} else if ((strncmp(buf+2, "lr", 2) == 0) ||
			(strncmp(buf+2, "ss", 2) == 0)) {
			unsigned long sub_sample_mode = 0;

			hdmitx_device.flag_3dtb = 0;
			hdmitx_device.flag_3dss = 1;
			hdmitx_device.flag_3dfp = 0;
			if (buf[4])
				ret = kstrtoul(buf+4, 10,
					&sub_sample_mode);
			/* side by side */
			hdmi_set_3d(&hdmitx_device, T3D_SBS_HALF,
				sub_sample_mode);
		} else if (strncmp(buf+2, "fp", 2) == 0) {
			hdmitx_device.flag_3dtb = 0;
			hdmitx_device.flag_3dss = 0;
			hdmitx_device.flag_3dfp = 1;
			hdmi_set_3d(&hdmitx_device, T3D_FRAME_PACKING, 0);
		} else if (strncmp(buf+2, "off", 3) == 0) {
			hdmitx_device.flag_3dfp = 0;
			hdmitx_device.flag_3dtb = 0;
			hdmitx_device.flag_3dss = 0;
			hdmi_set_3d(&hdmitx_device, T3D_DISABLE, 0);
		}
	} else if (strncmp(buf, "sdr", 3) == 0) {
		data.features = 0x00010100;
		hdmitx_set_drm_pkt(&data);
	} else if (strncmp(buf, "hdr", 3) == 0) {
		data.features = 0x00091000;
		hdmitx_set_drm_pkt(&data);
	} else if (strncmp(buf, "hlg", 3) == 0) {
		data.features = 0x00091200;
		hdmitx_set_drm_pkt(&data);
	} else if (strncmp(buf, "vsif", 4) == 0)
		hdmitx_set_vsif_pkt(buf[4] - '0', buf[5] == '1', NULL, true);
	else if (strncmp(buf, "emp", 3) == 0) {
		if (hdmitx_device.chip_type >= MESON_CPU_ID_G12A)
			hdmitx_set_emp_pkt(NULL, 1, 1);
	} else if (strncmp(buf, "hdr10+", 6) == 0) {
		hdmitx_set_hdr10plus_pkt(1, &hdr_data);
	}
	return count;
}

void hdmitx_ext_set_audio_output(int enable)
{
	hdmitx_audio_mute_op(enable);
}

int hdmitx_ext_get_audio_status(void)
{
	return !!hdmitx_device.tx_aud_cfg;
}

void hdmitx_ext_set_i2s_mask(char ch_num, char ch_msk)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	static unsigned int update_flag = -1;

	if (!ch_num || !(ch_num % 2 == 0)) {
		pr_info("err chn setting, must be 2, 4, 6 or 8, Rst as def\n");
		hdev->aud_output_ch = 0;
		if (update_flag != hdev->aud_output_ch) {
			update_flag = hdev->aud_output_ch;
			hdev->hdmi_ch = 0;
			hdmitx_set_audio(hdev, &(hdev->cur_audio_param));
		}
	}
	if (ch_msk == 0) {
		pr_info("err chn msk, must larger than 0\n");
		return;
	}
	hdev->aud_output_ch = ((ch_num << 4) & 0xf0) | (ch_msk & 0xf);
	if (update_flag != hdev->aud_output_ch) {
		update_flag = hdev->aud_output_ch;
		hdev->hdmi_ch = 0;
		hdmitx_set_audio(hdev, &(hdev->cur_audio_param));
	}
}

char hdmitx_ext_get_i2s_mask(void)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	return hdev->aud_output_ch & 0xf;
}

static ssize_t show_vid_mute(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\n",
		atomic_read(&(hdmitx_device.kref_video_mute)));
	return pos;
}

static ssize_t show_vid_mute_kodi(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(video_mute_kodi));
}

static ssize_t store_vid_mute_kodi(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (!count || count > 2 || (count == 2 && buf[1] != '\n') ||
	    (buf[0] != '0' && buf[0] != '1'))
		return -EINVAL;
	hdmitx_update_video_mute(&hdmitx_device, HDMITX_MUTE_KODI,
				buf[0] == '1', true);
	return count;
}

static ssize_t store_vid_mute(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (count && (buf[0] == '1' || buf[0] == '0'))
		hdmitx_update_video_mute(&hdmitx_device, HDMITX_MUTE_USERSPACE,
				buf[0] == '1', true);
	return count;
}

static ssize_t store_debug(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);
	return count;
}

/* support format lists */
const char *disp_mode_t[] = {
	"480i60hz", /* 16:9 */
	"576i50hz",
	"480p60hz",
	"576p50hz",
	"720p60hz",
	"1080i60hz",
	"1080p60hz",
	"1080p120hz",
	"720p50hz",
	"1080i50hz",
	"1080p30hz",
	"1080p50hz",
	"1080p25hz",
	"1080p24hz",
	"2560x1080p50hz",
	"2560x1080p60hz",
	"2160p30hz",
	"2160p25hz",
	"2160p24hz",
	"smpte24hz",
	"smpte25hz",
	"smpte30hz",
	"smpte50hz",
	"smpte60hz",
	"2160p50hz",
	"2160p60hz",
	/* VESA modes */
	"640x480p60hz",
	"800x480p60hz",
	"800x600p60hz",
	"852x480p60hz",
	"854x480p60hz",
	"1024x600p60hz",
	"1024x768p60hz",
	"1152x864p75hz",
	"1280x600p60hz",
	"1280x768p60hz",
	"1280x800p60hz",
	"1280x960p60hz",
	"1280x1024p60hz",
	"1360x768p60hz",
	"1366x768p60hz",
	"1400x1050p60hz",
	"1440x900p60hz",
	"1440x2560p60hz",
	"1600x900p60hz",
	"1600x1200p60hz",
	"1680x1050p60hz",
	"1920x1200p60hz",
	"2160x1200p90hz",
	"2560x1440p60hz",
	"2560x1600p60hz",
	"3440x1440p60hz",
	"2400x1200p90hz",
	"3840x1080p60hz",
	NULL
};

static int is_4k50_fmt(char *mode)
{
	int i;
	static char const *hdmi4k50[] = {
		"2160p50hz",
		"2160p60hz",
		"smpte50hz",
		"smpte60hz",
		NULL
	};

	for (i = 0; hdmi4k50[i]; i++) {
		if (strcmp(hdmi4k50[i], mode) == 0)
		return 1;
	}
	return 0;
}

static int is_4k_fmt(char *mode)
{
	int i;
	static char const *hdmi4k[] = {
		"2160p",
		"smpte",
		NULL
	};

	for (i = 0; hdmi4k[i]; i++) {
		if (strstr(mode, hdmi4k[i]))
			return 1;
	}
	return 0;
}

/* below items has feature limited, may need extra judgement */
static bool hdmitx_limited_1080p(void)
{
	if (is_meson_gxl_package_805X())
		return 1;
	else if (is_meson_gxl_package_805Y())
		return 1;
	else
		return 0;
}

/**/
static ssize_t show_disp_cap(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int i, pos = 0;
	const char *native_disp_mode =
		hdmitx_edid_get_native_VIC(&hdmitx_device);
	enum hdmi_vic vic;
	char mode_tmp[32];

	if (hdmitx_device.tv_no_edid) {
		pos += snprintf(buf+pos, PAGE_SIZE, "null edid\n");
	} else {
		for (i = 0; disp_mode_t[i]; i++) {
			memset(mode_tmp, 0, sizeof(mode_tmp));
			strncpy(mode_tmp, disp_mode_t[i], 31);
			if (hdmitx_limited_1080p() && is_4k_fmt(mode_tmp))
				continue;
			vic = hdmitx_edid_get_VIC(&hdmitx_device, mode_tmp, 0);
			/* Handling only 4k420 mode */
			if (vic == HDMI_Unknown) {
			if (is_4k50_fmt(mode_tmp)) {
				strcat(mode_tmp, "420");
				vic = hdmitx_edid_get_VIC(&hdmitx_device,
					mode_tmp, 0);
			}
		}
		if (vic != HDMI_Unknown) {
			pos += snprintf(buf+pos, PAGE_SIZE, "%s",
				disp_mode_t[i]);
			if (native_disp_mode && (strcmp(
				native_disp_mode,
				disp_mode_t[i]) == 0)) {
				pos += snprintf(buf+pos, PAGE_SIZE,
					"*\n");
			} else
			pos += snprintf(buf+pos, PAGE_SIZE, "\n");
		}
		}
	}
	return pos;
}

static ssize_t show_preferred_mode(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct rx_cap *prxcap = &hdmitx_device.rxcap;

	pos += snprintf(buf+pos, PAGE_SIZE, "%s\n",
		hdmitx_edid_vic_to_string(prxcap->preferred_mode));

	return pos;
}

/* cea_cap, a clone of disp_cap */
static ssize_t show_cea_cap(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return show_disp_cap(dev, attr, buf);
}

static ssize_t show_vesa_cap(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int i;
	struct hdmi_format_para *para = NULL;
	enum hdmi_vic *vesa_t = &hdmitx_device.rxcap.vesa_timing[0];
	int pos = 0;

	for (i = 0; vesa_t[i] && i < VESA_MAX_TIMING; i++) {
		para = hdmi_get_fmt_paras(vesa_t[i]);
		if (para && (para->vic >= HDMITX_VESA_OFFSET))
			pos += snprintf(buf+pos, PAGE_SIZE, "%s\n", para->name);
	}
	return pos;
}

/**/
static int local_support_3dfp(enum hdmi_vic vic)
{
	switch (vic) {
	case HDMI_1280x720p50_16x9:
	case HDMI_1280x720p60_16x9:
	case HDMI_1920x1080p24_16x9:
	case HDMI_1920x1080p25_16x9:
	case HDMI_1920x1080p30_16x9:
	case HDMI_1920x1080p50_16x9:
	case HDMI_1920x1080p60_16x9:
		return 1;
	default:
		return 0;
	}
}
static ssize_t show_disp_cap_3d(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int i, pos = 0;
	int j = 0;
	enum hdmi_vic vic;

	//pos += snprintf(buf+pos, PAGE_SIZE, "3D support lists:\n");
	for (i = 0; disp_mode_t[i]; i++) {
		/* 3D is not supported under 4k modes */
		if (strstr(disp_mode_t[i], "2160p") ||
			strstr(disp_mode_t[i], "smpte"))
			continue;
		vic = hdmitx_edid_get_VIC(&hdmitx_device,
			disp_mode_t[i], 0);
		for (j = 0; j < hdmitx_device.rxcap.VIC_count; j++) {
			if (vic == hdmitx_device.rxcap.VIC[j])
				break;
		}
		if ((local_support_3dfp(vic) &&
		    (hdmitx_device.rxcap.support_3d_format[vic].frame_packing == 1)) ||
		     hdmitx_device.rxcap.support_3d_format[vic].top_and_bottom == 1 ||
		     hdmitx_device.rxcap.support_3d_format[vic].side_by_side == 1) {
			pos += snprintf(buf+pos, PAGE_SIZE, "%s",
				disp_mode_t[i]);
			if (local_support_3dfp(vic) &&
			    (hdmitx_device.rxcap.support_3d_format[vic].frame_packing == 1)) {
				pos += snprintf(buf+pos, PAGE_SIZE,
					" FramePacking");
			}
			if (hdmitx_device.rxcap.support_3d_format[vic].top_and_bottom == 1) {
				pos += snprintf(buf+pos, PAGE_SIZE,
					" TopBottom");
			}
			if (hdmitx_device.rxcap.support_3d_format[vic].side_by_side == 1) {
				pos += snprintf(buf+pos, PAGE_SIZE,
					" SidebySide");
			}
			pos += snprintf(buf+pos, PAGE_SIZE, "\n");
		}
	}

	return pos;
}

static void _show_pcm_ch(struct rx_cap *prxcap, int i,
			 int *ppos, char *buf)
{
	const char * const aud_sample_size[] = {"ReferToStreamHeader",
		"16", "20", "24", NULL};
	int j = 0;

	for (j = 0; j < 3; j++) {
		if (prxcap->RxAudioCap[i].cc3 & (1 << j))
			*ppos += snprintf(buf + *ppos, PAGE_SIZE, "%s/",
				aud_sample_size[j+1]);
	}
	*ppos += snprintf(buf + *ppos - 1, PAGE_SIZE, " bit\n") - 1;
}

/**/
static ssize_t show_aud_cap(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int i, pos = 0, j;
	static const char * const aud_ct[] =  {
		"ReferToStreamHeader", "PCM", "AC-3", "MPEG1", "MP3",
		"MPEG2", "AAC", "DTS", "ATRAC",	"OneBitAudio",
		"Dobly_Digital+", "DTS-HD", "MAT", "DST", "WMA_Pro",
		"Reserved", NULL};
	static const char * const aud_sampling_frequency[] = {
		"ReferToStreamHeader", "32", "44.1", "48", "88.2", "96",
		"176.4", "192", NULL};
	struct rx_cap *prxcap = &hdmitx_device.rxcap;
	struct dolby_vsadb_cap *cap = &prxcap->dolby_vsadb_cap;

	pos += snprintf(buf + pos, PAGE_SIZE,
		"CodingType MaxChannels SamplingFreq SampleSize\n");
	for (i = 0; i < prxcap->AUD_count; i++) {
		pos += snprintf(buf + pos, PAGE_SIZE, "%s",
			aud_ct[prxcap->RxAudioCap[i].audio_format_code]);
		if ((prxcap->RxAudioCap[i].audio_format_code == CT_DOLBY_D) &&
		    (prxcap->RxAudioCap[i].cc3 & 1))
			pos += snprintf(buf + pos, PAGE_SIZE, "/ATMOS");
		pos += snprintf(buf + pos, PAGE_SIZE, ", %d ch, ",
			prxcap->RxAudioCap[i].channel_num_max + 1);
		for (j = 0; j < 7; j++) {
			if (prxcap->RxAudioCap[i].freq_cc & (1 << j))
				pos += snprintf(buf + pos, PAGE_SIZE, "%s/",
					aud_sampling_frequency[j+1]);
		}
		pos += snprintf(buf + pos - 1, PAGE_SIZE, " kHz, ") - 1;
		switch (prxcap->RxAudioCap[i].audio_format_code) {
		case CT_PCM:
			_show_pcm_ch(prxcap, i, &pos, buf);
			break;
		case CT_AC_3:
		case CT_MPEG1:
		case CT_MP3:
		case CT_MPEG2:
		case CT_AAC:
		case CT_DTS:
		case CT_ATRAC:
		case CT_ONE_BIT_AUDIO:
			pos += snprintf(buf + pos, PAGE_SIZE,
				"MaxBitRate %dkHz\n",
				prxcap->RxAudioCap[i].cc3 * 8);
			break;
		case CT_DOLBY_D:
		case CT_DTS_HD:
		case CT_MAT:
		case CT_DST:
			pos += snprintf(buf + pos, PAGE_SIZE, "DepVaule 0x%x\n",
				prxcap->RxAudioCap[i].cc3);
			break;
		case CT_WMA:
		default:
			break;
		}
	}

	if (cap->ieeeoui == DOVI_IEEEOUI) {
		/*
		 *Dolby Vendor Specific:
		 *  headphone_playback_only:0,
		 *  center_speaker:1,
		 *  surround_speaker:1,
		 *  height_speaker:1,
		 *  Ver:1.0,
		 *  MAT_PCM_48kHz_only:1,
		 *  e61146d0007001,
		 */
		pos += snprintf(buf + pos, PAGE_SIZE,
				"Dolby Vendor Specific:\n");
		if (cap->dolby_vsadb_ver == 0)
			pos += snprintf(buf + pos, PAGE_SIZE, "  Ver:1.0,\n");
		else
			pos += snprintf(buf + pos, PAGE_SIZE,
				"  Ver:Reversed,\n");
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  center_speaker:%d,\n", cap->spk_center);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  surround_speaker:%d,\n", cap->spk_surround);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  height_speaker:%d,\n", cap->spk_height);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  headphone_playback_only:%d,\n", cap->headphone_only);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  MAT_PCM_48kHz_only:%d,\n", cap->mat_48k_pcm_only);

		pos += snprintf(buf + pos, PAGE_SIZE, "  ");
		for (i = 0; i < 7; i++)
			pos += snprintf(buf + pos, PAGE_SIZE, "%02x",
				cap->rawdata[i]);
		pos += snprintf(buf + pos, PAGE_SIZE, ",\n");
	}
	return pos;
}

/**/
static ssize_t show_hdmi_hdr_status(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	/* pos = 3 */
	if ((hdr_status_pos == 3) || (hdev->hdr10plus_feature)) {
		pos += snprintf(buf + pos, PAGE_SIZE, "HDR10Plus-VSIF");
		return pos;
	}

	/* pos = 2 */
	if (hdr_status_pos == 2) {
		if (hdev->hdmi_current_eotf_type == EOTF_T_DOLBYVISION) {
			pos += snprintf(buf + pos, PAGE_SIZE,
				"DolbyVision-Std");
			return pos;
		}
		if (hdev->hdmi_current_eotf_type == EOTF_T_LL_MODE) {
			pos += snprintf(buf + pos, PAGE_SIZE,
				"DolbyVision-Lowlatency");
			return pos;
		}
	}

	/* pos = 1 */
	if (hdr_status_pos == 1) {
		if (hdev->hdr_transfer_feature == T_SMPTE_ST_2084) {
			if (hdev->hdr_color_feature == C_BT2020) {
				pos += snprintf(buf + pos, PAGE_SIZE,
					"HDR10-GAMMA_ST2084");
				return pos;
			}
			pos += snprintf(buf + pos, PAGE_SIZE, "HDR10-others");
			return pos;
		}
		if ((hdev->hdr_color_feature == C_BT2020) &&
		    ((hdev->hdr_transfer_feature == T_BT2020_10) ||
		    (hdev->hdr_transfer_feature == T_HLG))) {
			pos += snprintf(buf + pos, PAGE_SIZE,
				"HDR10-GAMMA_HLG");
			return pos;
		}
	}

	/* default is SDR */
	pos += snprintf(buf + pos, PAGE_SIZE, "SDR");

	return pos;
}

/**/
static ssize_t show_dc_cap(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	enum hdmi_vic vic = HDMI_Unknown;
	int pos = 0;
	struct rx_cap *prxcap = &hdmitx_device.rxcap;
	const struct dv_info *dv = &hdmitx_device.rxcap.dv_info;
	const struct dv_info *dv2 = &hdmitx_device.rxcap.dv_info2;
	struct hdmitx_dev *hdev = &hdmitx_device;

#if 0
	if (prxcap->dc_48bit_420)
		pos += snprintf(buf + pos, PAGE_SIZE, "420,16bit\n");
#endif
	if (prxcap->dc_36bit_420)
		pos += snprintf(buf + pos, PAGE_SIZE, "420,12bit\n");
	if (prxcap->dc_30bit_420) {
		pos += snprintf(buf + pos, PAGE_SIZE, "420,10bit\n");
		pos += snprintf(buf + pos, PAGE_SIZE, "420,8bit\n");
	} else {
		vic = hdmitx_edid_get_VIC(&hdmitx_device, "2160p60hz420", 0);
		if (vic != HDMI_Unknown) {
			pos += snprintf(buf + pos, PAGE_SIZE, "420,8bit\n");
			goto next444;
		}
		vic = hdmitx_edid_get_VIC(&hdmitx_device, "2160p50hz420", 0);
		if (vic != HDMI_Unknown) {
			pos += snprintf(buf + pos, PAGE_SIZE, "420,8bit\n");
			goto next444;
		}
		vic = hdmitx_edid_get_VIC(&hdmitx_device, "smpte60hz420", 0);
		if (vic != HDMI_Unknown) {
			pos += snprintf(buf + pos, PAGE_SIZE, "420,8bit\n");
			goto next444;
		}
		vic = hdmitx_edid_get_VIC(&hdmitx_device, "smpte50hz420", 0);
		if (vic != HDMI_Unknown) {
			pos += snprintf(buf + pos, PAGE_SIZE, "420,8bit\n");
			goto next444;
		}
	}
next444:
	if (prxcap->native_Mode & (1 << 5)) {
		if (prxcap->dc_y444) {
			if (prxcap->dc_36bit || dv->sup_10b_12b_444 == 0x2 ||
			    dv2->sup_10b_12b_444 == 0x2)
				if (!hdev->vend_id_hit)
					pos += snprintf(buf + pos, PAGE_SIZE,
							"444,12bit\n");
			if (prxcap->dc_30bit || dv->sup_10b_12b_444 == 0x1 ||
			    dv2->sup_10b_12b_444 == 0x1) {
				if (!hdev->vend_id_hit)
					pos += snprintf(buf + pos, PAGE_SIZE,
							"444,10bit\n");
			}
		}
		pos += snprintf(buf + pos, PAGE_SIZE, "444,8bit\n");
	}
	/* y422, not check dc */
	if (prxcap->native_Mode & (1 << 4)) {
		pos += snprintf(buf + pos, PAGE_SIZE, "422,12bit\n");
		pos += snprintf(buf + pos, PAGE_SIZE, "422,10bit\n");
		pos += snprintf(buf + pos, PAGE_SIZE, "422,8bit\n");
	}
#if 0
	if (prxcap->dc_48bit)
		pos += snprintf(buf + pos, PAGE_SIZE, "rgb,16bit\n");
#endif
	if ((prxcap->dc_36bit) || (dv->sup_10b_12b_444 == 0x2) ||
	    (dv2->sup_10b_12b_444 == 0x2)) {
		if (!hdev->vend_id_hit)
			pos += snprintf(buf + pos,
					PAGE_SIZE, "rgb,12bit\n");
	}
	if ((prxcap->dc_30bit) || (dv->sup_10b_12b_444 == 0x1) ||
	    (dv2->sup_10b_12b_444 == 0x1)) {
		if (!hdev->vend_id_hit)
			pos += snprintf(buf + pos,
					PAGE_SIZE, "rgb,10bit\n");
	}
	pos += snprintf(buf + pos, PAGE_SIZE, "rgb,8bit\n");
	return pos;
}

static bool valid_mode;
static char cvalid_mode[32];

static bool pre_process_str(char *name)
{
	int i;
	unsigned int flag = 0;
	char *color_format[4] = {"444", "422", "420", "rgb"};

	for (i = 0 ; i < 4 ; i++) {
		if (strstr(name, color_format[i]) != NULL)
			flag++;
	}
	if (flag >= 2)
		return 0;
	else
		return 1;
}

static ssize_t show_valid_mode(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmi_format_para *para = NULL;

	if (cvalid_mode[0]) {
		valid_mode = pre_process_str(cvalid_mode);
		if (valid_mode == 0) {
			pos += snprintf(buf + pos, PAGE_SIZE, "%d\n\r",
				valid_mode);
			return pos;
		}
		para = hdmi_tst_fmt_name(cvalid_mode, cvalid_mode);
	}
	if (para) {
		if (para->sname)
			pr_info(SYS "sname = %s\n", para->sname);
		else
			pr_info(SYS "name = %s\n", para->name);
		pr_info(SYS "char_clk = %d\n", para->tmds_clk);
		pr_info(SYS "cd = %d\n", para->cd);
		pr_info(SYS "cs = %d\n", para->cs);
	}

	valid_mode = hdmitx_edid_check_valid_mode(&hdmitx_device, para);

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n\r", valid_mode);

	return pos;
}

static ssize_t store_valid_mode(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	memset(cvalid_mode, 0, sizeof(cvalid_mode));
	strncpy(cvalid_mode, buf, sizeof(cvalid_mode));
	cvalid_mode[31] = '\0';
	return count;
}

static ssize_t show_allm_cap(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct rx_cap *prxcap = &hdmitx_device.rxcap;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n\r", prxcap->allm);
	return pos;
}

static ssize_t show_allm_mode(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n\r", hdev->allm_mode);

	return pos;
}

static ssize_t show_allfmt_names(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	int pos = 0;
	char names[PAGE_SIZE] = { 0 };

	if (hdmi_get_fmt_names(names))
		pos += snprintf(buf + pos, PAGE_SIZE, "%s\n", names);

	return pos;
}

static inline int com_str(const char *buf, const char *str)
{
	return strncmp(buf, str, strlen(str)) == 0;
}

static ssize_t store_allm_mode(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	pr_info("hdmitx: store allm_mode as %s\n", buf);

	if (com_str(buf, "0")) {
		// disable ALLM
		hdev->allm_mode = 0;
		hdmitx_construct_vsif(hdev, VT_ALLM, 0, NULL);
		if (is_hdmi14_4k(hdev->cur_VIC))
			hdmitx_construct_vsif(hdev, VT_HDMI14_4K, 1, NULL);
	}
	if (com_str(buf, "1")) {
		hdev->allm_mode = 1;
		hdmitx_construct_vsif(hdev, VT_ALLM, 1, NULL);
		hdev->hwop.cntlconfig(hdev, CONF_CT_MODE, SET_CT_OFF);
	}
	if (com_str(buf, "-1"))
		hdev->hwop.disablepacket(HDMI_PACKET_VEND);
	return count;
}

static ssize_t show_contenttype_cap(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct rx_cap *prxcap = &hdmitx_device.rxcap;

	if (prxcap->cnc0)
		pos += snprintf(buf + pos, PAGE_SIZE, "graphics\n\r");
	if (prxcap->cnc1)
		pos += snprintf(buf + pos, PAGE_SIZE, "photo\n\r");
	if (prxcap->cnc2)
		pos += snprintf(buf + pos, PAGE_SIZE, "cinema\n\r");
	if (prxcap->cnc3)
		pos += snprintf(buf + pos, PAGE_SIZE, "game\n\r");

	return pos;
}

static ssize_t show_contenttype_mode(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (hdev->ct_mode == 0)
		pos += snprintf(buf + pos, PAGE_SIZE, "off\n\r");
	if (hdev->ct_mode == 1)
		pos += snprintf(buf + pos, PAGE_SIZE, "game\n\r");
	if (hdev->ct_mode == 2)
		pos += snprintf(buf + pos, PAGE_SIZE, "graphics\n\r");
	if (hdev->ct_mode == 3)
		pos += snprintf(buf + pos, PAGE_SIZE, "photo\n\r");
	if (hdev->ct_mode == 4)
		pos += snprintf(buf + pos, PAGE_SIZE, "cinema\n\r");

	return pos;
}

static ssize_t store_contenttype_mode(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	pr_info("hdmitx: store contenttype_mode as %s\n", buf);

	hdev->allm_mode = 0;
	hdmitx_construct_vsif(hdev, VT_ALLM, 0, NULL);
	if (is_hdmi14_4k(hdev->cur_VIC))
		hdmitx_construct_vsif(hdev, VT_HDMI14_4K, 1, NULL);
	hdev->ct_mode = 0;
	hdev->hwop.cntlconfig(hdev, CONF_CT_MODE, SET_CT_OFF);

	if (com_str(buf, "1") || com_str(buf, "game")) {
		hdev->ct_mode = 1;
		hdev->hwop.cntlconfig(hdev, CONF_CT_MODE, SET_CT_GAME);
	}
	if (com_str(buf, "2") || com_str(buf, "graphics")) {
		hdev->ct_mode = 2;
		hdev->hwop.cntlconfig(hdev, CONF_CT_MODE, SET_CT_GRAPHICS);
	}
	if (com_str(buf, "3") || com_str(buf, "photo")) {
		hdev->ct_mode = 3;
		hdev->hwop.cntlconfig(hdev, CONF_CT_MODE, SET_CT_PHOTO);
	}
	if (com_str(buf, "4") || com_str(buf, "cinema")) {
		hdev->ct_mode = 4;
		hdev->hwop.cntlconfig(hdev, CONF_CT_MODE, SET_CT_CINEMA);
	}

	return count;
}

/**/
static ssize_t _hdr_cap_show(struct device *dev,
			     struct device_attribute *attr,
			     char *buf,
			     const struct hdr_info *hdr)
{
	int pos = 0;
	unsigned int i, j;
	int hdr10plugsupported = 0;
	const struct cuva_info *cuva = &hdr->cuva_info;
	const struct hdr10_plus_info *hdr10p = &hdr->hdr10plus_info;

	if (hdr10p->ieeeoui == HDR10_PLUS_IEEE_OUI &&
		hdr10p->application_version != 0xFF)
		hdr10plugsupported = 1;
	pos += snprintf(buf + pos, PAGE_SIZE, "HDR10Plus Supported: %d\n",
		hdr10plugsupported);
	pos += snprintf(buf + pos, PAGE_SIZE, "HDR Static Metadata:\n");
	pos += snprintf(buf + pos, PAGE_SIZE, "    Supported EOTF:\n");
	pos += snprintf(buf + pos, PAGE_SIZE, "        Traditional SDR: %d\n",
		!!(hdr->hdr_support & 0x1));
	pos += snprintf(buf + pos, PAGE_SIZE, "        Traditional HDR: %d\n",
		!!(hdr->hdr_support & 0x2));
	pos += snprintf(buf + pos, PAGE_SIZE, "        SMPTE ST 2084: %d\n",
		!!(hdr->hdr_support & 0x4));
	pos += snprintf(buf + pos, PAGE_SIZE, "        Hybrid Log-Gamma: %d\n",
		!!(hdr->hdr_support & 0x8));
	pos += snprintf(buf + pos, PAGE_SIZE, "    Supported SMD type1: %d\n",
		hdr->static_metadata_type1);
	pos += snprintf(buf + pos, PAGE_SIZE, "    Luminance Data\n");
	pos += snprintf(buf + pos, PAGE_SIZE, "        Max: %d\n",
		hdr->lumi_max);
	pos += snprintf(buf + pos, PAGE_SIZE, "        Avg: %d\n",
		hdr->lumi_avg);
	pos += snprintf(buf + pos, PAGE_SIZE, "        Min: %d\n\n",
		hdr->lumi_min);
	pos += snprintf(buf + pos, PAGE_SIZE, "HDR Dynamic Metadata:");

	for (i = 0; i < 4; i++) {
		if (hdr->dynamic_info[i].type == 0)
			continue;
		pos += snprintf(buf + pos, PAGE_SIZE,
			"\n    metadata_version: %x\n",
			hdr->dynamic_info[i].type);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"        support_flags: %x\n",
			hdr->dynamic_info[i].support_flags);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"        optional_fields:");
		for (j = 0; j <
			(hdr->dynamic_info[i].of_len - 3); j++)
			pos += snprintf(buf + pos, PAGE_SIZE, " %x",
				hdr->dynamic_info[i].optional_fields[j]);
	}

	pos += snprintf(buf + pos, PAGE_SIZE, "\n\ncolorimetry_data: %x\n",
		hdr->colorimetry_support);
	if (cuva->ieeeoui == CUVA_IEEEOUI) {
		pos += snprintf(buf + pos, PAGE_SIZE, "CUVA supported: 1\n");
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  system_start_code: %u\n", cuva->system_start_code);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  version_code: %u\n", cuva->version_code);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  display_maximum_luminance: %u\n",
			cuva->display_max_lum);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  display_minimum_luminance: %u\n",
			cuva->display_min_lum);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  monitor_mode_support: %u\n", cuva->monitor_mode_sup);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  rx_mode_support: %u\n", cuva->rx_mode_sup);
		for (i = 0; i < (cuva->length + 1); i++)
			pos += snprintf(buf + pos, PAGE_SIZE, "%02x",
				cuva->rawdata[i]);
		pos += snprintf(buf + pos, PAGE_SIZE, "\n");
	}
	return pos;
}

static ssize_t hdr_cap_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;
	const struct hdr_info *info = &hdev->rxcap.hdr_info;

	if (hdev->hdr_priority == 2) {
		pos += snprintf(buf + pos, PAGE_SIZE,
			"mask rx hdr capability\n");
		return pos;
	}

	return _hdr_cap_show(dev, attr, buf, info);
}

static ssize_t hdr_cap2_show(struct device *dev,
			    struct device_attribute *attr,
			    char *buf)
{
	const struct hdr_info *info2 = &hdmitx_device.rxcap.hdr_info2;

	return _hdr_cap_show(dev, attr, buf, info2);
}

static ssize_t _show_dv_cap(struct device *dev,
			    struct device_attribute *attr,
			    char *buf,
			    const struct dv_info *dv)
{
	int pos = 0;
	int i;

	if (dv->ieeeoui != DV_IEEE_OUI || dv->block_flag != CORRECT) {
		pos += snprintf(buf + pos, PAGE_SIZE,
			"The Rx don't support DolbyVision\n");
		return pos;
	}
	pos += snprintf(buf + pos, PAGE_SIZE,
		"DolbyVision RX support list:\n");

	if (dv->ver == 0) {
		pos += snprintf(buf + pos, PAGE_SIZE,
			"VSVDB Version: V%d\n", dv->ver);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"2160p%shz: 1\n",
			dv->sup_2160p60hz ? "60" : "30");
		pos += snprintf(buf + pos, PAGE_SIZE,
			"Support mode:\n");
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  DV_RGB_444_8BIT\n");
		if (dv->sup_yuv422_12bit)
			pos += snprintf(buf + pos, PAGE_SIZE,
				"  DV_YCbCr_422_12BIT\n");
	}
	if (dv->ver == 1) {
		pos += snprintf(buf + pos, PAGE_SIZE,
			"VSVDB Version: V%d(%d-byte)\n",
			dv->ver, dv->length + 1);
		if (dv->length == 0xB) {
			pos += snprintf(buf + pos, PAGE_SIZE,
				"2160p%shz: 1\n",
				dv->sup_2160p60hz ? "60" : "30");
			pos += snprintf(buf + pos, PAGE_SIZE,
				"Support mode:\n");
			pos += snprintf(buf + pos, PAGE_SIZE,
				"  DV_RGB_444_8BIT\n");
			if (dv->sup_yuv422_12bit)
				pos += snprintf(buf + pos, PAGE_SIZE,
				"  DV_YCbCr_422_12BIT\n");
			if (dv->low_latency == 0x01)
				pos += snprintf(buf + pos, PAGE_SIZE,
					"  LL_YCbCr_422_12BIT\n");
		}

		if (dv->length == 0xE) {
			pos += snprintf(buf + pos, PAGE_SIZE,
				"2160p%shz: 1\n",
				dv->sup_2160p60hz ? "60" : "30");
			pos += snprintf(buf + pos, PAGE_SIZE,
				"Support mode:\n");
			pos += snprintf(buf + pos, PAGE_SIZE,
				"  DV_RGB_444_8BIT\n");
			if (dv->sup_yuv422_12bit)
				pos += snprintf(buf + pos, PAGE_SIZE,
				"  DV_YCbCr_422_12BIT\n");
		}
	}
	if (dv->ver == 2) {
		pos += snprintf(buf + pos, PAGE_SIZE,
			"VSVDB Version: V%d\n", dv->ver);
		pos += snprintf(buf + pos, PAGE_SIZE,
			"2160p%shz: 1\n",
			dv->sup_2160p60hz ? "60" : "30");
		pos += snprintf(buf + pos, PAGE_SIZE,
			"Support mode:\n");
		if ((dv->Interface != 0x00) && (dv->Interface != 0x01)) {
			pos += snprintf(buf + pos, PAGE_SIZE,
				"  DV_RGB_444_8BIT\n");
			if (dv->sup_yuv422_12bit)
				pos += snprintf(buf + pos, PAGE_SIZE,
					"  DV_YCbCr_422_12BIT\n");
		}
		pos += snprintf(buf + pos, PAGE_SIZE,
			"  LL_YCbCr_422_12BIT\n");
		if ((dv->Interface == 0x01) || (dv->Interface == 0x03)) {
			if (dv->sup_10b_12b_444 == 0x1) {
				pos += snprintf(buf + pos, PAGE_SIZE,
					"  LL_RGB_444_10BIT\n");
			}
			if (dv->sup_10b_12b_444 == 0x2) {
				pos += snprintf(buf + pos, PAGE_SIZE,
					"  LL_RGB_444_12BIT\n");
			}
		}
	}
	pos += snprintf(buf + pos, PAGE_SIZE,
		"IEEEOUI: 0x%06x\n", dv->ieeeoui);
	pos += snprintf(buf + pos, PAGE_SIZE,
		"EMP: %d\n", dv->dv_emp_cap);
	pos += snprintf(buf + pos, PAGE_SIZE, "VSVDB: ");
	for (i = 0; i < (dv->length + 1); i++)
		pos += snprintf(buf+pos, PAGE_SIZE, "%02x",
		dv->rawdata[i]);
	pos += snprintf(buf + pos, PAGE_SIZE, "\n");
	pos += snprintf(buf + pos, PAGE_SIZE,
		"Length: %d\n", dv->length);
	pos += snprintf(buf + pos, PAGE_SIZE,
		"TmaxM: %dnti\n", dv->tmaxLUM);
	pos += snprintf(buf + pos, PAGE_SIZE,
		"TmaxQ: %dpqi\n", dv->tmaxPQ);
	pos += snprintf(buf + pos, PAGE_SIZE,
		"Rx: %drxi\nRy: %dryi\n", dv->Rx, dv->Ry);
	pos += snprintf(buf + pos, PAGE_SIZE,
		"Gx: %dgxi\nGy: %dgyi\n", dv->Gx, dv->Gy);
	pos += snprintf(buf + pos, PAGE_SIZE,
		"Bx: %dbxi\nBy: %dbyi\n", dv->Bx, dv->By);
	return pos;
}

static ssize_t show_dv_cap(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	const struct dv_info *dv = &hdmitx_device.rxcap.dv_info;

	if (dv->ieeeoui != DV_IEEE_OUI || hdmitx_device.hdr_priority) {
		pos += snprintf(buf + pos, PAGE_SIZE,
			"The Rx don't support DolbyVision\n");
		return pos;
	}
	return _show_dv_cap(dev, attr, buf, dv);
}

static ssize_t show_dv_cap2(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	const struct dv_info *dv2 = &hdmitx_device.rxcap.dv_info2;

	return _show_dv_cap(dev, attr, buf, dv2);
}

static ssize_t show_aud_ch(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	   int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE,
		"hdmi_channel = %d ch\n",
		hdmitx_device.hdmi_ch ? hdmitx_device.hdmi_ch + 1 : 0);
	return pos;
}

static ssize_t store_aud_ch(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (strncmp(buf, "6ch", 3) == 0)
		hdmitx_device.hdmi_ch = 5;
	else if (strncmp(buf, "8ch", 3) == 0)
		hdmitx_device.hdmi_ch = 7;
	else if (strncmp(buf, "2ch", 3) == 0)
		hdmitx_device.hdmi_ch = 1;
	else
		return count;

	hdmitx_device.audio_param_update_flag = 1;
	hdmitx_device.force_audio_flag = 1;

	return count;
}

/*
 *  1: set avmute
 * -1: clear avmute
 *  0: off avmute
 */
static ssize_t store_avmute(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int cmd = OFF_AVMUTE;
	static int mask0;
	static int mask1;
	static DEFINE_MUTEX(avmute_mutex);
	unsigned int mute_us =
		hdmitx_device.debug_param.avmute_frame * hdmitx_get_frame_duration();

	pr_info("store_avmute %s\n", buf);
	mutex_lock(&avmute_mutex);
	if (strncmp(buf, "-1", 2) == 0) {
		cmd = CLR_AVMUTE;
		mask0 = -1;
	} else if (strncmp(buf, "0", 1) == 0) {
		cmd = OFF_AVMUTE;
		mask0 = 0;
	} else if (strncmp(buf, "1", 1) == 0) {
		cmd = SET_AVMUTE;
		mask0 = 1;
	}
	if (strncmp(buf, "r-1", 3) == 0) {
		cmd = CLR_AVMUTE;
		mask1 = -1;
	} else if (strncmp(buf, "r0", 2) == 0) {
		cmd = OFF_AVMUTE;
		mask1 = 0;
	} else if (strncmp(buf, "r1", 2) == 0) {
		cmd = SET_AVMUTE;
		mask1 = 1;
	}
	if ((mask0 == 1) || (mask1 == 1))
		cmd = SET_AVMUTE;
	else if ((mask0 == -1) && (mask1 == -1))
		cmd = CLR_AVMUTE;
	hdmitx_device.hwop.cntlmisc(&hdmitx_device, MISC_AVMUTE_OP, cmd);
	if (cmd == SET_AVMUTE && hdmitx_device.debug_param.avmute_frame > 0)
		msleep(mute_us / 1000);
	mutex_unlock(&avmute_mutex);

	return count;
}

static ssize_t show_avmute(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	int ret = 0;
	int pos = 0;

	ret = hdev->hwop.cntlmisc(hdev, MISC_READ_AVMUTE_OP, 0);
	pos += snprintf(buf + pos, PAGE_SIZE, "%d", ret);

	return pos;
}

/*
 * 0: clear vic
 */
static ssize_t store_vic(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (strncmp(buf, "0", 1) == 0) {
		hdev->hwop.cntlconfig(hdev, CONF_CLR_AVI_PACKET, 0);
		hdev->hwop.cntlconfig(hdev, CONF_CLR_VSDB_PACKET, 0);
	}

	return count;
}

static ssize_t show_vic(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	enum hdmi_vic vic = HDMI_Unknown;
	int pos = 0;

	vic = hdev->hwop.getstate(hdev, STAT_VIDEO_VIC, 0);
	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n", vic);

	return pos;
}

/*
 *  1: enable hdmitx phy
 *  0: disable hdmitx phy
 */
static ssize_t store_phy(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int cmd = TMDS_PHY_ENABLE;

	pr_info(SYS "store_phy %s\n", buf);

	if (strncmp(buf, "0", 1) == 0)
		cmd = TMDS_PHY_DISABLE;
	else if (strncmp(buf, "1", 1) == 0)
		cmd = TMDS_PHY_ENABLE;
	else
		pr_info(SYS "set phy wrong: %s\n", buf);

	hdmitx_device.hwop.cntlmisc(&hdmitx_device, MISC_TMDS_PHY_OP, cmd);
	return count;
}

static ssize_t show_phy(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return 0;
}

static ssize_t store_rxsense_policy(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int val = 0;

	if (isdigit(buf[0])) {
		val = buf[0] - '0';
		pr_info(SYS "hdmitx: set rxsense_policy as %d\n", val);
		if ((val == 0) || (val == 1))
			hdmitx_device.rxsense_policy = val;
		else
			pr_info(SYS "only accept as 0 or 1\n");
	}
	if (hdmitx_device.rxsense_policy)
		queue_delayed_work(hdmitx_device.rxsense_wq,
			&hdmitx_device.work_rxsense, 0);
	else
		cancel_delayed_work(&hdmitx_device.work_rxsense);


	return count;
}

static ssize_t show_rxsense_policy(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n",
		hdmitx_device.rxsense_policy);

	return pos;
}

/* cedst_policy: 0, no CED feature
 *	       1, auto mode, depends on RX scdc_present
 *	       2, forced CED feature
 */
static ssize_t store_cedst_policy(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int val = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (isdigit(buf[0])) {
		val = buf[0] - '0';
		pr_info("hdmitx: set cedst_policy as %d\n", val);
		if ((val == 0) || (val == 1) || (val == 2)) {
			hdev->cedst_policy = val;
			if (val == 1) { /* Auto mode, depends on Rx */
				/* check RX scdc_present */
				if (hdev->rxcap.scdc_present)
					hdev->cedst_policy = 1;
				else
					hdev->cedst_policy = 0;
			}
			if (val == 2) /* Force mode */
				hdev->cedst_policy = 1;
			/* assgin cedst_en from dts or here */
			hdev->cedst_en = hdev->cedst_policy;
		} else
			pr_info("only accept as 0, 1(auto), or 2(force)\n");
	}
	if (hdev->cedst_policy)
		queue_delayed_work(hdev->cedst_wq, &hdev->work_cedst, 0);
	else
		cancel_delayed_work(&hdev->work_cedst);
	/* free cedst_buf */
	if (strncmp("-1", buf, 2) == 0)
		cedst_free_buf(hdev);

	return count;
}

static ssize_t show_cedst_policy(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n",
		hdmitx_device.cedst_policy);

	return pos;
}

static ssize_t show_cedst_count(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	struct ced_cnt *ced = &hdmitx_device.ced_cnt;
	struct scdc_locked_st *ch_st = &hdmitx_device.chlocked_st;

	if (!ch_st->clock_detected)
		pos += snprintf(buf + pos, PAGE_SIZE, "clock undetected\n");
	if (!ch_st->ch0_locked)
		pos += snprintf(buf + pos, PAGE_SIZE, "CH0 unlocked\n");
	if (!ch_st->ch1_locked)
		pos += snprintf(buf + pos, PAGE_SIZE, "CH1 unlocked\n");
	if (!ch_st->ch2_locked)
		pos += snprintf(buf + pos, PAGE_SIZE, "CH2 unlocked\n");
	if (ced->ch0_valid && ced->ch0_cnt)
		pos += snprintf(buf + pos, PAGE_SIZE, "CH0 ErrCnt 0x%x\n",
			ced->ch0_cnt);
	if (ced->ch1_valid && ced->ch1_cnt)
		pos += snprintf(buf + pos, PAGE_SIZE, "CH1 ErrCnt 0x%x\n",
			ced->ch1_cnt);
	if (ced->ch2_valid && ced->ch2_cnt)
		pos += snprintf(buf + pos, PAGE_SIZE, "CH2 ErrCnt 0x%x\n",
			ced->ch2_cnt);
	memset(ced, 0, sizeof(*ced));

	return pos;
}

static ssize_t store_phy_idx(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int val = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (isdigit(buf[0])) {
		val = buf[0] - '0';
		pr_info("hdmitx: set phy_idx as %d\n", val);
		if ((val == 0) || (val == 1) || (val == 2)) {
			mutex_lock(&setclk_mutex);
			if (hdev->phy_idx != val)
				hdmitx_hdr_transport_changed(hdev);
			hdev->phy_idx = val;
			if (!hdev->cedst_buf)
				cedst_malloc_buf(hdev);
			mutex_unlock(&setclk_mutex);
		} else {
			pr_info("hdmitx: only accept as 0(default), 1, or 2\n");
		}
	}

	return count;
}

static ssize_t show_phy_idx(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n", hdmitx_device.phy_idx);

	return pos;
}

static ssize_t show_phy_eval(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	int val = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (!hdev->cedst_buf) {
		pr_info("%s[%d]\n", __func__, __LINE__);
		return pos;
	}

	val = cedst_phy_evaluation(hdev);
	// only return as 0, 1, or 2
	if (!(val == 0 || val == 1 || val == 2)) {
		val = 0;
		pr_info("hdmitx cedst_phy_evaluation return error\n");
	}
	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n", val);

	return pos;
}

static ssize_t store_sspll(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int val = 0;

	if (isdigit(buf[0])) {
		val = buf[0] - '0';
		pr_info(SYS "set sspll : %d\n", val);
		if ((val == 0) || (val == 1)) {
			/* Serialised with the modeset's same-mode record. */
			mutex_lock(&setclk_mutex);
			hdmitx_device.sspll = val;
			/* The next modeset programs a different PLL. */
			hdmitx_same_mode_hw_changed();
			mutex_unlock(&setclk_mutex);
		} else
			pr_info(SYS "sspll only accept as 0 or 1\n");
	}

	return count;
}

static ssize_t show_sspll(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n",
		hdmitx_device.sspll);

	return pos;
}

static ssize_t store_frac_rate(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int val = 0;

	if (isdigit(buf[0])) {
		val = buf[0] - '0';
		pr_info(SYS "set frac_rate_policy as %d\n", val);
		if ((val == 0) || (val == 1)) {
			mutex_lock(&setclk_mutex);
			if (hdmitx_device.frac_rate_policy != val)
				hdmitx_hdr_transport_changed(&hdmitx_device);
			hdmitx_device.frac_rate_policy = val;
			mutex_unlock(&setclk_mutex);
		} else
			pr_info(SYS "only accept as 0 or 1\n");
	}

	return count;
}

static ssize_t show_frac_rate(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n",
		hdmitx_device.frac_rate_policy);

	return pos;
}

static ssize_t store_hdcp_type_policy(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int val = 0;

	if (strncmp(buf, "0", 1) == 0)
		val = 0;
	if (strncmp(buf, "1", 1) == 0)
		val = 1;
	if (strncmp(buf, "-1", 2) == 0)
		val = -1;
	pr_info(SYS "set hdcp_type_policy as %d\n", val);
	hdmitx_device.hdcp_type_policy = val;

	return count;
}

static ssize_t show_hdcp_type_policy(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n",
		hdmitx_device.hdcp_type_policy);

	return pos;
}

static ssize_t store_hdcp_clkdis(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	hdmitx_device.hwop.cntlmisc(&hdmitx_device, MISC_HDCP_CLKDIS,
		buf[0] == '1' ? 1 : 0);
	return count;
}

static ssize_t show_hdcp_clkdis(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return 0;
}

static ssize_t store_hdcp_pwr(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (buf[0] == '1') {
		hdmitx_device.hdcp_tst_sig = 1;
		pr_info(SYS "set hdcp_pwr 1\n");
	}

	return count;
}

static ssize_t show_hdcp_pwr(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	if (hdmitx_device.hdcp_tst_sig == 1) {
		pos += snprintf(buf + pos, PAGE_SIZE, "%d\n",
			hdmitx_device.hdcp_tst_sig);
		hdmitx_device.hdcp_tst_sig = 0;
		pr_info(SYS "restore hdcp_pwr 0\n");
	}

	return pos;
}

static ssize_t store_hdcp_byp(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	pr_info(SYS "store_hdcp_byp\n");

	hdmitx_device.hwop.cntlmisc(&hdmitx_device, MISC_HDCP_CLKDIS,
		buf[0] == '1' ? 1 : 0);

	return count;
}

static ssize_t show_hdcp_lstore(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	/* if current TX is RP-TX, then return lstore as 00 */
	/* hdcp_lstore is used under only TX */
	if (hdmitx_device.repeater_tx == 1) {
		pos += snprintf(buf + pos, PAGE_SIZE, "00\n");
		return pos;
	}

	if (hdmitx_device.lstore < 0x10) {
		hdmitx_device.lstore = 0;
		if (hdmitx_device.hwop.cntlddc(&hdmitx_device,
					       DDC_HDCP_14_LSTORE, 0))
			hdmitx_device.lstore += 1;
		if (hdmitx_device.hwop.cntlddc(&hdmitx_device,
					       DDC_HDCP_22_LSTORE, 0))
			hdmitx_device.lstore += 2;
	}
	if ((hdmitx_device.lstore & 0x3) == 0x3) {
		pos += snprintf(buf + pos, PAGE_SIZE, "14+22\n");
	} else {
		if (hdmitx_device.lstore & 0x1)
			pos += snprintf(buf + pos, PAGE_SIZE, "14\n");
		if (hdmitx_device.lstore & 0x2)
			pos += snprintf(buf + pos, PAGE_SIZE, "22\n");
		if ((hdmitx_device.lstore & 0xf) == 0)
			pos += snprintf(buf + pos, PAGE_SIZE, "00\n");
	}
	return pos;
}

static ssize_t store_hdcp_lstore(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	pr_info("hdcp: set lstore as %s\n", buf);
	if (strncmp(buf, "0", 1) == 0)
		hdmitx_device.lstore = 0x10;
	if (strncmp(buf, "11", 2) == 0)
		hdmitx_device.lstore = 0x11;
	if (strncmp(buf, "12", 2) == 0)
		hdmitx_device.lstore = 0x12;
	if (strncmp(buf, "13", 2) == 0)
		hdmitx_device.lstore = 0x13;

	return count;
}

static int rptxlstore;
static ssize_t show_hdcp_rptxlstore(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	/* if current TX is not RP-TX, then return rptxlstore as 00 */
	/* hdcp_rptxlstore is used under only RP-TX */
	if (hdmitx_device.repeater_tx == 0) {
		pos += snprintf(buf + pos, PAGE_SIZE, "00\n");
		return pos;
	}

	if (rptxlstore < 0x10) {
		rptxlstore = 0;
		if (hdmitx_device.hwop.cntlddc(&hdmitx_device,
					       DDC_HDCP_14_LSTORE, 0))
			rptxlstore += 1;
		if (hdmitx_device.hwop.cntlddc(&hdmitx_device,
					       DDC_HDCP_22_LSTORE, 0))
			rptxlstore += 2;
	}
	if (rptxlstore & 0x1)
		pos += snprintf(buf + pos, PAGE_SIZE, "14\n");
	if (rptxlstore & 0x2)
		pos += snprintf(buf + pos, PAGE_SIZE, "22\n");
	if ((rptxlstore & 0xf) == 0)
		pos += snprintf(buf + pos, PAGE_SIZE, "00\n");
	return pos;
}

static ssize_t store_hdcp_rptxlstore(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	pr_info("hdcp: set lstore as %s\n", buf);
	if (strncmp(buf, "0", 1) == 0)
		rptxlstore = 0x10;
	if (strncmp(buf, "11", 2) == 0)
		rptxlstore = 0x11;
	if (strncmp(buf, "12", 2) == 0)
		rptxlstore = 0x12;
	if (strncmp(buf, "13", 2) == 0)
		rptxlstore = 0x13;

	return count;
}

static ssize_t show_div40(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\n",
					hdmitx_device.para->tmds_clk_div40);

	return pos;
}

static ssize_t store_div40(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	hdev->hwop.cntlddc(hdev, DDC_SCDC_DIV40_SCRAMB, buf[0] == '1');

	return count;
}

static ssize_t show_hdcp_mode(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	switch (hdmitx_device.hdcp_mode) {
	case 1:
		pos += snprintf(buf + pos, PAGE_SIZE, "14");
		break;
	case 2:
		pos += snprintf(buf + pos, PAGE_SIZE, "22");
		break;
	default:
		pos += snprintf(buf + pos, PAGE_SIZE, "off");
		break;
	}

	return pos;
}

static ssize_t store_hdcp_mode(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	enum hdmi_vic vic =
		hdmitx_device.hwop.getstate(&hdmitx_device, STAT_VIDEO_VIC, 0);
/* temporarily mark, no use SW I2C any more */
#if 0
	/* Issue SW I2C transaction to take advantage of SDA recovery logic */
	char tmp[8];

	hdmitx_device.hwop.cntlddc(&hdmitx_device, DDC_PIN_MUX_OP, PIN_UNMUX);
	edid_rx_data(0x0, tmp, sizeof(tmp));
	hdmitx_device.hwop.cntlddc(&hdmitx_device, DDC_PIN_MUX_OP, PIN_MUX);
#endif

	pr_info(SYS "hdcp: set mode as %s\n", buf);
	hdmitx_device.hwop.cntlddc(&hdmitx_device, DDC_HDCP_MUX_INIT, 1);
	hdmitx_device.hwop.cntlddc(&hdmitx_device, DDC_HDCP_GET_AUTH, 0);
	if (strncmp(buf, "0", 1) == 0) {
		hdmitx_device.hdcp_mode = 0;
		hdmitx_device.hwop.cntlddc(&hdmitx_device,
			DDC_HDCP_OP, HDCP14_OFF);
		hdmitx_hdcp_do_work(&hdmitx_device);
	}
	if (strncmp(buf, "1", 1) == 0) {
		if ((vic == HDMI_576p50) ||
		    (vic == HDMI_576p50_16x9))
			usleep_range(500000, 500010);
		hdmitx_device.hdcp_mode = 1;
		hdmitx_hdcp_do_work(&hdmitx_device);
		hdmitx_device.hwop.cntlddc(&hdmitx_device,
			DDC_HDCP_OP, HDCP14_ON);
	}
	if (strncmp(buf, "2", 1) == 0) {
		hdmitx_device.hdcp_mode = 2;
		hdmitx_hdcp_do_work(&hdmitx_device);
		hdmitx_device.hwop.cntlddc(&hdmitx_device,
			DDC_HDCP_MUX_INIT, 2);
	}

	return count;
}

static bool hdcp_sticky_mode;
static ssize_t show_hdcp_stickmode(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\n", hdcp_sticky_mode);

	return pos;
}

static ssize_t store_hdcp_stickmode(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (buf[0] == '0')
		hdcp_sticky_mode = 0;
	if (buf[0] == '1')
		hdcp_sticky_mode = 1;

	return count;
}

static unsigned char hdcp_sticky_step;
static ssize_t show_hdcp_stickstep(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%x\n", hdcp_sticky_step);
	if (hdcp_sticky_step)
		hdcp_sticky_step = 0;

	return pos;
}

static ssize_t store_hdcp_stickstep(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (isdigit(buf[0]))
		hdcp_sticky_step = buf[0] - '0';

	return count;
}

/* Indicate whether a rptx under repeater */
static ssize_t show_repeater_tx(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\n",
		!!hdmitx_device.repeater_tx);

	return pos;
}

#include <linux/amlogic/media/vout/hdmi_tx/hdmi_rptx.h>

void direct_hdcptx14_opr(enum rptx_hdcp14_cmd cmd, void *args)
{
	int rst;
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (hdmitx_device.hdmi_init != 1)
		return;

	pr_info("%s[%d] cmd: %d\n", __func__, __LINE__, cmd);
	switch (cmd) {
	case RPTX_HDCP14_OFF:
		hdev->hdcp_mode = 0;
		hdev->hwop.cntlddc(hdev, DDC_HDCP_OP, HDCP14_OFF);
		break;
	case RPTX_HDCP14_ON:
		hdev->hdcp_mode = 1;
		hdev->hwop.cntlddc(hdev, DDC_HDCP_OP, HDCP14_ON);
		break;
	case RPTX_HDCP14_GET_AUTHST:
		rst = hdev->hwop.cntlddc(hdev, DDC_HDCP_GET_AUTH, 0);
		*(int *)args = rst;
		break;
	}
}
EXPORT_SYMBOL(direct_hdcptx14_opr);

static ssize_t store_hdcp_ctrl(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	if (hdev->hwop.cntlddc(hdev, DDC_HDCP_14_LSTORE, 0) == 0)
		return count;

	/* for repeater */
	if (hdev->repeater_tx) {
		dev_warn(dev, "hdmitx20: %s\n", buf);
		if (strncmp(buf, "rstop", 5) == 0) {
			if (strncmp(buf+5, "14", 2) == 0)
				hdev->hwop.cntlddc(hdev, DDC_HDCP_OP,
					HDCP14_OFF);
			if (strncmp(buf+5, "22", 2) == 0)
				hdev->hwop.cntlddc(hdev, DDC_HDCP_OP,
					HDCP22_OFF);
			hdev->hdcp_mode = 0;
			hdmitx_hdcp_do_work(hdev);
		}
		return count;
	}
	/* for non repeater */
	if (strncmp(buf, "stop", 4) == 0) {
		dev_warn(dev, "hdmitx20: %s\n", buf);
		if (strncmp(buf+4, "14", 2) == 0)
			hdev->hwop.cntlddc(hdev, DDC_HDCP_OP, HDCP14_OFF);
		if (strncmp(buf+4, "22", 2) == 0)
			hdev->hwop.cntlddc(hdev, DDC_HDCP_OP, HDCP22_OFF);
		hdev->hdcp_mode = 0;
		hdmitx_hdcp_do_work(hdev);
	}

	return count;
}

static ssize_t show_hdcp_ctrl(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return 0;
}

static ssize_t show_hdcp_ksv_info(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0, i;
	char bksv_buf[5];

	hdmitx_device.hwop.cntlddc(&hdmitx_device, DDC_HDCP_GET_BKSV,
		(unsigned long int)bksv_buf);

	pos += snprintf(buf+pos, PAGE_SIZE, "HDCP14 BKSV: ");
	for (i = 0; i < 5; i++) {
		pos += snprintf(buf+pos, PAGE_SIZE, "%02x",
			bksv_buf[i]);
	}
	pos += snprintf(buf+pos, PAGE_SIZE, "  %s\n",
		hdcp_ksv_valid(bksv_buf) ? "Valid" : "Invalid");

	return pos;
}

/* Special FBC check */
static int check_fbc_special(unsigned char *edid_dat)
{
	if ((edid_dat[250] == 0xfb) && (edid_dat[251] == 0x0c))
		return 1;
	else
		return 0;
}

static ssize_t show_hdcp_ver(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	uint32_t ver = 0U;

	if (check_fbc_special(&hdmitx_device.EDID_buf[0])
	    || check_fbc_special(&hdmitx_device.EDID_buf1[0])) {
		pos += snprintf(buf+pos, PAGE_SIZE, "00\n\r");
		return pos;
	}

	/* if TX don't have HDCP22 key, skip RX hdcp22 ver */
	if (hdmitx_device.hwop.cntlddc(&hdmitx_device,
				       DDC_HDCP_22_LSTORE, 0) == 0)
		goto next;

	/* Detect RX support HDCP22 */
	mutex_lock(&getedid_mutex);
	ver = hdcp_rd_hdcp22_ver();
	mutex_unlock(&getedid_mutex);
	if (ver) {
		pos += snprintf(buf+pos, PAGE_SIZE, "22\n\r");
		pos += snprintf(buf+pos, PAGE_SIZE, "14\n\r");
		return pos;
	}
next:	/* Detect RX support HDCP14 */
	/* Here, must assume RX support HDCP14, otherwise affect 1A-03 */
	pos += snprintf(buf+pos, PAGE_SIZE, "14\n\r");
	return pos;

}

void setup_drm_hdmi_hpd(unsigned char hpd_state)
{
	hdmitx_device.hpd_state = hpd_state;
}

void setup_drm_mode_setting(unsigned char drm_mode_setting)
{
	hdmitx_device.drm_mode_setting = drm_mode_setting;
}

static ssize_t show_hpd_state(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d",
		hdmitx_device.hpd_state);
	return pos;
}

static ssize_t show_mode_setting(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d",
		hdmitx_device.drm_mode_setting);
	return pos;
}

static ssize_t show_hdmi_used(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d",
		hdmitx_device.already_used);
	return pos;
}

static ssize_t show_fake_plug(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%d", hdmitx_device.hpd_state);
}

static ssize_t store_fake_plug(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	hdmitx_hdr_transport_untrusted(hdev);
	pr_info("hdmitx: fake plug %s\n", buf);

	if (strncmp(buf, "1", 1) == 0)
		hdev->hpd_state = 1;

	if (strncmp(buf, "0", 1) == 0)
		hdev->hpd_state = 0;

	extcon_set_state_sync(hdmitx_extcon_hdmi, EXTCON_DISP_HDMI,
			      hdev->hpd_state);
	hdmitx_set_uevent(HDMITX_HPD_EVENT, hdev->hpd_state);

	return count;
}

static ssize_t show_rxsense_state(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;
	int sense;
	struct hdmitx_dev *hdev = &hdmitx_device;

	sense = hdev->hwop.cntlmisc(hdev, MISC_TMDS_RXSENSE, 0);

	pos += snprintf(buf + pos, PAGE_SIZE, "%d", sense);
	return pos;
}

static ssize_t show_rhpd_state(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct hdmitx_dev *hdev = &hdmitx_device;
	int st;

	st = hdev->hwop.cntlmisc(hdev, MISC_HPD_GPI_ST, 0);

	return snprintf(buf, PAGE_SIZE, "%d", hdev->rhpd_state);
}

static ssize_t show_max_exceed_state(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	return snprintf(buf, PAGE_SIZE, "%d", hdev->hdcp_max_exceed_state);
}

static ssize_t show_hdmi_init(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\n\r", hdmitx_device.hdmi_init);
	return pos;
}

static ssize_t show_ready(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\r\n",
		hdmitx_device.ready);
	return pos;
}

static ssize_t store_ready(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (strncmp(buf, "0", 1) == 0)
		hdmitx_device.ready = 0;
	if (strncmp(buf, "1", 1) == 0)
		hdmitx_device.ready = 1;
	return count;
}

static ssize_t show_support_3d(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf+pos, PAGE_SIZE, "%d\n",
		hdmitx_device.rxcap.threeD_present);
	return pos;
}

// enum from xbmc/rendering/RenderSystemTypes.h
enum RENDER_STEREO_MODE
{
  RENDER_STEREO_MODE_OFF,
  RENDER_STEREO_MODE_SPLIT_HORIZONTAL,
  RENDER_STEREO_MODE_SPLIT_VERTICAL,
  RENDER_STEREO_MODE_ANAGLYPH_RED_CYAN,
  RENDER_STEREO_MODE_ANAGLYPH_GREEN_MAGENTA,
  RENDER_STEREO_MODE_ANAGLYPH_YELLOW_BLUE,
  RENDER_STEREO_MODE_INTERLACED,
  RENDER_STEREO_MODE_CHECKERBOARD,
  RENDER_STEREO_MODE_HARDWAREBASED,
  RENDER_STEREO_MODE_MONO,
  RENDER_STEREO_MODE_COUNT,

  // Pseudo modes
  RENDER_STEREO_MODE_AUTO = 100,
  RENDER_STEREO_MODE_UNDEFINED = 999,
};

static ssize_t show_stereo_mode(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	if (hdmitx_device.flag_3dtb)
		pos += snprintf(buf, PAGE_SIZE, "%d\n",
			RENDER_STEREO_MODE_SPLIT_HORIZONTAL);
	else if (hdmitx_device.flag_3dss)
		pos += snprintf(buf, PAGE_SIZE, "%d\n",
			RENDER_STEREO_MODE_SPLIT_VERTICAL);
	else if (hdmitx_device.flag_3dfp)
		pos += snprintf(buf, PAGE_SIZE, "%d\n",
			RENDER_STEREO_MODE_HARDWAREBASED);
	else
		pos += snprintf(buf, PAGE_SIZE, "%d\n",
			RENDER_STEREO_MODE_OFF);

	return pos;
}

static ssize_t show_sysctrl_enable(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\r\n",
		hdmitx_device.systemcontrol_on);
	return pos;
}

static ssize_t store_sysctrl_enable(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	if (strncmp(buf, "0", 1) == 0)
		hdmitx_device.systemcontrol_on = false;
	if (strncmp(buf, "1", 1) == 0)
		hdmitx_device.systemcontrol_on = true;
	return count;
}

static ssize_t hdr_mute_frame_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pos += snprintf(buf + pos, PAGE_SIZE, "%d\r\n", hdr_mute_frame);
	return pos;
}

static ssize_t hdr_mute_frame_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned long mute_frame = 0;

	pr_info("set hdr_mute_frame: %s\n", buf);
	if (kstrtoul(buf, 10, &mute_frame) == 0)
		hdr_mute_frame = mute_frame;
	return count;
}

#undef pr_fmt
#define pr_fmt(fmt) "" fmt
void print_drm_config_data(void)
{
	enum hdmi_hdr_transfer hdr_transfer_feature;
	enum hdmi_hdr_color hdr_color_feature;
	unsigned int colormetry;
	unsigned int hcnt, vcnt;

	pr_info("***drm_config_data***\n");
	hdr_transfer_feature = (drm_config_data.features >> 8) & 0xff;
	hdr_color_feature = (drm_config_data.features >> 16) & 0xff;
	colormetry = (drm_config_data.features >> 30) & 0x1;
	pr_info("tf=%u, cf=%u, colormetry=%u\n",
		hdr_transfer_feature, hdr_color_feature,
		colormetry);

	pr_info("primaries:\n");
	for (vcnt = 0; vcnt < 3; vcnt++) {
		for (hcnt = 0; hcnt < 2; hcnt++)
			pr_info("%u, ", drm_config_data.primaries[vcnt][hcnt]);
		pr_info("\n");
	}

	pr_info("white_point: ");
	for (hcnt = 0; hcnt < 2; hcnt++)
		pr_info("%u, ", drm_config_data.white_point[hcnt]);
	pr_info("\n");

	pr_info("luminance: ");
	for (hcnt = 0; hcnt < 2; hcnt++)
		pr_info("%u, ", drm_config_data.luminance[hcnt]);
	pr_info("\n");

	pr_info("max_content: %u, ", drm_config_data.max_content);
	pr_info("max_frame_average: %u\n", drm_config_data.max_frame_average);
}

void print_vsif_config_data(void)
{
	struct dv_vsif_para *data;

	data = &vsif_debug_info.data;
	pr_info("***vsif_config_data***\n");
	pr_info("type: %u, tunnel: %u, sigsdr: %u\n",
		vsif_debug_info.type,
		vsif_debug_info.tunnel_mode,
		vsif_debug_info.signal_sdr);
	pr_info("dv_vsif_para:\n");
	pr_info("ver: %u len: %u\n", data->ver, data->length);
	pr_info("ll: %u dvsig: %u\n", data->vers.ver2.low_latency,
		data->vers.ver2.dobly_vision_signal);
	pr_info("bcMD: %u axMD: %u\n", data->vers.ver2.backlt_ctrl_MD_present,
		data->vers.ver2.auxiliary_MD_present);
	pr_info("PQhi: %u PQlow: %u\n", data->vers.ver2.eff_tmax_PQ_hi,
		data->vers.ver2.eff_tmax_PQ_low);
	pr_info("axrm: %u, axrv: %u, ", data->vers.ver2.auxiliary_runmode,
		data->vers.ver2.auxiliary_runversion);
	pr_info("axdbg: %u\n", data->vers.ver2.auxiliary_debug0);
}

void print_hdr10p_config_data(void)
{
	unsigned int hcnt, vcnt;
	unsigned char *tmp;

	pr_info("***hdr10p_config_data***\n");
	pr_info("appver: %u, tlum: %u, avgrgb: %u\n",
		hdr10p_config_data.application_version,
		hdr10p_config_data.targeted_max_lum,
		hdr10p_config_data.average_maxrgb);
	tmp = hdr10p_config_data.distribution_values;
	pr_info("distribution_values:\n");
	for (vcnt = 0; vcnt < 3; vcnt++) {
		for (hcnt = 0; hcnt < 3; hcnt++)
			pr_info("%u, ", tmp[vcnt * 3 + hcnt]);
		pr_info("\n");
	}

	pr_info("nbca: %u, knpx: %u, knpy: %u\n",
		hdr10p_config_data.num_bezier_curve_anchors,
		hdr10p_config_data.knee_point_x,
		hdr10p_config_data.knee_point_y);
	tmp = hdr10p_config_data.bezier_curve_anchors;
	pr_info("bezier_curve_anchors:\n");
	for (vcnt = 0; vcnt < 3; vcnt++) {
		for (hcnt = 0; hcnt < 3; hcnt++)
			pr_info("%u, ", tmp[vcnt * 3 + hcnt]);
		pr_info("\n");
	}

	pr_info("gof: %u, ndf: %u\n",
		hdr10p_config_data.graphics_overlay_flag,
		hdr10p_config_data.no_delay_flag);
}

void print_hdmiaud_config_data(void)
{
	pr_info("***hdmiaud_config_data***\n");
	pr_info("type: %u, chnum: %u, samrate: %u, samsize: %u\n",
		hdmiaud_config_data.type,
		hdmiaud_config_data.channel_num,
		hdmiaud_config_data.sample_rate,
		hdmiaud_config_data.sample_size);
}

void print_emp_config_data(void)
{
	unsigned char *data;
	unsigned int hcnt, vcnt, size;

	data = emp_config_data.data;

	pr_info("******emp_config_data******\n");
	pr_info("type: %u, size: %u\n",
		emp_config_data.type,
		emp_config_data.size);
	pr_info("data:\n");
	size = emp_config_data.size;
	for (vcnt = 0; vcnt < 8; vcnt++) {
		for (hcnt = 0; hcnt < 16; hcnt++) {
			if (vcnt * 16 + hcnt >= size)
				break;
			pr_info("%u, ", data[vcnt * 16 + hcnt]);
		}
		if (vcnt * 16 + hcnt < size)
			pr_info("\n");
		else
			break;
	}
	pr_info("\n");
}

static ssize_t create_hdmitx_out_attr(char *buf)
{
	unsigned int reg_val;
	unsigned int reg_addr;
	unsigned char *conf;
	int pos = 0;

	reg_addr = HDMITX_DWC_FC_AVICONF0;
	reg_val = hdmitx_rd_reg(reg_addr);

	switch (reg_val & 0x3) {
	case 0:
		conf = "RGB";
		break;
	case 1:
		conf = "422";
		break;
	case 2:
		conf = "444";
		break;
	case 3:
		conf = "420";
	}
	pos += snprintf(buf + pos, PAGE_SIZE, "%s,", conf);

	reg_addr = HDMITX_DWC_VP_PR_CD;
	reg_val = hdmitx_rd_reg(reg_addr);

	switch ((reg_val & 0xf0) >> 4) {
	case 0:
	case 4:
		conf = "8bit";
		break;
	case 5:
		conf = "10bit";
		break;
	case 6:
		conf = "12bit";
		break;
	case 7:
		conf = "16bit";
		break;
	default:
		conf = "reserved";
	}
	pos += snprintf(buf + pos, PAGE_SIZE, "%s", conf);

	return pos;
}

static ssize_t create_hdmitx_out_hdr(char *buf)
{
	unsigned int reg_val, vsd_ieee_id[3];
	unsigned int reg_addr;
	unsigned char *conf;
	int pos = 0;

	if (hdr_status_pos == 2) {
		reg_addr = HDMITX_DWC_FC_VSDIEEEID0;
		reg_val = hdmitx_rd_reg(reg_addr);
		vsd_ieee_id[0] = reg_val;
		reg_addr = HDMITX_DWC_FC_VSDIEEEID1;
		reg_val = hdmitx_rd_reg(reg_addr);
		vsd_ieee_id[1] = reg_val;
		reg_addr = HDMITX_DWC_FC_VSDIEEEID2;
		reg_val = hdmitx_rd_reg(reg_addr);
		vsd_ieee_id[2] = reg_val;

		/*hdmi 1.4b VSIF only Support DolbyVision-Std*/
		if ((vsd_ieee_id[0] == 0x03) &&
		    (vsd_ieee_id[1] == 0x0C) &&
		    (vsd_ieee_id[2] == 0x00)) {
			pos += snprintf(buf + pos, PAGE_SIZE,
					"DolbyVision-Std_hdmi 1.4b VSIF");
		} else if ((vsd_ieee_id[0] == 0x46) &&
			   (vsd_ieee_id[1] == 0xD0) &&
			   (vsd_ieee_id[2] == 0x00)) {
			reg_addr = HDMITX_DWC_FC_AVICONF0;
			reg_val = hdmitx_rd_reg(reg_addr);

			if ((reg_val & 0x3) == 0) {
				/*RGB*/
				reg_addr = HDMITX_DWC_FC_AVICONF2;
				reg_val = hdmitx_rd_reg(reg_addr);
				if (((reg_val & 0xc) >> 2) == 2)/*FULL*/
					pos += snprintf(buf + pos, PAGE_SIZE,
									"DolbyVision-Std");
				else/*LIM*/
					pos += snprintf(buf + pos, PAGE_SIZE,
									"DolbyVision-Lowlatency");
			} else if ((reg_val & 0x3) == 1) {
				/*422*/
				reg_addr = HDMITX_DWC_FC_AVICONF3;
				reg_val = hdmitx_rd_reg(reg_addr);

				if (((reg_val & 0xc) >> 2) == 0)/*LIM*/
					pos += snprintf(buf + pos, PAGE_SIZE,
									"DolbyVision-Lowlatency");
				else/*FULL*/
					pos += snprintf(buf + pos, PAGE_SIZE,
									"DolbyVision-Std");
			} else if ((reg_val & 0x3) == 2) {
		/*444 only one probability: DolbyVision-Lowlatency*/
				pos += snprintf(buf + pos, PAGE_SIZE,
						"DolbyVision-Lowlatency");
			}
		} else {
			pos += snprintf(buf + pos, PAGE_SIZE, "SDR");
		}
	} else {
		reg_addr = HDMITX_DWC_FC_DRM_PB00;
		reg_val = hdmitx_rd_reg(reg_addr);

		switch (reg_val) {
		case 0:
			conf = "SDR";
			break;
		case 1:
			conf = "HDR10-others";
			break;
		case 2:
			conf = "HDR10-GAMMA_ST2084";
			break;
		case 3:
			conf = "HDR10-GAMMA_HLG";
			break;
		default:
			conf = "SDR";
		}
		pos += snprintf(buf + pos, PAGE_SIZE, "%s", conf);
	}
	return pos;
}

static ssize_t show_hdmi_config(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	int pos = 0;
	enum hdmi_vic vic;

	pr_info("************hdmi_config_info************\n");
	pr_info("display_mode\nin:%s\t",
		get_vout_mode_internal());

	vic = hdmitx_device.hwop.getstate(&hdmitx_device, STAT_VIDEO_VIC, 0);
	pr_info("out:%s\n", hdmitx_edid_vic_tab_map_string(vic));

	pos = show_attr(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("attr\nin:%s\t", buf);

	pos = create_hdmitx_out_attr(buf);
	buf[pos] = '\0';
	pr_info("out:%s\n", buf);

	pos = show_hdmi_hdr_status(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("hdr_status\nin:%s\t", buf);

	pos = create_hdmitx_out_hdr(buf);
	buf[pos] = '\0';
	pr_info("out:%s\n", buf);

	pos = show_config(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("\n******config******\n");
	pr_info("%s\n", buf);

	pr_info("******hdcp******\n");
	pos = show_hdcp_mode(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("hdcp_mode:%s\n", buf);

	pos = show_hdcp_lstore(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("hdcp_lstore:%s\n", buf);

	pos = show_hdcp_ver(dev, attr, buf);
	buf[pos] = '\0';
	if (buf[0] == '2')
		pr_info("Sink support hdcp22: yes\n");
	else
		pr_info("Sink support hdcp22: no\n");

	pr_info("******scdc******\n");
	pos = show_div40(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("div40:%s\n", buf);

	pr_info("******hdmi_pll******\n");
	pos = show_sspll(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("sspll:%s\n", buf);

	pr_info("******dv vsif info config vs reg******\n");
	print_vsif_config_data();
	strcpy(buf, "vsif_info");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	pr_info("******drm info config vs reg******\n");
	print_drm_config_data();
	strcpy(buf, "drm_info");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	pr_info("******hdr10p vsif info config vs reg******\n");
	print_hdr10p_config_data();
	strcpy(buf, "vsif_info");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	pr_info("******avi_info reg******\n");
	strcpy(buf, "avi_info");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	pr_info("******gcp_info reg******\n");
	strcpy(buf, "gcp_info");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	print_emp_config_data();

	pr_info("******hdmiaud info config vs reg******\n");
	print_hdmiaud_config_data();
	pr_info("***aud_info in reg***\n");
	strcpy(buf, "aud_info");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	pr_info("***acr_info in reg***\n");
	strcpy(buf, "acr_info");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	pr_info("***aud_sample in reg***\n");
	strcpy(buf, "aud_sample");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	pr_info("***aud_chls in reg***\n");
	strcpy(buf, "aud_chls");
	hdmitx_device.hwop.debugfun(&hdmitx_device, buf);

	memset(buf, 0, PAGE_SIZE);
	return 0;
}

static ssize_t show_hdmirx_info(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	int pos = 0;

	pr_info("************hdmirx_info************\n\n");

	pos = show_hpd_state(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******hpd_edid_parsing******\n");
	pr_info("hpd:%s\t", buf);

	pos = show_edid_parsing(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("edid_parsing:%s\n", buf);

	pos = show_edid(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******edid******\n");
	pr_info("%s\n", buf);

	pos = show_dc_cap(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******dc_cap******\n%s\n", buf);

	pos = show_disp_cap(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******disp_cap******\n%s\n", buf);

	pos = show_dv_cap(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******dv_cap******\n%s\n", buf);

	pos = hdr_cap_show(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******hdr_cap******\n%s\n", buf);

	pos = show_sink_type(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******sink_type******\n%s\n", buf);

	pos = show_aud_cap(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******aud_cap******\n%s\n", buf);

	pos = show_aud_ch(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******aud_ch******\n%s\n", buf);

	pos = show_rawedid(dev, attr, buf);
	buf[pos] = '\0';
	pr_info("******rawedid******\n%s\n", buf);

	memset(buf, 0, PAGE_SIZE);
	return 0;
}

void print_hsty_drm_config_data(void)
{
	unsigned int hdr_transfer_feature;
	unsigned int hdr_color_feature;
	struct master_display_info_s *drmcfg;
	unsigned int colormetry;
	unsigned int hcnt, vcnt;
	unsigned int arr_cnt, pr_loc;
	unsigned int print_num;

	pr_loc = hsty_drm_config_loc - 1;
	if (hsty_drm_config_num > 8)
		print_num = 8;
	else
		print_num = hsty_drm_config_num;
	pr_info("******drm_config_data have trans %d times******\n",
		hsty_drm_config_num);
	for (arr_cnt = 0; arr_cnt < print_num; arr_cnt++) {
		pr_info("***hsty_drm_config_data[%u]***\n", arr_cnt);
		drmcfg = &hsty_drm_config_data[pr_loc];
		hdr_transfer_feature = (drmcfg->features >> 8) & 0xff;
		hdr_color_feature = (drmcfg->features >> 16) & 0xff;
		colormetry = (drmcfg->features >> 30) & 0x1;
		pr_info("tf=%u, cf=%u, colormetry=%u\n",
			hdr_transfer_feature, hdr_color_feature,
			colormetry);

		pr_info("primaries:\n");
		for (vcnt = 0; vcnt < 3; vcnt++) {
			for (hcnt = 0; hcnt < 2; hcnt++)
				pr_info("%u, ", drmcfg->primaries[vcnt][hcnt]);
			pr_info("\n");
		}

		pr_info("white_point: ");
		for (hcnt = 0; hcnt < 2; hcnt++)
			pr_info("%u, ", drmcfg->white_point[hcnt]);
		pr_info("\n");

		pr_info("luminance: ");
		for (hcnt = 0; hcnt < 2; hcnt++)
			pr_info("%u, ", drmcfg->luminance[hcnt]);
		pr_info("\n");

		pr_info("max_content: %u, ", drmcfg->max_content);
		pr_info("max_frame_average: %u\n", drmcfg->max_frame_average);

		pr_loc = pr_loc > 0 ? pr_loc - 1 : 7;
	}
}

void print_hsty_vsif_config_data(void)
{
	struct dv_vsif_para *data;
	unsigned int arr_cnt, pr_loc;
	unsigned int print_num;

	pr_loc = hsty_vsif_config_loc - 1;
	if (hsty_vsif_config_num > 8)
		print_num = 8;
	else
		print_num = hsty_vsif_config_num;
	pr_info("******vsif_config_data have trans %d times******\n",
		hsty_vsif_config_num);
	for (arr_cnt = 0; arr_cnt < print_num; arr_cnt++) {
		pr_info("***hsty_vsif_config_data[%u]***\n", arr_cnt);
		data = &hsty_vsif_config_data[pr_loc].data;
		pr_info("***vsif_config_data***\n");
		pr_info("type: %u, tunnel: %u, sigsdr: %u\n",
			hsty_vsif_config_data[pr_loc].type,
			hsty_vsif_config_data[pr_loc].tunnel_mode,
			hsty_vsif_config_data[pr_loc].signal_sdr);
		pr_info("dv_vsif_para:\n");
		pr_info("ver: %u len: %u\n",
			data->ver, data->length);
		pr_info("ll: %u dvsig: %u\n",
			data->vers.ver2.low_latency,
			data->vers.ver2.dobly_vision_signal);
		pr_info("bcMD: %u axMD: %u\n",
			data->vers.ver2.backlt_ctrl_MD_present,
			data->vers.ver2.auxiliary_MD_present);
		pr_info("PQhi: %u PQlow: %u\n",
			data->vers.ver2.eff_tmax_PQ_hi,
			data->vers.ver2.eff_tmax_PQ_low);
		pr_info("axrm: %u, axrv: %u, ",
			data->vers.ver2.auxiliary_runmode,
			data->vers.ver2.auxiliary_runversion);
		pr_info("axdbg: %u\n",
			data->vers.ver2.auxiliary_debug0);
		pr_loc = pr_loc > 0 ? pr_loc - 1 : 7;
	}
}

void print_hsty_hdr10p_config_data(void)
{
	struct hdr10plus_para *data;
	unsigned int arr_cnt, pr_loc;
	unsigned int hcnt, vcnt;
	unsigned char *tmp;
	unsigned int print_num;

	pr_loc = hsty_hdr10p_config_loc - 1;
	if (hsty_hdr10p_config_num > 8)
		print_num = 8;
	else
		print_num = hsty_hdr10p_config_num;
	pr_info("******hdr10p_config_data have trans %d times******\n",
		hsty_hdr10p_config_num);
	for (arr_cnt = 0; arr_cnt < print_num; arr_cnt++) {
		pr_info("***hsty_hdr10p_config_data[%u]***\n", arr_cnt);
		data = &hsty_hdr10p_config_data[pr_loc];
		pr_info("appver: %u, tlum: %u, avgrgb: %u\n",
			data->application_version,
			data->targeted_max_lum,
			data->average_maxrgb);
		tmp = data->distribution_values;
		pr_info("distribution_values:\n");
		for (vcnt = 0; vcnt < 3; vcnt++) {
			for (hcnt = 0; hcnt < 3; hcnt++)
				pr_info("%u, ", tmp[vcnt * 3 + hcnt]);
			pr_info("\n");
		}
		pr_info("nbca: %u, knpx: %u, knpy: %u\n",
			data->num_bezier_curve_anchors,
			data->knee_point_x,
			data->knee_point_y);
		tmp = data->bezier_curve_anchors;
		pr_info("bezier_curve_anchors:\n");
		for (vcnt = 0; vcnt < 3; vcnt++) {
			for (hcnt = 0; hcnt < 3; hcnt++)
				pr_info("%u, ", tmp[vcnt * 3 + hcnt]);
			pr_info("\n");
		}
		pr_info("gof: %u, ndf: %u\n",
			data->graphics_overlay_flag,
			data->no_delay_flag);
		pr_loc = pr_loc > 0 ? pr_loc - 1 : 7;
	}
}

void print_hsty_hdmiaud_config_data(void)
{
	struct hdmitx_audpara *data;
	unsigned int arr_cnt, pr_loc;
	unsigned int print_num;

	pr_loc = hsty_hdmiaud_config_loc - 1;
	if (hsty_hdmiaud_config_num > 8)
		print_num = 8;
	else
		print_num = hsty_hdmiaud_config_num;
	pr_info("******hdmitx_audpara have trans %d times******\n",
		hsty_hdmiaud_config_num);
	for (arr_cnt = 0; arr_cnt < print_num; arr_cnt++) {
		pr_info("***hsty_hdmiaud_config_data[%u]***\n", arr_cnt);
		data = &hsty_hdmiaud_config_data[pr_loc];
		pr_info("type: %u, chnum: %u, samrate: %u, samsize: %u\n",
			data->type,	data->channel_num,
			data->sample_rate, data->sample_size);
		pr_loc = pr_loc > 0 ? pr_loc - 1 : 7;
	}
}
#undef pr_fmt
#define pr_fmt(fmt) "hdmitx: " fmt

static ssize_t show_hdmi_hsty_config(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	print_hsty_drm_config_data();
	print_hsty_vsif_config_data();
	print_hsty_hdr10p_config_data();
	print_hsty_hdmiaud_config_data();
	memset(buf, 0, PAGE_SIZE);
	return 0;
}

static DEVICE_ATTR(disp_mode, 0664, show_disp_mode, store_disp_mode);
static DEVICE_ATTR(attr, 0664, show_attr, store_attr);
static DEVICE_ATTR(aud_mode, 0644, show_aud_mode, store_aud_mode);
static DEVICE_ATTR(vid_mute, 0644, show_vid_mute, store_vid_mute);
static DEVICE_ATTR(vid_mute_kodi, 0644, show_vid_mute_kodi, store_vid_mute_kodi);
static DEVICE_ATTR(edid, 0644, show_edid, store_edid);
static DEVICE_ATTR(rawedid, 0444, show_rawedid, NULL);
static DEVICE_ATTR(sink_type, 0444, show_sink_type, NULL);
static DEVICE_ATTR(edid_parsing, 0444, show_edid_parsing, NULL);
static DEVICE_ATTR(config, 0664, show_config, store_config);
static DEVICE_ATTR(debug, 0200, NULL, store_debug);
static DEVICE_ATTR(disp_cap, 0444, show_disp_cap, NULL);
static DEVICE_ATTR(preferred_mode, 0444, show_preferred_mode, NULL);
static DEVICE_ATTR(cea_cap, 0444, show_cea_cap, NULL);
static DEVICE_ATTR(vesa_cap, 0444, show_vesa_cap, NULL);
static DEVICE_ATTR(aud_cap, 0444, show_aud_cap, NULL);
static DEVICE_ATTR(hdmi_hdr_status, 0444, show_hdmi_hdr_status, NULL);
static DEVICE_ATTR(hdr_cap, 0444, hdr_cap_show, NULL);
static DEVICE_ATTR(hdr_cap2, 0444, hdr_cap2_show, NULL);
static DEVICE_ATTR(dv_cap, 0444, show_dv_cap, NULL);
static DEVICE_ATTR(dv_cap2, 0444, show_dv_cap2, NULL);
static DEVICE_ATTR(dc_cap, 0444, show_dc_cap, NULL);
static DEVICE_ATTR(valid_mode, 0664, show_valid_mode, store_valid_mode);
static DEVICE_ATTR(allm_cap, 0444, show_allm_cap, NULL);
static DEVICE_ATTR(allm_mode, 0664, show_allm_mode, store_allm_mode);
static DEVICE_ATTR(allfmt_names, 0444, show_allfmt_names, NULL);
static DEVICE_ATTR(contenttype_cap, 0444, show_contenttype_cap, NULL);
static DEVICE_ATTR(contenttype_mode, 0664,
	show_contenttype_mode, store_contenttype_mode);
static DEVICE_ATTR(aud_ch, 0664, show_aud_ch, store_aud_ch);
static DEVICE_ATTR(avmute, 0664, show_avmute, store_avmute);
static DEVICE_ATTR(swap, 0644, show_swap, store_swap);
static DEVICE_ATTR(vic, 0664, show_vic, store_vic);
static DEVICE_ATTR(phy, 0664, show_phy, store_phy);
static DEVICE_ATTR(sspll, 0664, show_sspll, store_sspll);
static DEVICE_ATTR(frac_rate_policy, 0664, show_frac_rate, store_frac_rate);
static DEVICE_ATTR(rxsense_policy, 0644, show_rxsense_policy,
	store_rxsense_policy);
static DEVICE_ATTR(cedst_policy, 0664, show_cedst_policy, store_cedst_policy);
static DEVICE_ATTR(cedst_count, 0444, show_cedst_count, NULL);
static DEVICE_ATTR(phy_idx, 0664, show_phy_idx, store_phy_idx);
static DEVICE_ATTR(phy_eval, 0444, show_phy_eval, NULL);
static DEVICE_ATTR(hdcp_clkdis, 0664, show_hdcp_clkdis, store_hdcp_clkdis);
static DEVICE_ATTR(hdcp_pwr, 0664, show_hdcp_pwr, store_hdcp_pwr);
static DEVICE_ATTR(hdcp_byp, 0200, NULL, store_hdcp_byp);
static DEVICE_ATTR(hdcp_mode, 0664, show_hdcp_mode, store_hdcp_mode);
static DEVICE_ATTR(hdcp_type_policy, 0444, show_hdcp_type_policy,
		   store_hdcp_type_policy);
static DEVICE_ATTR(hdcp_lstore, 0664, show_hdcp_lstore, store_hdcp_lstore);
static DEVICE_ATTR(hdcp_rptxlstore, 0664, show_hdcp_rptxlstore,
	store_hdcp_rptxlstore);
static DEVICE_ATTR(hdcp_repeater, 0644, show_hdcp_repeater,
	store_hdcp_repeater);
static DEVICE_ATTR(hdcp_topo_info, 0644, show_hdcp_topo_info,
	store_hdcp_topo_info);
static DEVICE_ATTR(hdcp22_type, 0644, show_hdcp22_type, store_hdcp22_type);
static DEVICE_ATTR(hdcp_stickmode, 0664, show_hdcp_stickmode,
	store_hdcp_stickmode);
static DEVICE_ATTR(hdcp_stickstep, 0664, show_hdcp_stickstep,
	store_hdcp_stickstep);
static DEVICE_ATTR(hdmi_repeater_tx, 0444, show_repeater_tx, NULL);
static DEVICE_ATTR(hdcp22_base, 0444, show_hdcp22_base, NULL);
static DEVICE_ATTR(div40, 0664, show_div40, store_div40);
static DEVICE_ATTR(hdcp_ctrl, 0664, show_hdcp_ctrl, store_hdcp_ctrl);
static DEVICE_ATTR(disp_cap_3d, 0444, show_disp_cap_3d, NULL);
static DEVICE_ATTR(hdcp_ksv_info, 0444, show_hdcp_ksv_info, NULL);
static DEVICE_ATTR(hdcp_ver, 0444, show_hdcp_ver, NULL);
static DEVICE_ATTR(hpd_state, 0444, show_hpd_state, NULL);
static DEVICE_ATTR(rxsense_state, 0444, show_rxsense_state, NULL);
static DEVICE_ATTR(drm_mode_setting, 0444, show_mode_setting, NULL);
static DEVICE_ATTR(hdmi_used, 0444, show_hdmi_used, NULL);
static DEVICE_ATTR(rhpd_state, 0444, show_rhpd_state, NULL);
static DEVICE_ATTR(max_exceed, 0444, show_max_exceed_state, NULL);
static DEVICE_ATTR(fake_plug, 0664, show_fake_plug, store_fake_plug);
static DEVICE_ATTR(hdmi_init, 0444, show_hdmi_init, NULL);
static DEVICE_ATTR(ready, 0664, show_ready, store_ready);
static DEVICE_ATTR(support_3d, 0444, show_support_3d, NULL);
static DEVICE_ATTR(stereo_mode, 0444, show_stereo_mode, NULL);
static DEVICE_ATTR(hdmi_config_info, 0444, show_hdmi_config, NULL);
static DEVICE_ATTR(hdmi_rx_info, 0444, show_hdmirx_info, NULL);
static DEVICE_ATTR(hdmi_hsty_config_info, 0444, show_hdmi_hsty_config, NULL);
static DEVICE_ATTR(sysctrl_enable, 0664,
	show_sysctrl_enable, store_sysctrl_enable);
static DEVICE_ATTR(hdr_mute_frame, 0664,
		   hdr_mute_frame_show, hdr_mute_frame_store);

static ssize_t native_hdr_mute_bypass_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 READ_ONCE(hdmitx_device.hdr_bypass.enabled));
}

static ssize_t native_hdr_mute_bypass_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned long flags;
	unsigned int value;
	bool was;

	if (kstrtouint(buf, 10, &value) || value > 1)
		return -EINVAL;
	spin_lock_irqsave(&hdmitx_device.edid_spinlock, flags);
	was = hdmitx_device.hdr_bypass.enabled;
	hdmitx_device.hdr_bypass.enabled = value;
	/* off: a later re-enable must see a fresh SDR endpoint again */
	if (was && !value)
		hdmitx_hdr_forget(&hdmitx_device);
	spin_unlock_irqrestore(&hdmitx_device.edid_spinlock, flags);
	if (was && !value)
		hdmitx_hdr_prearm_abort(&hdmitx_device);
	return count;
}

static DEVICE_ATTR(native_hdr_mute_bypass, 0644,
		   native_hdr_mute_bypass_show, native_hdr_mute_bypass_store);

static ssize_t hdr_prearm_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	unsigned long flags;
	unsigned int state, result, settle;

	spin_lock_irqsave(&hdmitx_device.edid_spinlock, flags);
	state = hdr_prearm_state;
	result = hdr_prearm_result;
	settle = hdr_prearm_settle_ms;
	spin_unlock_irqrestore(&hdmitx_device.edid_spinlock, flags);
	return scnprintf(buf, PAGE_SIZE, "state=%u result=%u settle_ms=%u\n",
			 state, result, settle);
}

/* write 1: pre-arm HDR10 (hold = hdr_mute_frame frames); 0: cancel */
static ssize_t hdr_prearm_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned int value;
	bool accepted = false;

	if (kstrtouint(buf, 10, &value) || value > 1)
		return -EINVAL;
	if (!value) {
		hdmitx_set_drm_pkt_req(NULL, HDMITX_HDR_ORIGIN_UNKNOWN,
				       HDMITX_DRM_REQ_PREARM_CANCEL, NULL);
		return count;
	}
	hdmitx_set_drm_pkt_req(NULL, HDMITX_HDR_ORIGIN_UNKNOWN,
			       HDMITX_DRM_REQ_PREARM, &accepted);
	return accepted ? count : -EAGAIN;
}

static DEVICE_ATTR(hdr_prearm, 0644, hdr_prearm_show, hdr_prearm_store);

static ssize_t seamless_mode_refresh_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(seamless_mode_refresh));
}

/* 1: an attr "now" with an unchanged transport refreshes packets only */
static ssize_t seamless_mode_refresh_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	bool value;

	if (kstrtobool(buf, &value))
		return -EINVAL;
	mutex_lock(&setclk_mutex);
	WRITE_ONCE(seamless_mode_refresh, value);
	mutex_unlock(&setclk_mutex);
	return count;
}

static DEVICE_ATTR(seamless_mode_refresh, 0644,
		   seamless_mode_refresh_show, seamless_mode_refresh_store);

static ssize_t seamless_mode_refresh_state_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	ssize_t n;

	mutex_lock(&setclk_mutex);
	n = scnprintf(buf, PAGE_SIZE,
		      "last_mismatch=0x%x refreshes=%u modesets=%u valid=%d\n",
		      same_mode_last, same_mode_refreshes, same_mode_modesets,
		      hdmitx_same_mode.valid);
	mutex_unlock(&setclk_mutex);
	return n;
}

static DEVICE_ATTR(seamless_mode_refresh_state, 0444,
		   seamless_mode_refresh_state_show, NULL);

static ssize_t native_hdr_mute_bypass_state_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct hdmitx_hdr_bypass *b = &hdmitx_device.hdr_bypass;
	unsigned long flags;
	ssize_t n;

	spin_lock_irqsave(&hdmitx_device.edid_spinlock, flags);
	n = scnprintf(buf, PAGE_SIZE,
		      "last_entry=0x%x transport=0x%x endpoint=%u outstanding=%u legacy=%d owed=%d hdr_mode=%u/%u dirty_pkts=0x%x sticky=%d permanent=%d bt2020_exits=%u\n",
		      hdr_native_last_entry,
		      hdmitx_hdr_transport_mismatch(&hdmitx_device),
		      b->endpoint, b->outstanding, b->legacy_demand, b->owed,
		      hdmitx_device.hdmi_last_hdr_mode,
		      hdmitx_device.hdmi_current_hdr_mode,
		      READ_ONCE(hdmitx_hdr_dirty_pkts),
		      READ_ONCE(hdmitx_hdr_sticky_untrusted),
		      READ_ONCE(hdmitx_hdr_sticky_permanent),
		      hdr_bt2020_exits);
	spin_unlock_irqrestore(&hdmitx_device.edid_spinlock, flags);
	return n;
}

static DEVICE_ATTR(native_hdr_mute_bypass_state, 0444,
		   native_hdr_mute_bypass_state_show, NULL);

static struct vinfo_s *hdmitx_get_current_vinfo(void)
{
	return hdmitx_device.vinfo;
}

static int hdmitx_set_current_vmode(enum vmode_e mode)
{
	struct vinfo_s *vinfo;

	hdmitx_hdr_transport_changed(&hdmitx_device);
	pr_info("%s[%d]\n", __func__, __LINE__);
	/* get current vinfo and refesh */
	vinfo = hdmitx_get_current_vinfo();
	if ((vinfo != NULL) && (vinfo->name != NULL))
		recalc_vinfo_sync_duration(vinfo,
			hdmitx_device.frac_rate_policy);

	if (!(mode & VMODE_INIT_BIT_MASK) && get_hpd_state())
		set_disp_mode_auto();
	else {
		pr_info("alread display in uboot\n");
		hdmitx_read_current_para(&hdmitx_device,
			!hdmitx_native_dv_tunnel(&hdmitx_device));
		edidinfo_attach_to_vinfo(&hdmitx_device);
	}
	return 0;
}

static enum vmode_e hdmitx_validate_vmode(char *mode, unsigned int frac)
{
	struct vinfo_s *info = NULL;
	static struct vinfo_s info_3dfp = {};
	struct hdmitx_dev *hdev = &hdmitx_device;
	enum hdmi_vic vic = hdmitx_edid_vic_tab_map_vic(mode);

	// force 4k50/60Hz to 420 unless manually set
	if (strstr(hdev->fmt_attr, "rgb") == NULL &&
	    strstr(hdev->fmt_attr, "420") == NULL &&
	    strstr(hdev->fmt_attr, "422") == NULL &&
	    strstr(hdev->fmt_attr, "444") == NULL) {
		switch (hdev->hdmi_current_eotf_type) {
			case EOTF_T_DOLBYVISION:
			case EOTF_T_LL_MODE:
			case EOTF_T_DV_AHEAD:
				break;
			default:
				switch (vic) {
					case HDMI_3840x2160p50_16x9:
					case HDMI_3840x2160p60_16x9:
					case HDMI_4096x2160p50_256x135:
					case HDMI_4096x2160p60_256x135:
					case HDMI_3840x2160p50_64x27:
					case HDMI_3840x2160p60_64x27:
						if (!strstr(mode, "420"))
							strncat(mode, "420", 3);
						break;
					default:
						break;
				}
				break;
		}
	}

	info = hdmi_get_valid_vinfo(mode);

	if (info) {
		/* //remove frac support for vout api
		 *if (frac)
		 *	hdmitx_device.frac_rate_policy = 1;
		 *else
		 *	hdmitx_device.frac_rate_policy = 0;
		 */

		hdmitx_device.vinfo = info;
		hdmitx_device.vinfo->info_3d = NON_3D;
		if (hdmitx_device.flag_3dfp) {
			// use temporary memory place to leave origin untouched
			struct hdmi_format_para *para = hdmi_get_fmt_paras(vic);
			memcpy(&info_3dfp, info, sizeof(struct vinfo_s));
			info_3dfp.height =
				info_3dfp.height * 2 + para->timing.v_blank;
			info_3dfp.field_height =
				info_3dfp.field_height * 2 + para->timing.v_blank;
			info_3dfp.vtotal *= 2;
			hdmitx_device.vinfo = &info_3dfp;
			hdmitx_device.vinfo->info_3d = FP_3D;
		}

		if (hdmitx_device.flag_3dtb)
			hdmitx_device.vinfo->info_3d = TB_3D;

		if (hdmitx_device.flag_3dss)
			hdmitx_device.vinfo->info_3d = SS_3D;

		hdmitx_device.vinfo->vout_device = &hdmitx_vdev;
		return VMODE_HDMI;
	}
	return VMODE_MAX;
}

static int hdmitx_vmode_is_supported(enum vmode_e mode)
{
	if ((mode & VMODE_MODE_BIT_MASK) == VMODE_HDMI)
		return true;
	else
		return false;
}

static int hdmitx_module_disable(enum vmode_e cur_vmod)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	hdev->hwop.cntlconfig(hdev, CONF_CLR_AVI_PACKET, 0);
	hdev->hwop.cntlconfig(hdev, CONF_CLR_VSDB_PACKET, 0);
	hdev->hwop.cntlmisc(hdev, MISC_TMDS_PHY_OP, TMDS_PHY_DISABLE);
	hdmitx_disable_clk(hdev);
	hdev->para = hdmi_get_fmt_name("invalid", hdev->fmt_attr);
	hdmitx_validate_vmode("null", 0);
	if (hdev->cedst_policy)
		cancel_delayed_work(&hdev->work_cedst);
	if (hdev->rxsense_policy)
		queue_delayed_work(hdmitx_device.rxsense_wq,
			&hdmitx_device.work_rxsense, 0);

	return 0;
}

static int hdmitx_vout_state;
static int hdmitx_vout_set_state(int index)
{
	hdmitx_vout_state |= (1 << index);
	return 0;
}

static int hdmitx_vout_clr_state(int index)
{
	hdmitx_vout_state &= ~(1 << index);
	return 0;
}

static int hdmitx_vout_get_state(void)
{
	return hdmitx_vout_state;
}

static int hdmitx_vout_get_disp_cap(char *buf)
{
	return show_disp_cap(NULL, NULL, buf);
}

static void hdmitx_set_bist(unsigned int num)
{
	if (hdmitx_device.hwop.debug_bist)
		hdmitx_device.hwop.debug_bist(&hdmitx_device, num);
}

/* if cs/cd/frac_rate is changed, then return 0 */
static int hdmitx_check_same_vmodeattr(char *name)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	if ((memcmp(hdev->backup_fmt_attr, hdev->fmt_attr, 16) == 0) &&
	    (hdev->backup_frac_rate_policy == hdev->frac_rate_policy) &&
	    (hdev->backup_phy_idx == hdev->phy_idx))
		return 1;
	return 0;
}

static struct vout_server_s hdmitx_vout_server = {
	.name = "hdmitx_vout_server",
	.op = {
		.get_vinfo = hdmitx_get_current_vinfo,
		.set_vmode = hdmitx_set_current_vmode,
		.validate_vmode = hdmitx_validate_vmode,
		.vmode_is_supported = hdmitx_vmode_is_supported,
		.check_same_vmodeattr = hdmitx_check_same_vmodeattr,
		.disable = hdmitx_module_disable,
		.set_state = hdmitx_vout_set_state,
		.clr_state = hdmitx_vout_clr_state,
		.get_state = hdmitx_vout_get_state,
		.get_disp_cap = hdmitx_vout_get_disp_cap,
		.set_vframe_rate_hint = NULL,
		.get_vframe_rate_hint = NULL,
		.set_bist = hdmitx_set_bist,
#ifdef CONFIG_PM
		.vout_suspend = NULL,
		.vout_resume = NULL,
#endif
	},
};

#ifdef CONFIG_AMLOGIC_VOUT2_SERVE
static struct vout_server_s hdmitx_vout2_server = {
	.name = "hdmitx_vout2_server",
	.op = {
		.get_vinfo = hdmitx_get_current_vinfo,
		.set_vmode = hdmitx_set_current_vmode,
		.validate_vmode = hdmitx_validate_vmode,
		.vmode_is_supported = hdmitx_vmode_is_supported,
		.disable = hdmitx_module_disable,
		.set_state = hdmitx_vout_set_state,
		.clr_state = hdmitx_vout_clr_state,
		.get_state = hdmitx_vout_get_state,
		.get_disp_cap = hdmitx_vout_get_disp_cap,
		.set_vframe_rate_hint = NULL,
		.get_vframe_rate_hint = NULL,
		.set_bist = hdmitx_set_bist,
#ifdef CONFIG_PM
		.vout_suspend = NULL,
		.vout_resume = NULL,
#endif
	},
};
#endif


#include <linux/soundcard.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/initval.h>
#include <sound/control.h>

static struct rate_map_fs map_fs[] = {
	{0,	  FS_REFER_TO_STREAM},
	{32000,  FS_32K},
	{44100,  FS_44K1},
	{48000,  FS_48K},
	{88200,  FS_88K2},
	{96000,  FS_96K},
	{176400, FS_176K4},
	{192000, FS_192K},
};

static enum hdmi_audio_fs aud_samp_rate_map(unsigned int rate)
{
	int i = 0;

	for (i = 0; i < ARRAY_SIZE(map_fs); i++) {
		if (map_fs[i].rate == rate)
			return map_fs[i].fs;
	}
	pr_info(AUD "get FS_MAX\n");
	return FS_MAX;
}

static unsigned char *aud_type_string[] = {
	"CT_REFER_TO_STREAM",
	"CT_PCM",
	"CT_AC_3",
	"CT_MPEG1",
	"CT_MP3",
	"CT_MPEG2",
	"CT_AAC",
	"CT_DTS",
	"CT_ATRAC",
	"CT_ONE_BIT_AUDIO",
	"CT_DOLBY_D",
	"CT_DTS_HD",
	"CT_MAT",
	"CT_DST",
	"CT_WMA",
	"CT_DTS_HD_MA",
	"CT_MAX",
};

static struct size_map aud_size_map_ss[] = {
	{0,	 SS_REFER_TO_STREAM},
	{16,	SS_16BITS},
	{20,	SS_20BITS},
	{24,	SS_24BITS},
	{32,	SS_MAX},
};

static enum hdmi_audio_sampsize aud_size_map(unsigned int bits)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(aud_size_map_ss); i++) {
		if (bits == aud_size_map_ss[i].sample_bits)
			return aud_size_map_ss[i].ss;
	}
	pr_info(AUD "get SS_MAX\n");
	return SS_MAX;
}

static int hdmitx_notify_callback_a(struct notifier_block *block,
	unsigned long cmd, void *para);
static struct notifier_block hdmitx_notifier_nb_a = {
	.notifier_call	= hdmitx_notify_callback_a,
};
static int hdmitx_notify_callback_a(struct notifier_block *block,
	unsigned long cmd, void *para)
{
	int i, audio_check = 0;
	struct hdmitx_dev *hdev = &hdmitx_device;
	struct rx_cap *prxcap = &hdev->rxcap;
	struct aud_para *aud_param = (struct aud_para *)para;
	struct hdmitx_audpara *audio_param = &hdev->cur_audio_param;
	enum hdmi_audio_fs n_rate = aud_samp_rate_map(aud_param->rate);
	enum hdmi_audio_sampsize n_size = aud_size_map(aud_param->size);

	hdev->audio_param_update_flag = 0;
	hdev->audio_notify_flag = 0;

	if (audio_param->sample_rate != n_rate) {
		audio_param->sample_rate = n_rate;
		hdev->audio_param_update_flag = 1;
	}

	if (audio_param->type != cmd) {
		audio_param->type = cmd;
		pr_info(AUD "aout notify format %s\n",
			aud_type_string[audio_param->type & 0xff]);
		hdev->audio_param_update_flag = 1;
	}

	if (audio_param->sample_size != n_size) {
		audio_param->sample_size = n_size;
		hdev->audio_param_update_flag = 1;
	}

	if (audio_param->channel_num !=
		(aud_param->chs - 1)) {
		int ch_num = aud_param->chs;
		int ch_msk = (1 << (ch_num / 2)) - 1;

		pr_info(AUD "aout notify channel num: %d\n", ch_num);
		audio_param->channel_num = ch_num - 1;
		/*
		 * aud_output_ch != 0 forces tx_aud_src = 1 (I2S 8ch-in / 2ch-out
		 * mode). That's only meaningful for I2S-to-HDMI paths with real
		 * multi-channel PCM. Setting it for 2-ch stereo PCM strands the
		 * HDMI audio source on SPDIF-B and mutes sysdefault/SPDIF-A
		 * output after a TrueHD (CT_MAT, ch 8 -> CT_PCM, ch 2) teardown.
		 * For 2-ch PCM, let hdmitx_ext_set_i2s_mask() (called only by
		 * TDM drivers with i2s2hdmitx set) own aud_output_ch; otherwise
		 * leave it at 0.
		 */
		if ((cmd == CT_PCM) && ch_num > 2 && (ch_num % 2 == 0))
			hdev->aud_output_ch = ((ch_num << 4) & 0xf0) | (ch_msk & 0xf);
		else if (cmd != CT_PCM)
			hdev->aud_output_ch = 0;
		hdev->audio_param_update_flag = 1;
	}

	/*
	 * Carry the optional precise channel allocation (4.0/5.0 etc.) through.
	 * A change here alone must re-apply the audio params, otherwise a
	 * same-channel-count layout switch (e.g. 3.1 -> 4.0) would keep a stale
	 * CA. layout_valid stays false unless the DAI vouched for it, so default
	 * builds never enter this branch.
	 */
	if (audio_param->layout != aud_param->layout ||
		audio_param->layout_valid != aud_param->layout_valid) {
		audio_param->layout = aud_param->layout;
		audio_param->layout_valid = aud_param->layout_valid;
		hdev->audio_param_update_flag = 1;
	}
	if (hdev->tx_aud_cfg == 2) {
		pr_info(AUD "auto mode\n");
		/* Detect whether Rx is support current audio format */
		for (i = 0; i < prxcap->AUD_count; i++) {
			if (prxcap->RxAudioCap[i].audio_format_code == cmd)
				audio_check = 1;
		}
		/* sink don't support current audio mode */
		if (!audio_check && cmd != CT_PCM) {
			pr_info("Sink not support this audio format %lu\n",
				cmd);
			hdev->hwop.cntlconfig(hdev, CONF_AUDIO_MUTE_OP,
					      AUDIO_MUTE);
			hdev->audio_param_update_flag = 0;
		}
	}
	if (hdev->audio_param_update_flag == 0)
		;
	else
		hdev->audio_notify_flag = 1;


	if ((!(hdev->hdmi_audio_off_flag)) &&
		(hdev->audio_param_update_flag)) {
		/* plug-in & update audio param */
		if (hdev->hpd_state == 1) {
			hdmitx_set_audio(hdev,
				&(hdev->cur_audio_param));
		if ((hdev->audio_notify_flag == 1) ||
			(hdev->audio_step == 1)) {
			hdev->audio_notify_flag = 0;
			hdev->audio_step = 0;
		}
		hdev->audio_param_update_flag = 0;
		pr_info(AUD "set audio param\n");
	}
	}
	if (aud_param->fifo_rst)
		hdev->hwop.cntlmisc(hdev, MISC_AUDIO_RESET, 1);

	return 0;
}

static void hdmitx_get_edid(struct hdmitx_dev *hdev)
{
	unsigned long flags = 0;

	mutex_lock(&getedid_mutex);
	/* TODO hdmitx_edid_ram_buffer_clear(hdev); */
	hdev->hwop.cntlddc(hdev, DDC_RESET_EDID, 0);
	hdev->hwop.cntlddc(hdev, DDC_PIN_MUX_OP, PIN_MUX);
	/* start reading edid frist time */
	hdev->hwop.cntlddc(hdev, DDC_EDID_READ_DATA, 0);
	hdev->hwop.cntlddc(hdev, DDC_EDID_GET_DATA, 0);
	if (hdmitx_check_edid_all_zeros(hdev->EDID_buf)) {
		hdev->hwop.cntlddc(hdev, DDC_GLITCH_FILTER_RESET, 0);
		hdev->hwop.cntlddc(hdev, DDC_EDID_READ_DATA, 0);
		hdev->hwop.cntlddc(hdev, DDC_EDID_GET_DATA, 0);
	}
	/* If EDID is not correct at first time, then retry */
	if (!check_dvi_hdmi_edid_valid(hdev->EDID_buf)) {
		msleep(100);
		/* start reading edid second time */
		hdev->hwop.cntlddc(hdev, DDC_EDID_READ_DATA, 0);
		hdev->hwop.cntlddc(hdev, DDC_EDID_GET_DATA, 1);
		if (hdmitx_check_edid_all_zeros(hdev->EDID_buf1)) {
			hdev->hwop.cntlddc(hdev, DDC_GLITCH_FILTER_RESET, 0);
			hdev->hwop.cntlddc(hdev, DDC_EDID_READ_DATA, 0);
			hdev->hwop.cntlddc(hdev, DDC_EDID_GET_DATA, 1);
		}
	}
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	hdmitx_edid_clear(hdev);
	hdmitx_edid_parse(hdev);
	if (hdev->hdr_priority == 1) { /* clear dv_info */
		struct dv_info *dv = &hdev->rxcap.dv_info;

		memset(dv, 0, sizeof(struct dv_info));
		pr_info("clear dv_info\n");
	}
	if (hdev->hdr_priority == 2) { /* clear dv_info/hdr_info */
		struct dv_info *dv = &hdev->rxcap.dv_info;
		struct hdr_info *hdr = &hdev->rxcap.hdr_info;

		memset(dv, 0, sizeof(struct dv_info));
		memset(hdr, 0, sizeof(struct hdr_info));
		pr_info("clear dv_info/hdr_info\n");
	}
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	hdmitx_event_notify(HDMITX_PHY_ADDR_VALID, &hdev->physical_addr);
	hdmitx_edid_buf_compare_print(hdev);
	mutex_unlock(&getedid_mutex);
}

static void hdmitx_rxsense_process(struct work_struct *work)
{
	int sense;
	struct hdmitx_dev *hdev = container_of((struct delayed_work *)work,
		struct hdmitx_dev, work_rxsense);

	sense = hdev->hwop.cntlmisc(hdev, MISC_TMDS_RXSENSE, 0);
	extcon_set_state_sync(hdmitx_extcon_rxsense, EXTCON_DISP_HDMI, sense);
	hdmitx_set_uevent(HDMITX_RXSENSE_EVENT, sense);
	queue_delayed_work(hdev->rxsense_wq, &hdev->work_rxsense, HZ);
}

static void hdmitx_cedst_process(struct work_struct *work)
{
	int ced;
	struct hdmitx_dev *hdev = container_of((struct delayed_work *)work,
		struct hdmitx_dev, work_cedst);

	ced = hdev->hwop.cntlmisc(hdev, MISC_TMDS_CEDST, 0);
	/* firstly send as 0, then real ced, A trigger signal */
	extcon_set_state_sync(hdmitx_extcon_cedst, EXTCON_DISP_HDMI, 0);
	extcon_set_state_sync(hdmitx_extcon_cedst, EXTCON_DISP_HDMI, ced);
	hdmitx_set_uevent(HDMITX_CEDST_EVENT, 0);
	hdmitx_set_uevent(HDMITX_CEDST_EVENT, ced);
	queue_delayed_work(hdev->cedst_wq, &hdev->work_cedst, HZ);
}

bool is_tv_changed(void)
{
	bool ret = false;

	if (memcmp(hdmichecksum, hdmitx_device.rxcap.chksum, 10) &&
		memcmp(emptychecksum, hdmitx_device.rxcap.chksum, 10) &&
		memcmp(invalidchecksum, hdmichecksum, 10)) {
		ret = true;
		pr_info("hdmi crc is diff between uboot and kernel\n");
	}

	return ret;
}

static void hdmitx_hpd_plugin_handler(struct work_struct *work)
{
	char bksv_buf[5];
	unsigned long flags;
	struct vinfo_s *info = NULL;
	struct hdmitx_dev *hdev = container_of((struct delayed_work *)work,
		struct hdmitx_dev, work_hpd_plugin);

	hdev->already_used = 1;
	if (!(hdev->hdmitx_event & (HDMI_TX_HPD_PLUGIN)))
		return;
	if (hdev->rxsense_policy) {
		cancel_delayed_work(&hdev->work_rxsense);
		queue_delayed_work(hdev->rxsense_wq, &hdev->work_rxsense, 0);
	}
	mutex_lock(&setclk_mutex);
	pr_info(SYS "plugin\n");
	if (hdev->chip_type >= MESON_CPU_ID_G12A)
		hdev->hwop.cntlmisc(hdev, MISC_I2C_RESET, 0);
	hdev->hdmitx_event &= ~HDMI_TX_HPD_PLUGIN;
	/* start reading E-EDID */
	if (hdev->repeater_tx)
		rx_repeat_hpd_state(1);
	hdmitx_get_edid(hdev);
	hdev->cedst_policy = hdev->cedst_en & hdev->rxcap.scdc_present;
	hdmi_physical_size_update(hdev);
	if (hdev->rxcap.ieeeoui != HDMI_IEEEOUI)
		hdev->hwop.cntlconfig(hdev,
			CONF_HDMI_DVI_MODE, DVI_MODE);
	else
		hdev->hwop.cntlconfig(hdev,
			CONF_HDMI_DVI_MODE, HDMI_MODE);
	mutex_lock(&getedid_mutex);
	if (hdev->chip_type < MESON_CPU_ID_G12A)
		hdev->hwop.cntlmisc(hdev, MISC_I2C_REACTIVE, 0);
	mutex_unlock(&getedid_mutex);
	if (hdev->repeater_tx) {
		if (check_fbc_special(&hdev->EDID_buf[0])
			|| check_fbc_special(&hdev->EDID_buf1[0]))
			rx_set_repeater_support(0);
		else
			rx_set_repeater_support(1);
		hdev->hwop.cntlddc(hdev, DDC_HDCP_GET_BKSV,
			(unsigned long int)bksv_buf);
		rx_set_receive_hdcp(bksv_buf, 1, 1, 0, 0);
	}

	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (!hdmitx_dv_reconnect_allowed(hdev))
		hdev->dv_reconnect_pending = false;
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);

	hdmitx_same_mode_plugin = true;
	set_disp_mode_auto_locked();
	hdmitx_same_mode_plugin = false;
	info = hdmitx_get_current_vinfo();
	if (info && (info->mode == VMODE_HDMI))
		hdmitx_set_audio(hdev, &(hdev->cur_audio_param));

	if (plugout_mute_flg) {
		/* 1.TV not changed: just clear avmute and continue output
		 * 2.if TV changed:
		 * keep avmute (will be cleared by systemcontrol);
		 * clear pkt, packets need to be cleared, otherwise,
		 * if plugout from DV/HDR TV, and plugin to non-DV/HDR
		 * TV, packets may not be cleared. pkt sending will
		 * be callbacked later after vinfo attached.
		 */
		if (is_cur_tmds_div40(hdev, true))
			hdmitx_resend_div40(hdev);
		if (!is_tv_changed()) {
			hdev->hwop.cntlmisc(hdev, MISC_AVMUTE_OP,
					    CLR_AVMUTE);
		} else {
			/* keep avmute & clear pkt; only a full modeset clears it */
			hdmitx_same_mode.valid = false;
			hdmitx_hdr_transport_changed(hdev);
			hdmitx_set_drm_pkt(NULL);
			hdmitx_set_vsif_pkt(0, 0, NULL, true);
			hdmitx_set_hdr10plus_pkt(0, NULL);
		}
		edidinfo_attach_to_vinfo(hdev);
		plugout_mute_flg = false;
	}
	hdev->hpd_state = 1;
	hdmitx_notify_hpd(hdmitx_device.hpd_state,
			  hdmitx_device.edid_parsing ?
			  hdmitx_device.edid_ptr : NULL);
	extcon_set_state_sync(hdmitx_extcon_hdmi, EXTCON_DISP_HDMI, 1);
	hdmitx_set_uevent(HDMITX_HPD_EVENT, 1);
	/* audio uevent is used for android to
	 * register hdmi audio device, it should
	 * sync with hdmi hpd state.
	 * 1.when bootup, android will get from hpd_state
	 * 2.when hotplug or suspend/resume, sync audio
	 * uevent with hpd uevent
	 */
	extcon_set_state_sync(hdmitx_extcon_audio, EXTCON_DISP_HDMI, 1);
	hdmitx_set_uevent(HDMITX_AUDIO_EVENT, 1);
	mutex_unlock(&setclk_mutex);
	/* Should be started at end of output */
	cancel_delayed_work(&hdev->work_cedst);
	if (hdev->cedst_policy)
		queue_delayed_work(hdev->cedst_wq, &hdev->work_cedst, 0);

	// Set toogle flag for DV on plugin.
	dolby_vision_set_toggle_flag(1);
}

static void clear_rx_vinfo(struct hdmitx_dev *hdev)
{
	struct vinfo_s *info = hdmitx_get_current_vinfo();

	if (info) {
		memset(&info->hdr_info, 0, sizeof(info->hdr_info));
		memset(&info->rx_latency, 0, sizeof(info->rx_latency));
	}
}

static void hdmitx_hpd_plugout_handler(struct work_struct *work)
{
	unsigned long flags;
	struct hdmitx_dev *hdev = container_of((struct delayed_work *)work,
		struct hdmitx_dev, work_hpd_plugout);

	if (!(hdev->hdmitx_event & (HDMI_TX_HPD_PLUGOUT)))
		return;

	hdev->hdcp_mode = 0;
	hdev->hdcp_bcaps_repeater = 0;
	hdev->hwop.cntlddc(hdev, DDC_HDCP_MUX_INIT, 1);
	hdev->hwop.cntlddc(hdev, DDC_HDCP_OP, HDCP14_OFF);
	mutex_lock(&setclk_mutex);
	hdmitx_hdr_prearm_close(hdev);
	/* Remember the live context, but do not replay its packets on reconnect.
	 * Retain an outstanding repair across HPD bounce before VSIF resumes.
	 */
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	if (!hdev->hpd_lock && !xbmc_dv_non_ipt &&
	    hdev->hdmi_current_eotf_type == EOTF_T_DOLBYVISION &&
	    hdev->hdmi_current_tunnel_mode == RGB_8BIT)
		hdev->dv_reconnect_pending = true;
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	hdmitx_lldv_vsif_reset();
	if (hdev->cedst_policy)
		cancel_delayed_work(&hdev->work_cedst);
	edidinfo_detach_to_vinfo(hdev);
	pr_info(SYS "plugout\n");
	/* when plugout before systemcontrol boot, setavmute
	 * but keep output not changed, and wait for plugin
	 * NOTE: TV maybe changed(such as DV <-> non-DV)
	 */
	if (!hdev->systemcontrol_on &&
		hdmitx_uboot_already_display(hdev->chip_type)) {
		plugout_mute_flg = true;
		edidinfo_detach_to_vinfo(hdev);
		clear_rx_vinfo(hdev);
		hdev->hdmitx_event &= ~HDMI_TX_HPD_PLUGOUT;
		rx_edid_physical_addr(0, 0, 0, 0);
		hdmitx_edid_clear(hdev);
		hdmi_physical_size_update(hdev);
		hdmitx_edid_ram_buffer_clear(hdev);
		hdev->hpd_state = 0;
		hdmitx_notify_hpd(hdev->hpd_state, NULL);
		hdev->hwop.cntlmisc(hdev, MISC_AVMUTE_OP, SET_AVMUTE);
		extcon_set_state_sync(hdmitx_extcon_hdmi, EXTCON_DISP_HDMI, 0);
		hdmitx_set_uevent(HDMITX_HPD_EVENT, 0);
		extcon_set_state_sync(hdmitx_extcon_audio, EXTCON_DISP_HDMI, 0);
		hdmitx_set_uevent(HDMITX_AUDIO_EVENT, 0);
		mutex_unlock(&setclk_mutex);
		return;
	}
	/*after plugout, DV mode can't be supported*/
	hdmitx_set_drm_pkt(NULL);
	hdmitx_set_vsif_pkt(0, 0, NULL, true);
	hdmitx_set_hdr10plus_pkt(0, NULL);
	hdev->ready = 0;
	if (hdev->repeater_tx)
		rx_repeat_hpd_state(0);
	hdev->hwop.cntlconfig(hdev, CONF_CLR_AVI_PACKET, 0);
	hdev->hwop.cntlddc(hdev, DDC_HDCP_MUX_INIT, 1);
	hdev->hwop.cntlddc(hdev, DDC_HDCP_OP, HDCP14_OFF);
	hdev->hwop.cntlddc(hdev, DDC_HDCP_SET_TOPO_INFO, 0);
	hdev->hwop.cntlmisc(hdev, MISC_TMDS_PHY_OP, TMDS_PHY_DISABLE);
	hdev->hdmitx_event &= ~HDMI_TX_HPD_PLUGOUT;
	hdev->hwop.cntlmisc(hdev, MISC_ESM_RESET, 0);
	clear_rx_vinfo(hdev);
	rx_edid_physical_addr(0, 0, 0, 0);
	hdmitx_edid_clear(hdev);
	hdmi_physical_size_update(hdev);
	hdmitx_edid_ram_buffer_clear(hdev);
	hdev->hpd_state = 0;
	hdmitx_notify_hpd(hdev->hpd_state, NULL);
	extcon_set_state_sync(hdmitx_extcon_hdmi, EXTCON_DISP_HDMI, 0);
	hdmitx_set_uevent(HDMITX_HPD_EVENT, 0);
	extcon_set_state_sync(hdmitx_extcon_audio, EXTCON_DISP_HDMI, 0);
	hdmitx_set_uevent(HDMITX_AUDIO_EVENT, 0);
	mutex_unlock(&setclk_mutex);
}

static void hdmitx_internal_intr_handler(struct work_struct *work)
{
	struct hdmitx_dev *hdev = container_of((struct delayed_work *)work,
		struct hdmitx_dev, work_internal_intr);

	hdev->hwop.debugfun(hdev, "dumpintr");
}

int get_hpd_state(void)
{
	int ret;

	mutex_lock(&setclk_mutex);
	ret = hdmitx_device.hpd_state;
	mutex_unlock(&setclk_mutex);

	return ret;
}
EXPORT_SYMBOL(get_hpd_state);

/******************************
 *  hdmitx kernel task
 *******************************/
int tv_audio_support(int type, struct rx_cap *prxcap)
{
	int i, audio_check = 0;

	for (i = 0; i < prxcap->AUD_count; i++) {
		if (prxcap->RxAudioCap[i].audio_format_code == type)
			audio_check = 1;
	}
	return audio_check;
}

static bool is_cur_tmds_div40(struct hdmitx_dev *hdev, bool programmed)
{
	struct hdmi_format_para *para1 = NULL;
	struct hdmi_format_para *para2 = NULL;
	unsigned int act_clk = 0;
	unsigned int tmds_clk = 0;
	enum hdmi_color_space cs = COLORSPACE_RGB444;
	enum hdmi_color_depth cd = COLORDEPTH_24B;
	bool active = false;
	unsigned long flags;

	if (!hdev)
		return 0;

	pr_info("hdmitx: get vic %d cscd %s\n", hdev->cur_VIC, hdev->fmt_attr);

	para1 = hdmi_get_fmt_paras(hdev->cur_VIC);
	if (!para1) {
		pr_info("%s[%d]\n", __func__, __LINE__);
		return 0;
	}
	pr_info("hdmitx: mode name %s\n", para1->name);
	if (programmed && hdev->cur_VIC >= HDMITX_VIC420_OFFSET &&
	    hdev->cur_VIC < HDMITX_VIC420_FAKE_OFFSET)
		return hdev->div40;
	/* EDID and TMDS budget rules and DV tunnels can program another colour
	 * than attr. DV and HDR packet updates rewrite it under edid_spinlock.
	 */
	if (programmed) {
		spin_lock_irqsave(&hdev->edid_spinlock, flags);
		active = hdev->para->vic == hdev->cur_VIC;
		if (active) {
			tmds_clk = hdev->para->tmds_clk;
			cs = hdev->para->cs;
			cd = hdev->para->cd;
		}
		spin_unlock_irqrestore(&hdev->edid_spinlock, flags);
	}
	if (!active) {
		para2 = hdmi_tst_fmt_name(para1->name, hdev->fmt_attr);
		if (!para2) {
			pr_info("%s[%d]\n", __func__, __LINE__);
			return 0;
		}
		tmds_clk = para2->tmds_clk;
		cs = para2->cs;
		cd = para2->cd;
	}
	pr_info("hdmitx: tmds clock %d\n", tmds_clk / 1000);
	act_clk = tmds_clk / 1000;
	if (cs == COLORSPACE_YUV420)
		act_clk = act_clk / 2;
	if (cs != COLORSPACE_YUV422) {
		switch (cd) {
		case COLORDEPTH_30B:
			act_clk = act_clk * 5 / 4;
			break;
		case COLORDEPTH_36B:
			act_clk = act_clk * 3 / 2;
			break;
		case COLORDEPTH_48B:
			act_clk = act_clk * 2;
			break;
		case COLORDEPTH_24B:
		default:
			act_clk = act_clk * 1;
			break;
		}
	}
	pr_info("hdmitx: act clock: %d\n", act_clk);

	if (act_clk > 340)
		return 1;

	return 0;
}

static void hdmitx_resend_div40(struct hdmitx_dev *hdev)
{
	hdev->hwop.cntlddc(hdev, DDC_SCDC_DIV40_SCRAMB, 1);
}

static int hdmi_task_handle(void *data)
{
	struct vinfo_s *info = NULL;
	struct hdmitx_dev *hdmitx_device = (struct hdmitx_dev *)data;
	unsigned long flags;

	if (hdmitx_device->hpd_state) {
		/* need to get edid before vout probe */
		hdmitx_get_edid(hdmitx_device);
		edidinfo_attach_to_vinfo(hdmitx_device);
	}

	hdmitx_extcon_hdmi->state = hdmitx_device->hpd_state;
	hdmitx_notify_hpd(hdmitx_device->hpd_state, NULL);

	extcon_set_state_sync(hdmitx_extcon_power, EXTCON_DISP_HDMI,
			      HDMI_WAKEUP);
	hdmitx_set_uevent(HDMITX_HDCPPWR_EVENT, HDMI_WAKEUP);

	spin_lock_irqsave(&hdmitx_device->edid_spinlock, flags);
	if (!hdmitx_device->hdr_bypass.closing) {
		INIT_WORK(&hdmitx_device->work_hdr, hdr_work_func);
		hdmitx_device->hdr_bypass.initialized = true;
	}
	spin_unlock_irqrestore(&hdmitx_device->edid_spinlock, flags);
	INIT_WORK(&hdmitx_device->work_dv_reconnect, hdmitx_dv_reconnect_work);
	hdmitx_device->dv_reconnect_pending = false;
	hdmitx_device->hdmi_wq = alloc_workqueue(DEVICE_NAME,
		WQ_HIGHPRI | WQ_CPU_INTENSIVE, 0);
	INIT_DELAYED_WORK(&hdmitx_device->work_hpd_plugin,
		hdmitx_hpd_plugin_handler);
	INIT_DELAYED_WORK(&hdmitx_device->work_hpd_plugout,
		hdmitx_hpd_plugout_handler);
	INIT_DELAYED_WORK(&hdmitx_device->work_internal_intr,
		hdmitx_internal_intr_handler);

	/* for rx sense feature */
	hdmitx_device->rxsense_wq = alloc_workqueue(hdmitx_extcon_rxsense->name,
		WQ_SYSFS | WQ_FREEZABLE, 0);
	INIT_DELAYED_WORK(&hdmitx_device->work_rxsense, hdmitx_rxsense_process);
	/* for cedst feature */
	hdmitx_device->cedst_wq = alloc_workqueue(hdmitx_extcon_cedst->name,
		WQ_SYSFS | WQ_FREEZABLE, 0);
	INIT_DELAYED_WORK(&hdmitx_device->work_cedst, hdmitx_cedst_process);

	hdmitx_device->tx_aud_cfg = 1; /* default audio configure is on */

	/* Initialise the cached colour before an HPD worker can program the link. */
	info = hdmitx_get_current_vinfo();
	if (info && info->name && info->mode == VMODE_HDMI)
		hdmitx_read_current_para(hdmitx_device,
					!hdmitx_native_dv_tunnel(hdmitx_device));

	/*Direct Rander Management use another irq*/
	if (hdmitx_device->drm_feature == 0)
		hdmitx_device->hwop.setupirq(hdmitx_device);

	/* Trigger HDMITX IRQ*/
	hdmitx_device->hwop.cntlmisc(hdmitx_device, MISC_HPD_MUX_OP, PIN_MUX);
	if (hdmitx_device->hwop.cntlmisc(hdmitx_device, MISC_HPD_GPI_ST, 0)) {
		/* When bootup mbox and TV simutanously,
		 * TV may not handle SCDC/DIV40
		 */
		if (is_cur_tmds_div40(hdmitx_device, false))
			hdmitx_resend_div40(hdmitx_device);
		hdmitx_device->hwop.cntlmisc(hdmitx_device,
			MISC_TRIGGER_HPD, 1);
		hdmitx_device->already_used = 1;
	} else {
		/* may plugout during uboot finish--kernel start,
		 * treat it as normal hotplug out, for > 3.4G case
		 */
		hdmitx_device->hwop.cntlmisc(hdmitx_device,
			MISC_TRIGGER_HPD, 0);
	}

	hdmitx_device->hdmi_init = 1;

	return 0;
}

/* Linux */
/*****************************
 *	hdmitx driver file_operations
 *
 ******************************/
static int amhdmitx_open(struct inode *node, struct file *file)
{
	struct hdmitx_dev *hdmitx_in_devp;

	/* Get the per-device structure that contains this cdev */
	hdmitx_in_devp = container_of(node->i_cdev, struct hdmitx_dev, cdev);
	file->private_data = hdmitx_in_devp;

	return 0;

}


static int amhdmitx_release(struct inode *node, struct file *file)
{
	return 0;
}

static const struct file_operations amhdmitx_fops = {
	.owner	= THIS_MODULE,
	.open	 = amhdmitx_open,
	.release  = amhdmitx_release,
};

struct hdmitx_dev *get_hdmitx_device(void)
{
	return &hdmitx_device;
}
EXPORT_SYMBOL(get_hdmitx_device);

static int get_dt_vend_init_data(struct device_node *np,
	struct vendor_info_data *vend)
{
	int ret;

	ret = of_property_read_string(np, "vendor_name",
		(const char **)&(vend->vendor_name));

	ret = of_property_read_u32(np, "vendor_id", &(vend->vendor_id));

	ret = of_property_read_string(np, "product_desc",
		(const char **)&(vend->product_desc));

	return 0;
}

static void hdmitx_fmt_attr(struct hdmitx_dev *hdev)
{
	if (strlen(hdev->fmt_attr) >= 8) {
		pr_info(SYS "fmt_attr %s\n", hdev->fmt_attr);
		return;
	}
	if ((hdev->para->cd == COLORDEPTH_RESERVED) &&
	    (hdev->para->cs == COLORSPACE_RESERVED)) {
		strcpy(hdev->fmt_attr, "default");
	} else {
		memset(hdev->fmt_attr, 0, sizeof(hdev->fmt_attr));
		switch (hdev->para->cs) {
		case COLORSPACE_RGB444:
			memcpy(hdev->fmt_attr, "rgb,", 5);
			break;
		case COLORSPACE_YUV422:
			memcpy(hdev->fmt_attr, "422,", 5);
			break;
		case COLORSPACE_YUV444:
			memcpy(hdev->fmt_attr, "444,", 5);
			break;
		case COLORSPACE_YUV420:
			memcpy(hdev->fmt_attr, "420,", 5);
			break;
		default:
			break;
		}
		switch (hdev->para->cd) {
		case COLORDEPTH_24B:
			strcat(hdev->fmt_attr, "8bit");
			break;
		case COLORDEPTH_30B:
			strcat(hdev->fmt_attr, "10bit");
			break;
		case COLORDEPTH_36B:
			strcat(hdev->fmt_attr, "12bit");
			break;
		case COLORDEPTH_48B:
			strcat(hdev->fmt_attr, "16bit");
			break;
		default:
			break;
		}
	}
	pr_info(SYS "fmt_attr %s\n", hdev->fmt_attr);
}

static void hdmitx_init_fmt_attr(struct hdmitx_dev *hdev)
{
	if (strlen(hdev->fmt_attr) >= 8) {
		pr_info(SYS "fmt_attr %s\n", hdev->fmt_attr);
		return;
	}
	if ((hdev->para->cd == COLORDEPTH_RESERVED) &&
	    (hdev->para->cs == COLORSPACE_RESERVED)) {
		strcpy(hdev->fmt_attr, "default");
	} else
		hdmitx_fmt_attr(hdev);
	pr_info(SYS "fmt_attr %s\n", hdev->fmt_attr);
}

/* for notify to cec */
static BLOCKING_NOTIFIER_HEAD(hdmitx_event_notify_list);
int hdmitx_event_notifier_regist(struct notifier_block *nb)
{
	int ret = 0;

	if (hdmitx_device.hdmi_init != 1)
		return 1;
	if (!nb)
		return ret;

	ret = blocking_notifier_chain_register(&hdmitx_event_notify_list, nb);
	/* update status when register */
	if (!ret && nb->notifier_call) {
		hdmitx_notify_hpd(hdmitx_device.hpd_state,
				  hdmitx_device.edid_parsing ?
				  hdmitx_device.edid_ptr : NULL);
		if (hdmitx_device.physical_addr != 0xffff)
			hdmitx_event_notify(HDMITX_PHY_ADDR_VALID,
					    &hdmitx_device.physical_addr);
	}

	return ret;
}
EXPORT_SYMBOL(hdmitx_event_notifier_regist);

int hdmitx_event_notifier_unregist(struct notifier_block *nb)
{
	int ret;

	if (hdmitx_device.hdmi_init != 1)
		return 1;
	ret = blocking_notifier_chain_unregister(&hdmitx_event_notify_list, nb);

	return ret;
}
EXPORT_SYMBOL(hdmitx_event_notifier_unregist);

void hdmitx_event_notify(unsigned long state, void *arg)
{
	blocking_notifier_call_chain(&hdmitx_event_notify_list, state, arg);
}

void hdmitx_hdcp_status(int hdmi_authenticated)
{
	extcon_set_state_sync(hdmitx_extcon_hdcp, EXTCON_DISP_HDMI,
			      hdmi_authenticated);
	hdmitx_set_uevent(HDMITX_HDCP_EVENT, hdmi_authenticated);
}

void hdmitx_extcon_register(struct platform_device *pdev, struct device *dev)
{
	struct extcon_dev *edev;
	int ret;

	/*hdmitx extcon hdmi*/
	edev = extcon_dev_allocate(hdmi_cable);
	if (IS_ERR(edev)) {
		pr_info(SYS "failed to allocate hdmitx extcon hdmi\n");
		return;
	}
	edev->dev.parent = dev;
	edev->name = "hdmitx_extcon_hdmi";
	dev_set_name(&edev->dev, "hdmi");
	ret = extcon_dev_register(edev);
	if (ret < 0) {
		pr_info(SYS "failed to register hdmitx extcon hdmi\n");
		extcon_dev_free(edev);
		return;
	}
	hdmitx_extcon_hdmi = edev;

	/*hdmitx extcon audio*/
	edev = extcon_dev_allocate(hdmi_cable);
	if (IS_ERR(edev)) {
		pr_info(SYS "failed to allocate hdmitx extcon audio\n");
		return;
	}
	edev->dev.parent = dev;
	edev->name = "hdmitx_extcon_audio";
	dev_set_name(&edev->dev, "hdmi_audio");
	ret = extcon_dev_register(edev);
	if (ret < 0) {
		pr_info(SYS "failed to register hdmitx extcon audio\n");
		extcon_dev_free(edev);
		return;
	}
	hdmitx_extcon_audio = edev;

	/*hdmitx extcon power*/
	edev = extcon_dev_allocate(hdmi_cable);
	if (IS_ERR(edev)) {
		pr_info(SYS "failed to allocate hdmitx extcon power\n");
		return;
	}
	edev->dev.parent = dev;
	edev->name = "hdmitx_extcon_power";
	dev_set_name(&edev->dev, "hdmi_power");
	ret = extcon_dev_register(edev);
	if (ret < 0) {
		pr_info(SYS "failed to register extcon power\n");
		extcon_dev_free(edev);
		return;
	}
	hdmitx_extcon_power = edev;

	/*hdmitx extcon hdr*/
	edev = extcon_dev_allocate(hdmi_cable);
	if (IS_ERR(edev)) {
		pr_info(SYS "failed to allocate hdmitx extcon hdr\n");
		return;
	}
	edev->dev.parent = dev;
	edev->name = "hdmitx_extcon_hdr";
	dev_set_name(&edev->dev, "hdmi_hdr");
	ret = extcon_dev_register(edev);
	if (ret < 0) {
		pr_info(SYS "failed to register hdmitx extcon hdr\n");
		extcon_dev_free(edev);
		return;
	}
	hdmitx_extcon_hdr = edev;

	/*hdmitx extcon CED */
	edev = extcon_dev_allocate(hdmi_cable);
	if (IS_ERR(edev)) {
		pr_info(SYS "failed to allocate extcon rxsense\n");
		return;
	}
	edev->dev.parent = dev;
	edev->name = "hdmitx_extcon_cedst";
	dev_set_name(&edev->dev, "hdmi_cedst");
	ret = extcon_dev_register(edev);
	if (ret < 0) {
		pr_info(SYS "failed to register extcon cedst\n");
		extcon_dev_free(edev);
		return;
	}
	hdmitx_extcon_cedst = edev;

	/*hdmitx extcon rxsense*/
	edev = extcon_dev_allocate(hdmi_cable);
	if (IS_ERR(edev)) {
		pr_info(SYS "failed to allocate extcon rxsense\n");
		return;
	}
	edev->dev.parent = dev;
	edev->name = "hdmitx_extcon_rxsense";
	dev_set_name(&edev->dev, "hdmi_rxsense");
	ret = extcon_dev_register(edev);
	if (ret < 0) {
		pr_info(SYS "failed to register extcon rxsense\n");
		extcon_dev_free(edev);
		return;
	}
	hdmitx_extcon_rxsense = edev;

	/*hdmitx extcon hdcp*/
	edev = extcon_dev_allocate(hdmi_cable);
	if (IS_ERR(edev)) {
		pr_info(SYS "failed to allocate extcon hdcp\n");
		return;
	}
	edev->dev.parent = dev;
	edev->name = "hdmitx_extcon_hdcp";
	dev_set_name(&edev->dev, "hdcp");
	ret = extcon_dev_register(edev);
	if (ret < 0) {
		pr_info(SYS "failed to register extcon hdcp\n");
		extcon_dev_free(edev);
		return;
	}
	hdmitx_extcon_hdcp = edev;
}

static void hdmitx_init_parameters(struct hdmitx_info *info)
{
	memset(info, 0, sizeof(struct hdmitx_info));

	info->video_out_changing_flag = 1;

	info->audio_flag = 1;
	info->audio_info.type = CT_REFER_TO_STREAM;
	info->audio_info.format = AF_I2S;
	info->audio_info.fs = FS_44K1;
	info->audio_info.ss = SS_16BITS;
	info->audio_info.channels = CC_2CH;
	info->audio_out_changing_flag = 1;

	info->auto_hdcp_ri_flag = 1;
	info->hw_sha_calculator_flag = 1;
}

static void hdmitx_hdr_state_init(struct hdmitx_dev *hdev)
{
	enum hdmi_tf_type hdr_type = HDMI_NONE;
	unsigned int colorimetry = 0;
	unsigned int hdr_mode = 0;

	hdr_type = hdmitx_get_cur_hdr_st();
	colorimetry = hdev->hwop.cntlconfig(hdev, CONF_GET_AVI_BT2020, 0);
	/* 1:standard HDR, 2:non-standard, 3:HLG, 0:other */
	if (hdr_type == HDMI_HDR_SMPTE_2084) {
		if (colorimetry == 1)
			hdr_mode = 1;
		else
			hdr_mode = 2;
	} else if (hdr_type == HDMI_HDR_HLG) {
		if (colorimetry == 1)
			hdr_mode = 3;
	} else {
		hdr_mode = 0;
	}

	hdev->hdmi_last_hdr_mode = hdr_mode;
	hdev->hdmi_current_hdr_mode = hdr_mode;
}

static int amhdmitx_device_init(struct hdmitx_dev *hdmi_dev)
{
	if (hdmi_dev == NULL)
		return 1;

	pr_info(SYS "Ver: %s\n", HDMITX_VER);

	hdmi_dev->hdtx_dev = NULL;

	hdmitx_device.physical_addr = 0xffff;
	/* init para for NULL protection */
	hdmitx_device.para = hdmi_get_fmt_name("invalid",
						hdmitx_device.fmt_attr);
	hdmitx_device.hdmi_last_hdr_mode = 0;
	hdmitx_device.hdmi_current_hdr_mode = 0;
	hdmitx_device.hdr_priority = 0;
	/* hdr/vsif packet status init, no need to get actual status,
	 * force to print function callback for confirmation.
	 */
	hdmitx_device.hdr_transfer_feature = T_UNKNOWN;
	hdmitx_device.hdr_color_feature = C_UNKNOWN;
	hdmitx_device.colormetry = 0;
	hdmitx_device.hdmi_current_eotf_type = EOTF_T_NULL;
	hdmitx_device.hdmi_current_tunnel_mode = 0;
	hdmitx_device.hdmi_current_signal_sdr = true;
	hdmitx_device.unplug_powerdown = 0;
	hdmitx_device.vic_count = 0;
	hdmitx_device.auth_process_timer = 0;
	hdmitx_device.force_audio_flag = 0;
	hdmitx_device.hdcp_mode = 0;
	hdmitx_device.ready = 0;
	hdmitx_device.systemcontrol_on = 0;
	hdmitx_device.rxsense_policy = 0; /* no RxSense by default */
	/* enable or disable HDMITX SSPLL, enable by default */
	hdmitx_device.sspll = 1;
	/*
	 * 0, do not unmux hpd when off or unplug ;
	 * 1, unmux hpd when unplug;
	 * 2, unmux hpd when unplug  or off;
	 */
	hdmitx_device.hpdmode = 1;

	hdmitx_device.flag_3dfp = 0;
	hdmitx_device.flag_3dss = 0;
	hdmitx_device.flag_3dtb = 0;

	if ((init_flag&INIT_FLAG_POWERDOWN) && (hdmitx_device.hpdmode == 2))
		hdmitx_device.mux_hpd_if_pin_high_flag = 0;
	else
		hdmitx_device.mux_hpd_if_pin_high_flag = 1;

	hdmitx_device.audio_param_update_flag = 0;
	/* 1: 2ch */
	hdmitx_device.hdmi_ch = 1;
	hdmitx_device.topo_info =
		kmalloc(sizeof(struct hdcprp_topo), GFP_KERNEL);
	if (!hdmitx_device.topo_info)
		pr_info("failed to alloc hdcp topo info\n");
	hdmitx_init_parameters(&hdmitx_device.hdmi_info);
	hdmitx_device.vid_mute_op = VIDEO_NONE_OP;
	/* init debug param */
	hdmitx_device.debug_param.avmute_frame = 0;
	memset(&hdmitx_device.hdr_bypass, 0, sizeof(hdmitx_device.hdr_bypass));
	spin_lock_init(&hdmitx_device.edid_spinlock);
	return 0;
}

static int amhdmitx_get_dt_info(struct platform_device *pdev)
{
	int ret = 0;

#ifdef CONFIG_OF
	int val;
	phandle phandle;
	struct device_node *init_data;
	struct device_node *drm_node;
	unsigned char *drm_status;
#endif

	/* HDMITX pinctrl config for hdp and ddc*/
	if (pdev->dev.pins) {
		hdmitx_device.pdev = &pdev->dev;

		hdmitx_device.pinctrl_default =
			pinctrl_lookup_state(pdev->dev.pins->p, "default");
		if (IS_ERR(hdmitx_device.pinctrl_default))
			pr_info(SYS "no default of pinctrl state\n");

		hdmitx_device.pinctrl_i2c =
			pinctrl_lookup_state(pdev->dev.pins->p, "hdmitx_i2c");
		if (IS_ERR(hdmitx_device.pinctrl_i2c))
			pr_info(SYS "no hdmitx_i2c of pinctrl state\n");

		pinctrl_select_state(pdev->dev.pins->p,
			hdmitx_device.pinctrl_default);
	}

#ifdef CONFIG_OF
	if (pdev->dev.of_node) {
		int dongle_mode = 0;
		memset(&hdmitx_device.config_data, 0,
			sizeof(struct hdmi_config_platform_data));
		/* Get ic type information */
		ret = of_property_read_u32(pdev->dev.of_node, "ic_type",
			&(hdmitx_device.chip_type));

		/* Get dongle_mode information */
		ret = of_property_read_u32(pdev->dev.of_node, "dongle_mode",
			&dongle_mode);
		hdmitx_device.dongle_mode = !!dongle_mode;

		ret = of_property_read_u32(pdev->dev.of_node,
			"repeater_tx", &val);
		if (!ret)
			hdmitx_device.repeater_tx = val;
		if (hdmitx_device.repeater_tx == 1)
			hdmitx_device.topo_info = kzalloc(
				sizeof(*hdmitx_device.topo_info), GFP_KERNEL);

		ret = of_property_read_u32(pdev->dev.of_node,
					   "cedst_en", &val);
		if (!ret)
			hdmitx_device.cedst_en = !!val;

		ret = of_property_read_u32(pdev->dev.of_node,
					   "hdcp_type_policy", &val);
		if (!ret) {
			hdmitx_device.hdcp_type_policy = 0;
			if (val == 2)
				hdmitx_device.hdcp_type_policy = -1;
			if (val == 1)
				hdmitx_device.hdcp_type_policy = 1;
		}

		/* Get vendor information */
		ret = of_property_read_u32(pdev->dev.of_node,
				"vend-data", &val);
		if (ret == 0) {
			phandle = val;
			init_data = of_find_node_by_phandle(phandle);
			hdmitx_device.config_data.vend_data = kzalloc(
				sizeof(struct vendor_info_data), GFP_KERNEL);
			ret = get_dt_vend_init_data(init_data,
				hdmitx_device.config_data.vend_data);
		}
		/* Get power control */
		ret = of_property_read_u32(pdev->dev.of_node,
				"pwr-ctrl", &val);
		if (ret == 0) {
			phandle = val;
			init_data = of_find_node_by_phandle(phandle);
			hdmitx_device.config_data.pwr_ctl = kzalloc((sizeof(
				struct hdmi_pwr_ctl)) * HDMI_TX_PWR_CTRL_NUM,
				GFP_KERNEL);
			memset(hdmitx_device.config_data.pwr_ctl, 0,
				sizeof(struct hdmi_pwr_ctl));
		}
		/* Get drm feature information */
		drm_node = of_find_node_by_path("/drm-amhdmitx");
		if (drm_node) {
			ret = of_property_read_string(drm_node, "status",
				(const char **)&(drm_status));
			if (!ret) {
				if (memcmp(drm_status, "okay", 4) == 0)
					hdmitx_device.drm_feature = 1;
				else
					hdmitx_device.drm_feature = 0;
				pr_info(SYS "hdmitx_device.drm_feature : %d\n",
					hdmitx_device.drm_feature);
			}
		}
	}

#else
	hdmi_pdata = pdev->dev.platform_data;
#endif
	hdmitx_device.irq_hpd = platform_get_irq_byname(pdev, "hdmitx_hpd");
	hdmitx_device.irq_viu1_vsync =
		platform_get_irq_byname(pdev, "viu1_vsync");
	pr_info(SYS "hpd irq = %d, viu1_vsync = %d\n",
		hdmitx_device.irq_hpd, hdmitx_device.irq_viu1_vsync);

	return ret;
}

/*
 * amhdmitx_clktree_probe
 * get clktree info from dts
 */
static void amhdmitx_clktree_probe(struct device *hdmitx_dev)
{
	struct clk *hdmi_clk_vapb, *hdmi_clk_vpu;
	struct clk *hdcp22_tx_skp, *hdcp22_tx_esm;
	struct clk *venci_top_gate, *venci_0_gate, *venci_1_gate;

	hdmi_clk_vapb = devm_clk_get(hdmitx_dev, "hdmi_vapb_clk");
	if (!IS_ERR(hdmi_clk_vapb)) {
		hdmitx_device.hdmitx_clk_tree.hdmi_clk_vapb = hdmi_clk_vapb;
		clk_prepare_enable(hdmitx_device.hdmitx_clk_tree.hdmi_clk_vapb);
	}

	hdmi_clk_vpu = devm_clk_get(hdmitx_dev, "hdmi_vpu_clk");
	if (!IS_ERR(hdmi_clk_vpu)) {
		hdmitx_device.hdmitx_clk_tree.hdmi_clk_vpu = hdmi_clk_vpu;
		clk_prepare_enable(hdmitx_device.hdmitx_clk_tree.hdmi_clk_vpu);
	}

	hdcp22_tx_skp = devm_clk_get(hdmitx_dev, "hdcp22_tx_skp");
	if (!IS_ERR(hdcp22_tx_skp))
		hdmitx_device.hdmitx_clk_tree.hdcp22_tx_skp = hdcp22_tx_skp;

	hdcp22_tx_esm = devm_clk_get(hdmitx_dev, "hdcp22_tx_esm");
	if (!IS_ERR(hdcp22_tx_esm))
		hdmitx_device.hdmitx_clk_tree.hdcp22_tx_esm = hdcp22_tx_esm;

	venci_top_gate = devm_clk_get(hdmitx_dev, "venci_top_gate");
	if (!IS_ERR(venci_top_gate))
		hdmitx_device.hdmitx_clk_tree.venci_top_gate = venci_top_gate;

	venci_0_gate = devm_clk_get(hdmitx_dev, "venci_0_gate");
	if (!IS_ERR(venci_0_gate))
		hdmitx_device.hdmitx_clk_tree.venci_0_gate = venci_0_gate;

	venci_1_gate = devm_clk_get(hdmitx_dev, "venci_1_gate");
	if (!IS_ERR(venci_1_gate))
		hdmitx_device.hdmitx_clk_tree.venci_1_gate = venci_1_gate;
}

static int amhdmitx_probe(struct platform_device *pdev)
{
	int r, ret = 0;
	struct device *dev;

	amhdmitx_device_init(&hdmitx_device);

	ret = amhdmitx_get_dt_info(pdev);

	amhdmitx_clktree_probe(&(pdev->dev));

	r = alloc_chrdev_region(&(hdmitx_device.hdmitx_id), 0, HDMI_TX_COUNT,
		DEVICE_NAME);
	cdev_init(&(hdmitx_device.cdev), &amhdmitx_fops);
	hdmitx_device.cdev.owner = THIS_MODULE;
	r = cdev_add(&(hdmitx_device.cdev), hdmitx_device.hdmitx_id,
		HDMI_TX_COUNT);

	hdmitx_class = class_create(THIS_MODULE, DEVICE_NAME);
	if (IS_ERR(hdmitx_class)) {
		unregister_chrdev_region(hdmitx_device.hdmitx_id,
			HDMI_TX_COUNT);
		return -1;
	}

	dev = device_create(hdmitx_class, NULL, hdmitx_device.hdmitx_id, NULL,
		"amhdmitx%d", 0); /* kernel>=2.6.27 */

	if (dev == NULL) {
		pr_info(SYS "device_create create error\n");
		class_destroy(hdmitx_class);
		r = -EEXIST;
		return r;
	}
	hdmitx_device.hdtx_dev = dev;
	ret = device_create_file(dev, &dev_attr_disp_mode);
	ret = device_create_file(dev, &dev_attr_attr);
	ret = device_create_file(dev, &dev_attr_aud_mode);
	ret = device_create_file(dev, &dev_attr_vid_mute);
	ret = device_create_file(dev, &dev_attr_vid_mute_kodi);
	ret = device_create_file(dev, &dev_attr_edid);
	ret = device_create_file(dev, &dev_attr_rawedid);
	ret = device_create_file(dev, &dev_attr_sink_type);
	ret = device_create_file(dev, &dev_attr_edid_parsing);
	ret = device_create_file(dev, &dev_attr_config);
	ret = device_create_file(dev, &dev_attr_debug);
	ret = device_create_file(dev, &dev_attr_disp_cap);
	ret = device_create_file(dev, &dev_attr_preferred_mode);
	ret = device_create_file(dev, &dev_attr_cea_cap);
	ret = device_create_file(dev, &dev_attr_vesa_cap);
	ret = device_create_file(dev, &dev_attr_disp_cap_3d);
	ret = device_create_file(dev, &dev_attr_aud_cap);
	ret = device_create_file(dev, &dev_attr_hdmi_hdr_status);
	ret = device_create_file(dev, &dev_attr_hdr_cap);
	ret = device_create_file(dev, &dev_attr_hdr_cap2);
	ret = device_create_file(dev, &dev_attr_dv_cap);
	ret = device_create_file(dev, &dev_attr_dv_cap2);
	ret = device_create_file(dev, &dev_attr_aud_ch);
	ret = device_create_file(dev, &dev_attr_avmute);
	ret = device_create_file(dev, &dev_attr_swap);
	ret = device_create_file(dev, &dev_attr_vic);
	ret = device_create_file(dev, &dev_attr_phy);
	ret = device_create_file(dev, &dev_attr_frac_rate_policy);
	ret = device_create_file(dev, &dev_attr_sspll);
	ret = device_create_file(dev, &dev_attr_rxsense_policy);
	ret = device_create_file(dev, &dev_attr_rxsense_state);
	ret = device_create_file(dev, &dev_attr_cedst_policy);
	ret = device_create_file(dev, &dev_attr_cedst_count);
	ret = device_create_file(dev, &dev_attr_phy_idx);
	ret = device_create_file(dev, &dev_attr_phy_eval);
	ret = device_create_file(dev, &dev_attr_hdcp_clkdis);
	ret = device_create_file(dev, &dev_attr_hdcp_pwr);
	ret = device_create_file(dev, &dev_attr_hdcp_ksv_info);
	ret = device_create_file(dev, &dev_attr_hdcp_ver);
	ret = device_create_file(dev, &dev_attr_hdcp_byp);
	ret = device_create_file(dev, &dev_attr_hdcp_mode);
	ret = device_create_file(dev, &dev_attr_hdcp_type_policy);
	ret = device_create_file(dev, &dev_attr_hdcp_repeater);
	ret = device_create_file(dev, &dev_attr_hdcp_topo_info);
	ret = device_create_file(dev, &dev_attr_hdcp22_type);
	ret = device_create_file(dev, &dev_attr_hdcp_stickmode);
	ret = device_create_file(dev, &dev_attr_hdcp_stickstep);
	ret = device_create_file(dev, &dev_attr_hdmi_repeater_tx);
	ret = device_create_file(dev, &dev_attr_hdcp22_base);
	ret = device_create_file(dev, &dev_attr_hdcp_lstore);
	ret = device_create_file(dev, &dev_attr_hdcp_rptxlstore);
	ret = device_create_file(dev, &dev_attr_div40);
	ret = device_create_file(dev, &dev_attr_hdcp_ctrl);
	ret = device_create_file(dev, &dev_attr_hpd_state);
	ret = device_create_file(dev, &dev_attr_hdmi_used);
	ret = device_create_file(dev, &dev_attr_rhpd_state);
	ret = device_create_file(dev, &dev_attr_max_exceed);
	ret = device_create_file(dev, &dev_attr_fake_plug);
	ret = device_create_file(dev, &dev_attr_hdmi_init);
	ret = device_create_file(dev, &dev_attr_ready);
	ret = device_create_file(dev, &dev_attr_support_3d);
	ret = device_create_file(dev, &dev_attr_stereo_mode);
	ret = device_create_file(dev, &dev_attr_dc_cap);
	ret = device_create_file(dev, &dev_attr_valid_mode);
	ret = device_create_file(dev, &dev_attr_allm_cap);
	ret = device_create_file(dev, &dev_attr_allm_mode);
	ret = device_create_file(dev, &dev_attr_allfmt_names);
	ret = device_create_file(dev, &dev_attr_contenttype_cap);
	ret = device_create_file(dev, &dev_attr_contenttype_mode);
	ret = device_create_file(dev, &dev_attr_hdmi_config_info);
	ret = device_create_file(dev, &dev_attr_hdmi_rx_info);
	ret = device_create_file(dev, &dev_attr_hdmi_hsty_config_info);
	ret = device_create_file(dev, &dev_attr_drm_mode_setting);
	ret = device_create_file(dev, &dev_attr_sysctrl_enable);
	ret = device_create_file(dev, &dev_attr_hdr_mute_frame);
	/* only G12B tags plain HDR10 packets in amvecm */
	if (hdmitx_device.chip_type == MESON_CPU_ID_G12B) {
		ret = device_create_file(dev, &dev_attr_native_hdr_mute_bypass);
		ret = device_create_file(dev,
					 &dev_attr_native_hdr_mute_bypass_state);
		ret = device_create_file(dev, &dev_attr_hdr_prearm);
	}
	ret = device_create_file(dev, &dev_attr_seamless_mode_refresh);
	ret = device_create_file(dev, &dev_attr_seamless_mode_refresh_state);

#ifdef CONFIG_AMLOGIC_LEGACY_EARLY_SUSPEND
	register_early_suspend(&hdmitx_early_suspend_handler);
	register_syscore_ops(&hdmitx_syscore_ops);
#endif
	hdmitx_device.nb.notifier_call = hdmitx_reboot_notifier;
	register_reboot_notifier(&hdmitx_device.nb);
	vsem_init_cfg(&hdmitx_device);

	HDMITX_Meson_Init(&hdmitx_device);
	hdmitx_hdr_state_init(&hdmitx_device);
	/* When init hdmi, clear the hdmitx module edid ram and edid buffer. */
	hdmitx_edid_clear(&hdmitx_device);
	hdmitx_edid_ram_buffer_clear(&hdmitx_device);
	hdmitx_device.hpd_state = !!(hdmitx_device.hwop.cntlmisc(
		&hdmitx_device, MISC_HPD_GPI_ST, 0));

	vout_register_server(&hdmitx_vout_server);
#ifdef CONFIG_AMLOGIC_VOUT2_SERVE
	vout2_register_server(&hdmitx_vout2_server);
#endif
#ifdef CONFIG_AMLOGIC_SND_SOC
	if (hdmitx_uboot_audio_en()) {
		struct hdmitx_dev *hdev = &hdmitx_device;
		struct hdmitx_audpara *audpara = &hdev->cur_audio_param;

		audpara->sample_rate = FS_48K;
		audpara->type = CT_PCM;
		audpara->sample_size = SS_16BITS;
		audpara->channel_num = 2 - 1;
	}
	aout_register_client(&hdmitx_notifier_nb_a);
#else
	r = r ? (long int)&hdmitx_notifier_nb_a :
		(long int)&hdmitx_notifier_nb_a;
#endif

	hdmitx_extcon_register(pdev, dev);

	/* update fmt_attr */
	//hdmitx_init_fmt_attr(&hdmitx_device);

	hdmitx_device.task = kthread_run(hdmi_task_handle,
		&hdmitx_device, "kthread_hdmi");

	return r;
}

static int amhdmitx_remove(struct platform_device *pdev)
{
	struct device *dev = hdmitx_device.hdtx_dev;

	if (hdmitx_device.chip_type == MESON_CPU_ID_G12B) {
		device_remove_file(dev, &dev_attr_native_hdr_mute_bypass);
		device_remove_file(dev, &dev_attr_native_hdr_mute_bypass_state);
		device_remove_file(dev, &dev_attr_hdr_prearm);
	}
	device_remove_file(dev, &dev_attr_seamless_mode_refresh);
	device_remove_file(dev, &dev_attr_seamless_mode_refresh_state);
#ifdef CONFIG_AMLOGIC_LEGACY_EARLY_SUSPEND
	unregister_syscore_ops(&hdmitx_syscore_ops);
#endif
	hdmitx_cancel_dv_reconnect(&hdmitx_device);
	hdmitx_close_hdr_work(&hdmitx_device);

	if (hdmitx_device.hwop.uninit)
		hdmitx_device.hwop.uninit(&hdmitx_device);
	hdmitx_device.hpd_event = 0xff;
	kthread_stop(hdmitx_device.task);
	vout_unregister_server(&hdmitx_vout_server);
#ifdef CONFIG_AMLOGIC_VOUT2_SERVE
	vout2_unregister_server(&hdmitx_vout2_server);
#endif
#ifdef CONFIG_AMLOGIC_SND_SOC
	aout_unregister_client(&hdmitx_notifier_nb_a);
#endif

	/* Remove the cdev */
	device_remove_file(dev, &dev_attr_disp_mode);
	device_remove_file(dev, &dev_attr_attr);
	device_remove_file(dev, &dev_attr_aud_mode);
	device_remove_file(dev, &dev_attr_vid_mute);
	device_remove_file(dev, &dev_attr_vid_mute_kodi);
	device_remove_file(dev, &dev_attr_edid);
	device_remove_file(dev, &dev_attr_rawedid);
	device_remove_file(dev, &dev_attr_sink_type);
	device_remove_file(dev, &dev_attr_edid_parsing);
	device_remove_file(dev, &dev_attr_config);
	device_remove_file(dev, &dev_attr_debug);
	device_remove_file(dev, &dev_attr_disp_cap);
	device_remove_file(dev, &dev_attr_preferred_mode);
	device_remove_file(dev, &dev_attr_cea_cap);
	device_remove_file(dev, &dev_attr_vesa_cap);
	device_remove_file(dev, &dev_attr_disp_cap_3d);
	device_remove_file(dev, &dev_attr_hdr_cap);
	device_remove_file(dev, &dev_attr_hdr_cap2);
	device_remove_file(dev, &dev_attr_dv_cap);
	device_remove_file(dev, &dev_attr_dv_cap2);
	device_remove_file(dev, &dev_attr_dc_cap);
	device_remove_file(dev, &dev_attr_valid_mode);
	device_remove_file(dev, &dev_attr_allm_cap);
	device_remove_file(dev, &dev_attr_allm_mode);
	device_remove_file(dev, &dev_attr_allfmt_names);
	device_remove_file(dev, &dev_attr_contenttype_cap);
	device_remove_file(dev, &dev_attr_contenttype_mode);
	device_remove_file(dev, &dev_attr_hpd_state);
	device_remove_file(dev, &dev_attr_hdmi_used);
	device_remove_file(dev, &dev_attr_fake_plug);
	device_remove_file(dev, &dev_attr_rhpd_state);
	device_remove_file(dev, &dev_attr_max_exceed);
	device_remove_file(dev, &dev_attr_hdmi_init);
	device_remove_file(dev, &dev_attr_ready);
	device_remove_file(dev, &dev_attr_support_3d);
	device_remove_file(dev, &dev_attr_stereo_mode);
	device_remove_file(dev, &dev_attr_avmute);
	device_remove_file(dev, &dev_attr_vic);
	device_remove_file(dev, &dev_attr_frac_rate_policy);
	device_remove_file(dev, &dev_attr_sspll);
	device_remove_file(dev, &dev_attr_rxsense_policy);
	device_remove_file(dev, &dev_attr_rxsense_state);
	device_remove_file(dev, &dev_attr_cedst_policy);
	device_remove_file(dev, &dev_attr_cedst_count);
	device_remove_file(dev, &dev_attr_phy_idx);
	device_remove_file(dev, &dev_attr_phy_eval);
	device_remove_file(dev, &dev_attr_hdcp_pwr);
	device_remove_file(dev, &dev_attr_div40);
	device_remove_file(dev, &dev_attr_hdcp_repeater);
	device_remove_file(dev, &dev_attr_hdcp_topo_info);
	device_remove_file(dev, &dev_attr_hdcp_type_policy);
	device_remove_file(dev, &dev_attr_hdcp22_type);
	device_remove_file(dev, &dev_attr_hdcp_stickmode);
	device_remove_file(dev, &dev_attr_hdcp_stickstep);
	device_remove_file(dev, &dev_attr_hdmi_repeater_tx);
	device_remove_file(dev, &dev_attr_hdcp22_base);
	device_remove_file(dev, &dev_attr_swap);
	device_remove_file(dev, &dev_attr_hdmi_hdr_status);
	device_remove_file(dev, &dev_attr_hdmi_config_info);
	device_remove_file(dev, &dev_attr_hdmi_rx_info);
	device_remove_file(dev, &dev_attr_hdmi_hsty_config_info);
	device_remove_file(dev, &dev_attr_drm_mode_setting);
	device_remove_file(dev, &dev_attr_sysctrl_enable);
	device_remove_file(dev, &dev_attr_hdr_mute_frame);

	cdev_del(&hdmitx_device.cdev);

	device_destroy(hdmitx_class, hdmitx_device.hdmitx_id);

	class_destroy(hdmitx_class);

	unregister_chrdev_region(hdmitx_device.hdmitx_id, HDMI_TX_COUNT);
	return 0;
}

#ifdef CONFIG_PM
static int amhdmitx_suspend(struct platform_device *pdev,
	pm_message_t state)
{
	hdmitx_device.hwop.cntlddc(&hdmitx_device,
		DDC_RESET_HDCP, 0);
	pr_info("amhdmitx: suspend and reset hdcp\n");
	return 0;
}

static int amhdmitx_resume(struct platform_device *pdev)
{
	struct hdmitx_dev *hdev = &hdmitx_device;

	pr_debug("amhdmitx: I2C_REACTIVE\n");
	hdev->hwop.cntlmisc(hdev, MISC_I2C_REACTIVE, 0);

	return 0;
}
#endif

#ifdef CONFIG_OF
static const struct of_device_id meson_amhdmitx_dt_match[] = {
	{
	.compatible	 = "amlogic, amhdmitx",
	},
	{},
};
#else
#define meson_amhdmitx_dt_match NULL
#endif
static struct platform_driver amhdmitx_driver = {
	.probe	  = amhdmitx_probe,
	.remove	 = amhdmitx_remove,
#ifdef CONFIG_PM
	.suspend	= amhdmitx_suspend,
	.resume	 = amhdmitx_resume,
#endif
	.driver	 = {
		.name   = DEVICE_NAME,
		.owner	= THIS_MODULE,
		.of_match_table = meson_amhdmitx_dt_match,
#ifdef CONFIG_HIBERNATION
		.pm	= &amhdmitx_pm,
#endif
	}
};

static int  __init amhdmitx_init(void)
{
	if (init_flag&INIT_FLAG_NOT_LOAD)
		return 0;

	if (platform_driver_register(&amhdmitx_driver)) {
		pr_info(SYS
			"failed to register amhdmitx module\n");

		return -ENODEV;
	}

	return 0;
}

static void __exit amhdmitx_exit(void)
{
	pr_info(SYS "amhdmitx_exit\n");
	platform_driver_unregister(&amhdmitx_driver);
}

subsys_initcall(amhdmitx_init);
module_exit(amhdmitx_exit);

MODULE_DESCRIPTION("AMLOGIC HDMI TX driver");
MODULE_LICENSE("GPL");
MODULE_VERSION("1.0.0");

/* besides characters defined in separator, '\"' are used as separator;
 * and any characters in '\"' will not act as separator
 */
static char *next_token_ex(char *separator, char *buf, unsigned int size,
	unsigned int offset, unsigned int *token_len,
	unsigned int *token_offset)
{
	char *pToken = NULL;
	char last_separator = 0;
	char trans_char_flag = 0;

	if (buf) {
		for (; offset < size; offset++) {
			int ii = 0;
		char ch;

		if (buf[offset] == '\\') {
			trans_char_flag = 1;
			continue;
		}
		while (((ch = separator[ii++]) != buf[offset]) && (ch))
			;
		if (ch) {
			if (!pToken) {
				continue;
		} else {
			if (last_separator != '"') {
				*token_len = (unsigned int)
					(buf + offset - pToken);
				*token_offset = offset;
				return pToken;
			}
		}
		} else if (!pToken) {
			if (trans_char_flag && (buf[offset] == '"'))
				last_separator = buf[offset];
			pToken = &buf[offset];
		} else if ((trans_char_flag && (buf[offset] == '"'))
				&& (last_separator == '"')) {
			*token_len = (unsigned int)(buf + offset - pToken - 2);
			*token_offset = offset + 1;
			return pToken + 1;
		}
		trans_char_flag = 0;
	}
	if (pToken) {
		*token_len = (unsigned int)(buf + offset - pToken);
		*token_offset = offset;
	}
	}
	return pToken;
}

/* check the colorattribute from uboot */
static void check_hdmiuboot_attr(char *token)
{
	char attr[16] = {0};
	const char * const cs[] = {
		"444", "422", "rgb", "420", NULL};
	const char * const cd[] = {
		"8bit", "10bit", "12bit", "16bit", NULL};
	int i;

	if (hdmitx_device.fmt_attr[0] != 0)
		return;

	if (!token)
		return;

	for (i = 0; cs[i] != NULL; i++) {
		if (strstr(token, cs[i])) {
			if (strlen(cs[i]) < sizeof(attr))
				strncpy(attr, cs[i], strlen(cs[i]));
			strcat(attr, ",");
			break;
		}
	}
	for (i = 0; cd[i] != NULL; i++) {
		if (strstr(token, cd[i])) {
			if (strlen(cd[i]) < sizeof(attr))
				if (strlen(cd[i]) <
					(sizeof(attr) - strlen(attr)))
					strncat(attr, cd[i], strlen(cd[i]));
			break;
		}
	}

	strncpy(hdmitx_device.fmt_attr, attr,
		sizeof(hdmitx_device.fmt_attr));
	hdmitx_device.fmt_attr[15] = '\0';
	memcpy(hdmitx_device.backup_fmt_attr, hdmitx_device.fmt_attr,
	       sizeof(hdmitx_device.fmt_attr));
}

static  int __init hdmitx_boot_para_setup(char *s)
{
	char separator[] = {' ', ',', ';', 0x0};
	char *token;
	unsigned int token_len = 0;
	unsigned int token_offset = 0;
	unsigned long list;
	unsigned int offset = 0;
	int size = strlen(s);

	memset(hdmitx_device.fmt_attr, 0, sizeof(hdmitx_device.fmt_attr));
	memset(hdmitx_device.backup_fmt_attr, 0,
	       sizeof(hdmitx_device.backup_fmt_attr));

	do {
		token = next_token_ex(separator, s, size, offset,
				&token_len, &token_offset);
		if (token) {
			if ((token_len == 3)
				&& (strncmp(token, "off", token_len) == 0)) {
				init_flag |= INIT_FLAG_NOT_LOAD;
			} else if (strncmp(token, "cec", 3) == 0) {
				kstrtoul(token+3, 16, &list);
				if ((list >= 0) && (list <= 0xff))
					hdmitx_device.cec_func_config = list;
				pr_info("HDMI hdmi_cec_func_config:0x%x\n",
					hdmitx_device.cec_func_config);
			}
			check_hdmiuboot_attr(token);
		}
		offset = token_offset;
	} while (token);
	return 0;
}

__setup("hdmitx=", hdmitx_boot_para_setup);

static int __init hdmitx_boot_frac_rate(char *str)
{
	if (strncmp("0", str, 1) == 0)
		hdmitx_device.frac_rate_policy = 0;
	else
		hdmitx_device.frac_rate_policy = 1;

	hdmitx_device.backup_frac_rate_policy = hdmitx_device.frac_rate_policy;
	return 0;
}

__setup("frac_rate_policy=", hdmitx_boot_frac_rate);

static int __init hdmitx_boot_hdr_priority(char *str)
{
	unsigned int val = 0;

	if ((strncmp("1", str, 1) == 0) || (strncmp("2", str, 1) == 0)) {
		val = str[0] - '0';
		hdmitx_device.hdr_priority = val;
		pr_info("hdmitx boot hdr_priority: %d\n", val);
	}
	return 0;
}

//__setup("hdr_priority=", hdmitx_boot_hdr_priority);

static int __init get_hdmi_checksum(char *str)
{
	snprintf(hdmichecksum, sizeof(hdmichecksum), "%s", str);

	pr_info("get hdmi checksum: %s\n", hdmichecksum);
	return 0;
}

__setup("hdmichecksum=", get_hdmi_checksum);

static int __init hdmitx_get_phy_idx(char *str)
{
	if (strncmp("1", str, 1) == 0)
		hdmitx_device.phy_idx = 1;
	if (strncmp("2", str, 1) == 0)
		hdmitx_device.phy_idx = 2;

	hdmitx_device.backup_phy_idx = hdmitx_device.phy_idx;
	pr_info("hdmitx uboot phy_idx: %d\n", hdmitx_device.phy_idx);
	return 0;
}

__setup("phy_idx=", hdmitx_get_phy_idx);

MODULE_PARM_DESC(log_level, "\n log_level\n");
module_param(log_level, int, 0644);

MODULE_PARM_DESC(dovi_tv_led_bt2020, "\n dovi_tv_led_bt2020\n");
module_param(dovi_tv_led_bt2020, bool, 0644);

MODULE_PARM_DESC(dovi_tv_led_no_colorimetry, "\n dovi_tv_led_no_colorimetry\n");
module_param(dovi_tv_led_no_colorimetry, bool, 0644);

MODULE_PARM_DESC(hdr10plus_vsif_hold, "\n hdr10plus_vsif_hold\n");
module_param(hdr10plus_vsif_hold, bool, 0644);
