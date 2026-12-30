/* SPDX-License-Identifier: GPL-2.0 */
#ifndef HDMITX_HDR_EVENT_H
#define HDMITX_HDR_EVENT_H

#include <linux/spinlock.h>
#include <linux/amlogic/media/vout/hdmi_tx/hdmi_tx_module.h>

/* Modes 1 and 2 use PQ, 3 uses HLG. Mode 4 is SDR with BT.2020 colour. */
static inline bool hdmitx_mode_is_hdr(unsigned int mode)
{
	return mode >= 1 && mode <= 3;
}

static inline bool hdmitx_hdr_event_changed(struct hdmitx_dev *hdev, bool *active)
{
	unsigned long flags;
	unsigned int last, mode;

	/* Snapshot the completed packet selection. Work scheduling compares
	 * raw modes even when the HDR state stays the same. Record the mode
	 * before callbacks can queue another change.
	 */
	spin_lock_irqsave(&hdev->edid_spinlock, flags);
	last = hdev->hdmi_last_hdr_mode;
	mode = hdev->hdmi_current_hdr_mode;
	hdev->hdmi_last_hdr_mode = mode;
	spin_unlock_irqrestore(&hdev->edid_spinlock, flags);

	*active = hdmitx_mode_is_hdr(mode);
	return *active != hdmitx_mode_is_hdr(last);
}

#endif
