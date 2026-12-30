#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Exercise HDMI TX mode selection and event delivery with recording callbacks."""
from pathlib import Path
import subprocess
import tempfile

TX = (Path(__file__).resolve().parents[2] /
      "drivers/amlogic/media/vout/hdmitx/hdmi_tx_20")


def function(source, name):
    start = source.index("static void " + name + "(")
    return source[start:source.index("\n}", start) + 2]


PRELUDE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stddef.h>

enum { T_BT2020_10 = 14, T_SMPTE_ST_2084 = 16, T_HLG = 18, C_BT2020 = 9 };
enum { HDMI_PACKET_DRM, CONF_AVI_BT2020, EXTCON_DISP_HDMI, HDMITX_HDR_EVENT };
enum { CLR_AVI_BT2020, SET_AVI_BT2020 };
static int locked, queued, extcon, uevent, packet, avi, interrupt_mode;
static int hdmitx_extcon_hdr;
#define spin_lock_irqsave(lock, flags) do { assert(!locked); locked = 1; (flags) = 0; } while (0)
#define spin_unlock_irqrestore(lock, flags) do { assert(locked && !(flags)); locked = 0; } while (0)
#define schedule_work(work) (++queued)
#define hdr_mute_frame 0
#define hdmitx_audio_hdr_mute(x) ((void)0)
#define hdmitx_video_mute_op(x) ((void)0)

struct hdmitx_dev {
    unsigned int hdmi_last_hdr_mode, hdmi_current_hdr_mode;
    unsigned int hdr_transfer_feature, hdr_color_feature;
    struct { struct { unsigned int hdr_support; } hdr_info2; } rxcap;
    struct {
        void (*setpacket)(int, unsigned char *, unsigned char *);
        void (*cntlconfig)(struct hdmitx_dev *, int, int);
    } hwop;
};
static struct hdmitx_dev hdmitx_device;
static void select_mode(int mode);

static void extcon_set_state_sync(int dev, int type, int state)
{
    assert(!locked && dev == hdmitx_extcon_hdr && type == EXTCON_DISP_HDMI);
    assert(extcon == -1);
    extcon = state;
    if (interrupt_mode >= 0)
        select_mode(interrupt_mode);
}
#ifndef DRM_VARIANT
static void hdmitx_set_uevent(int type, int state)
{
    assert(!locked && type == HDMITX_HDR_EVENT && uevent == -1);
    uevent = state;
}
#endif
static void setpacket(int type, unsigned char *db, unsigned char *hb)
{
    assert(type == HDMI_PACKET_DRM);
    packet = db ? db[0] : 0;
}
static void config(struct hdmitx_dev *dev, int type, int value)
{
    assert(type == CONF_AVI_BT2020);
    avi = value;
}

static void select_mode(int mode)
{
    /* Transfer 15 takes the default SDR path. BT.709 has a separate delayed exit. */
    static const int transfer[] = { 15, 16, 16, 18, 14 };
    struct hdmitx_dev *hdev = &hdmitx_device;
    unsigned char DRM_DB[26] = {0}, DRM_HB[3] = {0};

    hdev->hdr_transfer_feature = transfer[mode];
    hdev->hdr_color_feature = mode == 2 ? 1 : 9;
    packet = avi = -1;
@SELECT@
    assert(hdev->hdmi_current_hdr_mode == mode);
    assert(packet == (mode == 3 ? 3 : mode == 1 || mode == 2 ? 2 : 0));
    assert(avi == (mode == 1 || mode == 3 || mode == 4));
}
"""

TEST = r"""
static void expect(int event)
{
    extcon = uevent = -1;
    hdmitx_sdr_hdr_uevent(&hdmitx_device);
    assert(!locked);
    if (extcon != event)
        fprintf(stderr, "expected HDR event %d, got %d (mode %u)\n",
                event, extcon, hdmitx_device.hdmi_current_hdr_mode);
    assert(extcon == event);
#ifdef DRM_VARIANT
    assert(uevent == -1);
#else
    assert(uevent == event);
#endif
}

int main(void)
{
    static const int hdr[] = { 0, 1, 1, 1, 0 };
    struct hdmitx_dev *dev = &hdmitx_device;
    dev->rxcap.hdr_info2.hdr_support = 12;
    dev->hwop.setpacket = setpacket;
    dev->hwop.cntlconfig = config;
    interrupt_mode = -1;
    for (unsigned from = 0; from < 5; from++) {
        for (unsigned to = 0; to < 5; to++) {
            dev->hdmi_last_hdr_mode = from;
            queued = 0;
            select_mode(to);
            assert(queued == (from != to));
            expect(hdr[from] == hdr[to] ? -1 : hdr[to]);
            assert(dev->hdmi_last_hdr_mode == to);
            queued = 0;
            select_mode(to);
            assert(!queued);
            expect(-1);
        }
    }

    /* A new SDR request during HDR-on must still queue and deliver HDR-off. */
    dev->hdmi_last_hdr_mode = 4;
    select_mode(1);
    queued = 0;
    interrupt_mode = 4;
    expect(1);
    assert(queued == 1 && dev->hdmi_last_hdr_mode == 1);
    interrupt_mode = -1;
    expect(0);
    assert(dev->hdmi_last_hdr_mode == 4);
    return 0;
}
"""


def check(filename):
    source = (TX / filename).read_text()
    sender = source.index("static void hdmitx_set_drm_pkt(struct master_display_info_s *data)\n{")
    start = source.index("hdev->hdmi_current_hdr_mode = 0;", sender)
    end = source.index("spin_unlock_irqrestore(", start)
    code = PRELUDE.replace("@SELECT@", source[start:end])
    if '#include "hdmi_tx_hdr_event.h"' in source:
        header = (TX / "hdmi_tx_hdr_event.h").read_text()
        code += "\n".join(line for line in header.splitlines() if not line.startswith("#include")) + "\n"
    code += function(source, "hdmitx_sdr_hdr_uevent") + TEST
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "test"
        flags = ["-DDRM_VARIANT"] if filename.endswith("_drm.c") else []
        subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", *flags,
                        "-x", "c", "-", "-o", binary], input=code, text=True, check=True)
        subprocess.run([binary], cwd=tmp, check=True)
    print(filename, "PASS: 25 mode pairs, repeated modes and callback re-entry")


if __name__ == "__main__":
    for main in ("hdmi_tx_main.c", "hdmi_tx_main_drm.c"):
        check(main)
