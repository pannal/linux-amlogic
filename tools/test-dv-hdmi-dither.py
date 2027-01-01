#!/usr/bin/env python3
"""Exercise extracted DV/HDMI production code with deterministic MMIO interleavings.

This is a host register/locking model, not proof of kernel linkage, interrupt
timing, RDMA completion of other DV registers, or picture quality.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
DV = ROOT / "drivers/amlogic/media/enhancement/amdolby_vision/amdolby_vision.c"
HDMI = ROOT / "drivers/amlogic/media/vout/hdmitx/hdmi_tx_20/hw/hdmi_tx_hw.c"

PRELUDE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1u << (n))
#define READ_ONCE(x) (x)
#define TX_INPUT_COLOR_FORMAT COLORSPACE_YUV444
enum {
    VPU_HDMI_FMT_CTRL, P_VPU_HDMI_SETTING, P_VPU_HDMI_DITH_CNTL,
    VPP_DOLBY_CTRL,
    COLORSPACE_RGB444, COLORSPACE_YUV444, COLORSPACE_YUV422, COLORSPACE_YUV420,
    COLORDEPTH_24B, COLORDEPTH_30B, COLORDEPTH_36B, COLORDEPTH_48B,
    MESON_CPU_ID_GXM = 100, MESON_CPU_ID_TM2B,
    DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL, DOLBY_VISION_OUTPUT_MODE_IPT,
    DOLBY_VISION_OUTPUT_MODE_HDR10, DOLBY_VISION_OUTPUT_MODE_SDR10,
    DOLBY_VISION_OUTPUT_MODE_SDR8, DOLBY_VISION_OUTPUT_MODE_BYPASS
};
#define P_VPU_HDMI_FMT_CTRL VPU_HDMI_FMT_CTRL
struct para { unsigned int cs; };
struct video { unsigned int VIC, color_depth; };
struct hdmitx_dev {
    struct para *para;
    struct video *cur_video_param;
    unsigned int chip_type, cur_VIC;
    bool flag_3dfp;
};
static struct para para;
static struct video video;
static struct hdmitx_dev hdev = { &para, &video, MESON_CPU_ID_GXM, 0, false };
static bool xbmc_dv_deep_color, dv_hdmi_dither_on;
static unsigned int debug_dolby;
static int dolby_vision_mode;
static unsigned int regs[3], queued_fmt;
static int fmt_queued, fmt_reads, fmt_writes, vpp_restore, io_count;
static int dv_hdmi_fmt_lock, pending, inject_at;
static bool locked, injecting;
static void interleave(void);
static void service_pending(void);
static void lock_fmt(int *lock)
{
    assert(lock == &dv_hdmi_fmt_lock && !locked);
    locked = true;
}
static void unlock_fmt(int *lock)
{
    assert(lock == &dv_hdmi_fmt_lock && locked);
    locked = false;
    service_pending();
}
#define spin_lock_irqsave(lock, flags) do { (flags) = 0; lock_fmt(lock); } while (0)
#define spin_unlock_irqrestore(lock, flags) do { (void)(flags); unlock_fmt(lock); } while (0)
static u64 ktime_get_ns(void) { return (u64)io_count; }
static void log_values(const char *format, ...)
{
    assert(!locked);
    (void)format;
}
#define pr_dolby_dbg(...) do { if (debug_dolby) log_values(__VA_ARGS__); } while (0)
#define pr_debug(...) log_values(__VA_ARGS__)
static unsigned int hd_read_reg(int reg)
{
    assert(reg >= 0 && reg < 3);
    unsigned int value = regs[reg];
    if (reg == VPU_HDMI_FMT_CTRL)
        ++fmt_reads;
    ++io_count;
    interleave(); /* Interrupt after taking the snapshot, before its write. */
    return value;
}
static void hd_write_reg(int reg, unsigned int value)
{
    assert(reg >= 0 && reg < 3);
    regs[reg] = value;
    if (reg == VPU_HDMI_FMT_CTRL)
        ++fmt_writes;
    ++io_count;
    interleave();
}
static void hd_set_reg_bits(int reg, unsigned int value, int start, int len)
{
    unsigned int mask = ((1u << len) - 1) << start;
    hd_write_reg(reg, (hd_read_reg(reg) & ~mask) | ((value << start) & mask));
}
#define READ_VPP_REG(reg) hd_read_reg(reg)
#define WRITE_VPP_REG(reg, value) hd_write_reg(reg, value)
static void VSYNC_WR_DV_REG_BITS(int reg, unsigned int value, int start, int len)
{
    assert(len == 1);
    if (reg == VPP_DOLBY_CTRL) {
        assert(value == 1 && start == 12);
        ++vpp_restore;
        return;
    }
    assert(reg == VPU_HDMI_FMT_CTRL && start == 4);
    unsigned int old = fmt_queued ? queued_fmt : regs[reg];
    queued_fmt = (old & ~BIT(4)) | (value << 4);
    ++fmt_queued;
}
static void flush(void)
{
    if (fmt_queued)
        regs[VPU_HDMI_FMT_CTRL] = queued_fmt;
    fmt_queued = 0;
}
static void set_vmode_enc_hw(struct hdmitx_dev *dev)
{
    (void)dev;
    assert(!locked);
}
static void encoder(struct video *param, bool defer)
{
    (void)param;
    (void)defer;
    assert(!locked);
}
#define hdmi_tvenc480i_set encoder
#define hdmi_tvenc1080i_set encoder
#define hdmi_tvenc4k2k_set encoder
#define hdmi_tvenc_set encoder
static bool is_hdmi4k_420(unsigned int vic)
{
    assert(!locked); /* This predicate must stay outside the critical section. */
    return vic == HDMI_3840x2160p60_16x9_Y420;
}
"""

TESTS = r"""
enum { MODESET = 1, DV_ENABLE = 2 };
static void service_pending(void)
{
    if (!pending || locked || injecting || io_count < inject_at)
        return;
    int action = pending;
    pending = 0;
    injecting = true;
    if (action == MODESET)
        hdmitx_set_enc_hw(&hdev, false);
    else
        turn_on();
    injecting = false;
}
static void interleave(void) { service_pending(); }
static void setup(int mode, bool deep, unsigned int value)
{
    dolby_vision_mode = mode;
    xbmc_dv_deep_color = deep;
    dv_hdmi_dither_on = locked = injecting = false;
    pending = inject_at = io_count = 0;
    fmt_queued = fmt_reads = fmt_writes = vpp_restore = 0;
    regs[0] = value;
    regs[1] = regs[2] = 0;
    para.cs = COLORSPACE_YUV422;
    video.color_depth = COLORDEPTH_36B;
    video.VIC = hdev.cur_VIC = HDMI_3840x2160p60_16x9_Y420;
    hdev.chip_type = MESON_CPU_ID_GXM;
    hdev.flag_3dfp = false;
}
int main(void)
{
    const int native[] = {
        DOLBY_VISION_OUTPUT_MODE_IPT_TUNNEL, DOLBY_VISION_OUTPUT_MODE_IPT
    };
    const int converted[] = {
        DOLBY_VISION_OUTPUT_MODE_HDR10, DOLBY_VISION_OUTPUT_MODE_SDR10,
        DOLBY_VISION_OUTPUT_MODE_SDR8
    };
    /* Diagnostic on/off must have identical MMIO counts and register values. */
    for (debug_dolby = 0; debug_dolby <= 1; ++debug_dolby) {
        for (unsigned int i = 0; i < sizeof(native) / sizeof(native[0]); ++i) {
            setup(native[i], true, 0x400);
            turn_on();
            dolby_vision_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
            turn_off();
            assert(!dv_hdmi_dither_on && !fmt_queued);
            assert(!fmt_reads && !fmt_writes && vpp_restore == 1);
            hdmitx_set_enc_hw(&hdev, false);
            flush();
            assert(regs[0] == 1);
        }
        for (unsigned int i = 0; i < sizeof(converted) / sizeof(converted[0]); ++i) {
            for (unsigned int format = 0; format < 3; ++format) {
                for (int deep_at_stop = 0; deep_at_stop < 2; ++deep_at_stop) {
                    for (int landed = 0; landed < 2; ++landed) {
                        setup(converted[i], true, 0x400);
                        turn_on();
                        assert(dv_hdmi_dither_on && !fmt_queued);
                        assert(regs[0] == 0x410 && fmt_reads == 1 && fmt_writes == 1);
                        if (landed)
                            flush();
                        regs[0] = 0xa510 | format;
                        xbmc_dv_deep_color = deep_at_stop;
                        dolby_vision_mode = DOLBY_VISION_OUTPUT_MODE_BYPASS;
                        turn_off();
                        assert(!dv_hdmi_dither_on && !fmt_queued);
                        assert(regs[0] == (0xa500 | format));
                        assert(fmt_reads == 2 && fmt_writes == 2);
                        assert(vpp_restore == deep_at_stop);
                        hdmitx_set_enc_hw(&hdev, false);
                        flush();
                        assert(regs[0] == 1);
                        int reads = fmt_reads, writes = fmt_writes;
                        turn_off();
                        assert(fmt_reads == reads && fmt_writes == writes);
                    }
                }
            }
        }
        setup(DOLBY_VISION_OUTPUT_MODE_HDR10, false, 0x400);
        turn_on();
        turn_off();
        assert(!dv_hdmi_dither_on && !fmt_reads && !fmt_writes && !vpp_restore);

        /* HDMI interrupts the DV read/write pair: it must be serialized after it. */
        setup(DOLBY_VISION_OUTPUT_MODE_HDR10, true, 0x400);
        pending = MODESET;
        inject_at = 1;
        turn_on();
        flush();
        assert(!pending && regs[0] == 1 && !fmt_queued && !locked);

        /* Both complete serial orders intentionally differ in bit4. */
        setup(DOLBY_VISION_OUTPUT_MODE_HDR10, true, 0x400);
        hdmitx_set_enc_hw(&hdev, false);
        turn_on();
        assert(regs[0] == 0x11);
        hdmitx_set_enc_hw(&hdev, false);
        assert(regs[0] == 1);

        /* Inject a DV edge at each MMIO step in the HDMI sequence. */
        setup(DOLBY_VISION_OUTPUT_MODE_HDR10, true, 0x400);
        hdmitx_set_enc_hw(&hdev, false);
        int operations = io_count;
        for (int step = 1; step <= operations; ++step) {
            setup(DOLBY_VISION_OUTPUT_MODE_HDR10, true, 0x400);
            pending = DV_ENABLE;
            inject_at = step;
            hdmitx_set_enc_hw(&hdev, false);
            assert(!pending && !locked && !fmt_queued && regs[0] == 0x11);
        }
    }
    /* Retain the full HDMI depth/chroma policy, including pre-GXM hardware. */
    for (int cs = COLORSPACE_RGB444; cs <= COLORSPACE_YUV420; ++cs) {
        for (int depth = COLORDEPTH_24B; depth <= COLORDEPTH_48B; ++depth) {
            for (int chip = MESON_CPU_ID_GXM - 1; chip <= MESON_CPU_ID_TM2B; ++chip) {
                setup(DOLBY_VISION_OUTPUT_MODE_HDR10, true, 0x410);
                para.cs = cs;
                video.color_depth = depth;
                hdev.chip_type = chip;
                hdmitx_set_enc_hw(&hdev, false);
                unsigned int format = cs == COLORSPACE_YUV422 ? 1 :
                    cs == COLORSPACE_YUV420 ? 2 : 0;
                unsigned int round = depth == COLORDEPTH_24B ? BIT(10) : 0;
                assert(regs[0] == (format | round));
                if (chip >= MESON_CPU_ID_GXM)
                    assert((regs[2] & BIT(4)) ==
                           (depth == COLORDEPTH_24B ? BIT(4) : 0));
            }
        }
    }
    puts("PASS native no-access stop, immediate edges, settings, MMIO interleavings, HDMI policy");
}
"""


def function(source, signature):
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def branches(source):
    body = function(source, "void enable_dolby_vision(int enable)")
    on_start = body.index("\t\t\t\tif (xbmc_dv_deep_color &&")
    on_end = body.index("\n\t\t\t\tlast_dolby_vision_ll_policy", on_start)
    off_end = body.index('\n\t\t\t\tpr_dolby_dbg("Dolby Vision G12a turn off')
    off_start = body.rindex("\t\t\t\tif (xbmc_dv_deep_color)", 0, off_end)
    return body[on_start:on_end], body[off_start:off_end]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--negative-control", action="store_true")
    args = parser.parse_args()
    source = DV.read_text()
    helper = function(source, "static void dv_set_hdmi_dither(bool enable)")
    hdmi = function(HDMI.read_text(), "static void hdmitx_set_enc_hw(")
    on, off = branches(source)
    assert source.count("static bool dv_hdmi_dither_on;") == 1
    assert not re.search(r"VSYNC_WR_DV_REG(?:_BITS)?\(VPU_HDMI_FMT_CTRL", source)
    vics = sorted(set(re.findall(r"\bHDMI_[A-Za-z0-9_]+\b", hdmi)))
    enums = "enum { " + ", ".join(vics) + " };\n"
    with tempfile.TemporaryDirectory(prefix="dv-hdmi-dither-") as tmp:
        path = Path(tmp)

        def run(label, dv_helper=helper, tx=hdmi, start=on, stop=off,
                expected_failure=False, dv_enabled=True):
            # -Wunused-function is disabled only for mocks not used by a mutant.
            code = (enums + PRELUDE + dv_helper
                    + "\nstatic void turn_on(void) {\n" + start + "\n}\n"
                    + "static void turn_off(void) {\n" + stop + "\n}\n"
                    + tx + "\n" + TESTS)
            (path / "test.c").write_text(code)
            command = [os.environ.get("CC", "gcc"), "-std=gnu11", "-Wall",
                       "-Wextra", "-Werror", "-Wno-unused-function"]
            if dv_enabled:
                command.append("-DCONFIG_AMLOGIC_MEDIA_ENHANCEMENT_DOLBYVISION")
            command += [str(path / "test.c"), "-o", str(path / "test")]
            subprocess.run(command, check=True)
            result = subprocess.run([str(path / "test")], capture_output=True,
                                    text=True, timeout=10)
            if expected_failure:
                if result.returncode == 0 or "Assertion" not in result.stderr:
                    raise AssertionError(f"{label} did not fail an assertion: {result}")
                print(f"Rejected negative control: {label}")
            else:
                result.check_returncode()
                print(f"{label}: {result.stdout}", end="")

        run("production")
        if args.negative_control:
            run("old unconditional native stop", stop=off.replace(
                "dv_set_hdmi_dither(false);",
                "VSYNC_WR_DV_REG_BITS(VPU_HDMI_FMT_CTRL, 0, 4, 1);"),
                expected_failure=True)
            run("queued enable survives stop", start=on.replace(
                "dv_set_hdmi_dither(true);",
                "VSYNC_WR_DV_REG_BITS(VPU_HDMI_FMT_CTRL, 1, 4, 1);\n"
                "dv_hdmi_dither_on = true;"), expected_failure=True)
            run("read outside DV lock", dv_helper=helper.replace(
                "old = READ_VPP_REG(VPU_HDMI_FMT_CTRL);",
                "spin_unlock_irqrestore(&dv_hdmi_fmt_lock, flags);\n"
                "old = READ_VPP_REG(VPU_HDMI_FMT_CTRL);\n"
                "spin_lock_irqsave(&dv_hdmi_fmt_lock, flags);"),
                expected_failure=True)
            run("HDMI does not share lock", dv_enabled=False, expected_failure=True)
            run("stop depends on changed setting", dv_helper=helper.replace(
                "!enable && !dv_hdmi_dither_on",
                "!enable && !xbmc_dv_deep_color"), expected_failure=True)


if __name__ == "__main__":
    main()
