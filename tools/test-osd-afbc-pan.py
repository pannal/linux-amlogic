#!/usr/bin/env python3
"""Exercise framebuffer pans against AFBC flips at the first unlock of osd_lock.

Use the driver's pan, flip, disable and geometry code with modeled register
writes. The competing flip runs synchronously at unlock, without timing sleeps.
This tests software ordering, not physical scanout or SError delivery.
"""
import argparse
from pathlib import Path
import re
import runpy

fixture = runpy.run_path(str(Path(__file__).with_name("test-osd-afbc-queued-flips.py")))
OSD = fixture["OSD"]
function = fixture["function"]
run = fixture["run"]

PRELUDE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
enum { OSD1, HW_OSD_COUNT };
enum { REVERSE_FALSE, REVERSE_Y, REVERSE_TRUE, REVERSE_MAX };
enum { MALI_AFBC = 1, OSD_HIGH_ONE, SUPER_BLOCK_ASPECT = 4, COLOR_INDEX_32_ABGR = 0,
       ENABLE = 1, DISABLE = 0, SCAN_MODE_INTERLACE = 2 };
struct color_bit_define_s { int dummy; } default_color_format_array[1];
static struct {
  struct { u32 afbc_type, osd_ver; } osd_meson_dev;
  struct {
    u32 enable, phy_addr, frame_width, frame_height, format, inter_format, afbc_start, out_addr_id;
  } osd_afbcd[1];
  struct { u32 x_start, x_end, y_start, y_end; } pandata[1], dispdata[1], free_src_data[1];
  struct { u32 x, y, w, h; } src_data[1];
  struct { void (*update_func)(u32); } reg[HW_REG_INDEX_MAX];
  const struct color_bit_define_s *color_info[1];
  u32 osd_reverse[1], osd_fps_start[1], osd_fps[1], gbl_alpha[1], hw_rdma_en;
  u32 reg_status_save4, scan_mode[1], free_scale_enable[1], osd_use_latch[1], updated[1];
} osd_hw;
static bool held, inject, suspend_flag;
static u32 osd_afbc_scanout_replayed;
static void after_unlock(void);
#define spin_lock_irqsave(l,f) do { assert(!held); held = true; } while (0)
#define spin_unlock_irqrestore(l,f) do { assert(held); held = false; after_unlock(); } while (0)
#define get_output_device_id(x) 0
#define ALIGN(x,y) (((x)+(y)-1)&~((y)-1))
#define WRITE_ONCE(x,y) ((x)=(y))
#define smp_wmb()
#define osd_rdma_reset_count() 0
#define osd_afbc_scanout_seq_queued(x) 0
#define osd_log_dbg2(...)
#define osd_mali_afbc_start()
#define VSYNCOSD_RD_MPEG_REG(x) 0
#define VSYNCOSD_WR_MPEG_REG_BITS(...)
#define VSYNCOSD_WR_MPEG_REG(r,v) do { assert(held); regs[r] = (v); } while (0)
#define CONFIG_AMLOGIC_MEDIA_FB_OSD_VSYNC_RDMA 1
enum { IGNORE, HEIGHT, Y_START, Y_END, HEADER, LINEAR_Y, COUNT };
static u32 regs[COUNT];
"""

TESTS = r"""
static u32 height, address;

static void flip(void)
{
  address += 0x100000;
  assert(osd_afbc_scanout_flip(OSD1, address, height == 1080 ? 1920 : 3840,
                               height, SUPER_BLOCK_ASPECT, REVERSE_Y) == 0);
}

static void after_unlock(void)
{
  if (inject) {
    inject = false;
    flip();
  }
}

static void noop(u32 index) { assert(held); }

static void setup(void)
{
  memset(&osd_hw, 0, sizeof(osd_hw));
  memset(osd_afbc_scanout, 0, sizeof(osd_afbc_scanout));
  memset(regs, 0, sizeof(regs));
  for (int i = 0; i < HW_REG_INDEX_MAX; ++i)
    osd_hw.reg[i].update_func = noop;
  osd_hw.reg[DISP_GEOMETRY].update_func = osd_basic_update_disp_geometry;
  osd_hw.osd_meson_dev.osd_ver = OSD_HIGH_ONE;
  osd_hw.osd_meson_dev.afbc_type = MALI_AFBC;
  osd_hw.hw_rdma_en = 1;
  osd_hw.pandata[0].y_end = height - 1;
  osd_hw.pandata[0].x_end = (height == 1080 ? 1920 : 3840) - 1;
}

static void check_flip(void)
{
  assert(!held && !inject);
  assert(osd_afbc_scanout[0].active && !osd_afbc_scanout[0].disable_on_pan);
  assert(regs[HEADER] == address && regs[HEIGHT] == height);
  assert(regs[Y_START] == 0 && regs[Y_END] == height - 1);
  assert(osd_afbc_scanout[0].yoffset == height);
  osd_afbc_scanout_disable(OSD1);
  assert(!osd_afbc_scanout[0].active && !held);
  assert(osd_hw.src_data[0].y == height);
  assert(regs[LINEAR_Y] == (height | ((height * 2 - 1) << 16)));
}

int main(void)
{
  for (height = 1080; height <= 2160; height *= 2) {
    setup();
    inject = true; /* A flip arrives while panning the linear buffer. */
    osd_pan_display_hw(OSD1, 0, height);
    check_flip();

    setup();
    flip();
    osd_afbc_scanout_disable_on_pan(OSD1);
    inject = true; /* The old pan must finish before the new flip. */
    osd_pan_display_hw(OSD1, 0, height);
    check_flip();

    setup();
    flip();
    osd_afbc_scanout_disable_on_pan(OSD1);
    flip(); /* Cancels the pending disable before the linear pan arrives. */
    osd_pan_display_hw(OSD1, 0, height);
    check_flip();

    setup();
    flip();
    osd_afbc_scanout_disable_on_pan(OSD1);
    osd_pan_display_hw(OSD1, 0, height);
    assert(!held && !osd_afbc_scanout[0].active && osd_hw.src_data[0].y == height);

    setup();
    osd_afbc_scanout[0].hidden = true;
    osd_afbc_scanout[0].alpha = 0xff;
    osd_pan_display_hw(OSD1, 0, 0);
    assert(!held && !osd_afbc_scanout[0].hidden && osd_hw.gbl_alpha[0] == 0xff);

    setup();
    osd_hw.src_data[0].h = height;
    add_to_update_list(OSD1, DISP_GEOMETRY);
    assert(!held && regs[LINEAR_Y] == ((height - 1) << 16));

    setup();
    osd_hw.hw_rdma_en = 0;
    osd_pan_display_hw(OSD1, 0, height);
    assert(!held && osd_hw.updated[0] == (1 << DISP_GEOMETRY) && !regs[LINEAR_Y]);
    osd_hw.updated[0] = 0;
    osd_hw.osd_use_latch[0] = true;
    osd_pan_display_hw(OSD1, 0, 0);
    assert(!held && !osd_hw.updated[0] && regs[LINEAR_Y] == ((height - 1) << 16));
  }
  puts("PASS 1080p and 2160p pan/flip ordering, offset restore, disable, deferred and latch updates");
}
"""


def harness():
    src = (OSD / "osd_hw.c").read_text()
    defs = (OSD / "osd_hw_def.h").read_text()
    updates = defs[defs.index("};", defs.index("static update_func_t")) + 2:defs.rindex("#endif")]
    plane = src[src.index("static struct {", src.index("/* AFBC scanout session:")):
                src.index("/* An RDMA restart drops")]
    geometry = function(src, "static void osd_basic_update_disp_geometry(u32 index)\n{")
    fields = sorted(set(re.findall(r"(?:osd_reg->|hw_osd_reg_array\[index\]\.)(\w+)", geometry)))
    registers = "struct hw_osd_reg_s { u32 " + ", ".join(fields) + r"""; } hw_osd_reg_array[1] = {{
        .afbc_buffer_hight_s = HEIGHT, .afbc_boundings_box_y_start_s = Y_START,
        .afbc_boundings_box_y_end_s = Y_END, .afbc_header_buf_addr_low_s = HEADER,
        .osd_blk0_cfg_w2 = LINEAR_Y }};
    """
    indices = function((OSD / "osd.h").read_text(), "enum hw_reg_index_e {") + ";"
    start = src.index("static void osd_afbc_scanout_apply(u32 index)\n{")
    last = function(src, "void osd_afbc_scanout_disable_on_pan(")
    scanout = src[start:src.index(last, start) + len(last)]
    return "\n".join([indices, PRELUDE, updates, registers, plane, geometry,
                      function(src, "static void osd_afbc_scanout_set_hidden("),
                      function(src, "void osd_afbc_scanout_unhide("), scanout,
                      function(src, "void osd_pan_display_hw("), TESTS])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--negative-controls", action="store_true")
    args = parser.parse_args()
    source = harness()
    run(source)
    if args.negative_controls:
        # Reopen each original gap independently. A competing flip is
        # injected at the first unlock, even on the ordinary success path.
        for point, label in (("if (xoffset !=", "linear geometry"),
                             ("osd_afbc_scanout_disable_locked(index);", "pending disable")):
            pan = function(source, "void osd_pan_display_hw(")
            assert pan.count(point) == 1
            unlocked = pan.replace(point, "spin_unlock_irqrestore(&osd_lock, flags); "
                                    "spin_lock_irqsave(&osd_lock, flags); " + point)
            mutant = source.replace(pan, unlocked)
            for height in (1080, 2160):
                run(mutant.replace("height = 1080;", f"height = {height};"), negative=True)
                print("Rejected negative control:", label, height)


if __name__ == "__main__":
    main()
