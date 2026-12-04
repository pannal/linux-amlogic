#!/usr/bin/env python3
"""Exercise production HDMI attribute handling with a host modeset stub.

No kernel build, DV transport emulation or hardware verification is performed.
"""
from pathlib import Path
import argparse
import os
import re
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[2])
root = parser.parse_args().source_root
main = (root / 'drivers/amlogic/media/vout/hdmitx/hdmi_tx_20/hdmi_tx_main.c').read_text()
common = (root / 'drivers/amlogic/media/vout/hdmitx/hdmi_common/hdmi_parameters.c').read_text()
strings = (root / 'lib/string.c').read_text()


def function(source, signature):
    start = source.index(signature)
    end = source.index('\n}', start) + 2
    return source[start:end] + '\n'


tables = common[common.index('static struct parse_cd parse_cd_[]'):
                common.index('const char *hdmi_get_str_cd')]
production = function(strings, 'bool sysfs_streq(') + tables
production += function(common, 'static void hdmi_parse_attr(')
budget = re.search(r'#define HDMITX_MAX_TMDS_KHZ[^\n]*\n', main).group(0)
budget += function(main, 'static unsigned int hdmitx_tmds_khz(')
budget += function(main, 'static unsigned int hdmitx_max_tmds_khz(')
store = function(main, 'ssize_t store_attr(')
preamble = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>
enum hdmi_color_space { COLORSPACE_RGB444, COLORSPACE_YUV422, COLORSPACE_YUV444, COLORSPACE_YUV420 };
enum hdmi_color_depth { COLORDEPTH_24B=4, COLORDEPTH_30B, COLORDEPTH_36B, COLORDEPTH_48B };
enum { COLORRANGE_LIM, COLORRANGE_FUL };
struct parse_cd { int cd; const char *name; };
struct parse_cs { int cs; const char *name; };
struct parse_cr { int cr; const char *name; };
struct hdmi_format_para { int cs, cd, cr; unsigned int tmds_clk; };
struct device { int unused; };
struct device_attribute { int unused; };
static struct hdmi_format_para para;
#define BIT(n) (1U << (n))
enum { HDMI_Unknown = 0, HDMITX_VIC420_OFFSET = 0x100, HDMITX_VIC420_FAKE_OFFSET = 0x200 };
struct hdmitx_dev { char fmt_attr[16]; struct hdmi_format_para *para;
    int ready, edid_parsing, cur_VIC; struct rx_cap { unsigned native_Mode;
    unsigned char Max_TMDS_Clock1; unsigned Max_TMDS_Clock2; } rxcap; };
static bool hdmitx_native_dv_tunnel(const struct hdmitx_dev *dev) { return false; }
static struct hdmitx_dev hdmitx_device = { .para=&para };
static int setclk_mutex, lock_depth, modesets, checks, failures;
static int output_cs, output_cd;
static char applied_attr[16];
#define CHECK(x) do { checks++; if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); failures++; } } while (0)
static void mutex_lock(int *lock) { (void)lock; assert(lock_depth++ == 0); }
static void mutex_unlock(int *lock) { (void)lock; assert(--lock_depth == 0); }
'''
modeset = r'''
/* Exercise the real parser, stopping before EOTF, bandwidth and hardware policy. */
static int set_disp_mode_auto_locked(void) {
    assert(lock_depth == 1);
    modesets++;
    memcpy(applied_attr, hdmitx_device.fmt_attr, sizeof(applied_attr));
    hdmi_parse_attr(&para, hdmitx_device.fmt_attr);
    output_cs = para.cs;
    output_cd = para.cd;
    return 0;
}
'''
cases = r'''
static void write_attr(const char *value) {
    CHECK(store_attr(NULL, NULL, value, strlen(value)) == (ssize_t)strlen(value));
    CHECK(lock_depth == 0);
}
/* HDMI 2.0 TMDS character rate: 4:2:2 uses 24-bit pixels, 4:2:0 halves. */
static unsigned link_khz(unsigned khz, int cs, int cd) {
    unsigned bits = cd == COLORDEPTH_30B ? 30 : cd == COLORDEPTH_36B ? 36 :
                    cd == COLORDEPTH_48B ? 48 : 24;
    if (cs == COLORSPACE_YUV422)
        return khz;
    return khz * bits / (cs == COLORSPACE_YUV420 ? 48 : 24);
}
int main(void) {
    const char *formats[] = {"rgb", "422", "444", "420"};
    int expected[] = {COLORSPACE_RGB444, COLORSPACE_YUV422, COLORSPACE_YUV444, COLORSPACE_YUV420};
    const char *depths[] = {"8bit", "10bit", "12bit", "16bit"};
    char value[32], saved[16];
    int cs, depth, comma, repeat;
    for (cs=0; cs<4; cs++) for (depth=0; depth<4; depth++) for (comma=0; comma<2; comma++) {
        snprintf(value, sizeof(value), "%s%s,%s", comma ? "," : "", formats[cs], depths[depth]);
        modesets=0;
        write_attr(value);
        CHECK(para.cs == expected[cs]);
        CHECK(modesets == 0);
        memcpy(saved, hdmitx_device.fmt_attr, sizeof(saved));
        for (repeat=0; repeat<3; repeat++) {
            write_attr(repeat == 1 ? "now\n" : "now");
            CHECK(output_cs == expected[cs]);
            CHECK(output_cd == COLORDEPTH_24B + depth);
            CHECK(!memcmp(saved, hdmitx_device.fmt_attr, sizeof(saved)));
            CHECK(!memcmp(saved, applied_attr, sizeof(saved)));
        }
        CHECK(modesets == 3);
        snprintf(value, sizeof(value), "%s%s,%s,now", comma ? "," : "", formats[cs], depths[depth]);
        write_attr(value);
        CHECK(modesets == 4);
        CHECK(output_cs == expected[cs]);
        CHECK(output_cd == COLORDEPTH_24B + depth);
        CHECK(strstr(applied_attr, "now") == NULL);
        CHECK(strstr(hdmitx_device.fmt_attr, "now") == NULL);
    }
    /* All-Auto must be able to clear a previous explicit setting. */
    write_attr("444,12bit,now");
    write_attr(",now\n");
    CHECK(output_cs == COLORSPACE_YUV422);
    CHECK(output_cd == COLORDEPTH_24B);
    CHECK(strstr(hdmitx_device.fmt_attr, "444") == NULL);
    write_attr("now");
    CHECK(output_cs == COLORSPACE_YUV422);
    write_attr("rgb,16bit,now");
    write_attr(",");
    CHECK(para.cs == COLORSPACE_YUV422);
    write_attr("now");
    CHECK(output_cs == COLORSPACE_YUV422 && output_cd == COLORDEPTH_24B);
    /* Depth-only selection keeps Auto chroma, including on refresh. */
    write_attr(",10bit,now");
    write_attr("now\n");
    CHECK(output_cs == COLORSPACE_YUV422 && output_cd == COLORDEPTH_30B);
    /* Explicit chroma with Auto depth uses the native and VS10 spellings. */
    for (cs=0; cs<4; cs++) {
        snprintf(value, sizeof(value), ",%s,", formats[cs]);
        write_attr(value);
        CHECK(para.cs == expected[cs]);
        write_attr("now\n");
        CHECK(output_cs == expected[cs] && output_cd == COLORDEPTH_24B);
        snprintf(value, sizeof(value), "%s,now\n", formats[cs]);
        write_attr(value);
        CHECK(output_cs == expected[cs] && output_cd == COLORDEPTH_24B);
    }
    /* Retain existing bounded-copy behavior on long input. */
    write_attr("444,12bit,limit,xxxxxxxxxxxxxxxx");
    CHECK(hdmitx_device.fmt_attr[15] == '\0');
    CHECK(para.cs == COLORSPACE_YUV444);
    /* Changing a preference without modesetting must preserve constrained scanout. */
    hdmitx_device.ready = hdmitx_device.edid_parsing = 1;
    hdmitx_device.cur_VIC = HDMITX_VIC420_OFFSET + 102;
    hdmitx_device.rxcap.native_Mode = BIT(4);
    para.cs = COLORSPACE_YUV420;
    write_attr(",422,12bit");
    CHECK(para.cs == COLORSPACE_YUV420 && !strcmp(hdmitx_device.fmt_attr, ",422,12bit"));
    hdmitx_device.cur_VIC = 16;
    hdmitx_device.rxcap.native_Mode = 0;
    para.cs = COLORSPACE_RGB444;
    write_attr(",422,12bit");
    CHECK(para.cs == COLORSPACE_RGB444);
    hdmitx_device.rxcap.native_Mode = BIT(4);
    write_attr(",422,12bit");
    CHECK(para.cs == COLORSPACE_YUV422);
    /* Nor may it preview a colour that the active timing cannot carry at
     * the active depth: 600 MHz TX, or a lower receiver limit (x5 MHz). */
    {
        const unsigned clocks[] = {594000, 297000, 148500};
        const int actives[] = {COLORSPACE_YUV422, COLORSPACE_YUV444, COLORSPACE_RGB444};
        const struct { unsigned char c1; unsigned c2; int edid; } sinks[] = {
            {68, 120, 1}, {68, 90, 1}, {68, 0, 1}, {60, 0, 1}, {0, 0, 1}, {68, 0, 0}};
        const char *chroma[] = {"", "rgb", "422", "444", "420"};
        const int requests[] = {COLORSPACE_YUV422, COLORSPACE_RGB444, COLORSPACE_YUV422,
                                COLORSPACE_YUV444, COLORSPACE_YUV420};
        int k, s, a, d, r, x, kept = 0, previewed = 0;

        for (k = 0; k < 3; k++) for (s = 0; s < 6; s++) for (a = 0; a < 3; a++)
        for (d = 0; d < 3; d++) for (r = 0; r < 5; r++) for (x = 0; x < 5; x++) {
            unsigned rx = (sinks[s].c2 ? sinks[s].c2 : sinks[s].c1) * 5000;
            unsigned limit = sinks[s].edid && rx && rx < 600000 ? rx : 600000;
            int depth_now = COLORDEPTH_24B + d, want;

            hdmitx_device.ready = 1;
            hdmitx_device.edid_parsing = sinks[s].edid;
            hdmitx_device.cur_VIC = 97;
            hdmitx_device.rxcap.native_Mode = BIT(4) | BIT(5);
            hdmitx_device.rxcap.Max_TMDS_Clock1 = sinks[s].c1;
            hdmitx_device.rxcap.Max_TMDS_Clock2 = sinks[s].c2;
            para.tmds_clk = clocks[k];
            para.cs = actives[a];
            para.cd = depth_now;
            snprintf(value, sizeof(value), ",%s,%s", chroma[r], x ? depths[x - 1] : "");
            want = link_khz(clocks[k], requests[r], depth_now) > limit ? actives[a] : requests[r];
            modesets = 0;
            write_attr(value);
            CHECK(para.cs == want && para.cd == depth_now && modesets == 0);
            CHECK(!strcmp(hdmitx_device.fmt_attr, value));
            kept += want != requests[r];
            previewed += want == requests[r];
        }
        CHECK(kept > 0 && previewed > 0);
        /* Before a modeset there is no active timing to protect. */
        hdmitx_device.ready = 0;
        para.cs = COLORSPACE_YUV422;
        para.cd = COLORDEPTH_36B;
        para.tmds_clk = 594000;
        write_attr(",444,12bit");
        CHECK(para.cs == COLORSPACE_YUV444);
    }
    printf("%d attribute checks, %d failures\n", checks, failures);
    return failures != 0;
}
'''
with tempfile.TemporaryDirectory(prefix='hdmitx-attr-') as tmp:
    src = Path(tmp) / 'test.c'
    binary = Path(tmp) / 'test'
    src.write_text(preamble + production + budget + modeset + store + cases)
    subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu99', '-Wall', '-Wextra',
                    '-Wno-unused-parameter', '-Wno-sign-compare',
                    '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                    '-o', str(binary), str(src)], check=True)
    subprocess.run([str(binary)], check=True)
