#!/usr/bin/env python3
"""Check G12 HPLL v1 tuning with a register recorder, independent of physical lock."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
inc = root / 'include/linux/amlogic/media/vout/hdmi_tx'
hw = root / 'drivers/amlogic/media/vout/hdmitx/hdmi_tx_20/hw'
source = (hw / 'hw_g12a.c').read_text()
common = (inc / 'hdmi_common.h').read_text()


def section(text, start, end):
    pos = text.index(start)
    return text[pos:text.index(end, pos)]


types = section(common, '#define HDMITX_VIC420_OFFSET', '/* Refer to http')
types += section(common, 'enum hdmi_vic {', 'enum hdmi_color_range')
types += '\n'.join(re.findall('^#define MESON_CPU_ID_.*',
                              (inc / 'hdmi_tx_module.h').read_text(), re.M)) + '\n'
pll = section(source, 'static bool set_hpll_hclk_v1(', 'static bool set_hpll_hclk_v2(')
select = section(source, 'case 5940000:', 'case 5850000:')
select = section(select, 'if (set_hpll_hclk_v1(', 'if (set_hpll_hclk_v2(')
fixture = r"""
#include <stdbool.h>
#include <stdio.h>
#include <assert.h>
struct format { unsigned vic, cs; } fmt;
struct hdmitx_dev { unsigned chip_type; struct format *para; } dev = {0, &fmt};
static unsigned regs[7], vendor;
#define get_hdmitx_device() (&dev)
#define hdmitx_find_vendor_6g(hdev) vendor
#define hd_write_reg(r, v) (regs[r] = (v))
#define hd_set_reg_bits(...) ((void)0)
#define hd_read_reg(r) (3u << 30)
#define WAIT_FOR_PLL_LOCKED(r) ((void)0)
#define pr_info(...) ((void)0)
"""
fixture += ''.join(f'#define P_HHI_HDMI_PLL_CNTL{i} {i}\n' for i in range(7))
fixture += re.search('^#define HPLL_5940M_FRAC_1001 .*\n', source, re.M).group()
fixture += types + pll
fixture += 'static void program(int frac_rate) { do { ' + select + ' } while (0); }'
fixture += r"""
int main(void)
{
    const unsigned chips[] = {MESON_CPU_ID_G12A, MESON_CPU_ID_G12B,
                              MESON_CPU_ID_SM1, MESON_CPU_ID_TM2};
    unsigned runs = 0;
    for (unsigned i = 0; i < sizeof(chips)/sizeof(*chips); i++)
    for (vendor = 0; vendor <= 1; vendor++)
    for (unsigned v = 0; v < HDMI_VIC_END; v++)
    for (unsigned c = 0; c < COLORSPACE_RESERVED; c++)
    for (unsigned frac = 0; frac <= 1; frac++) {
        dev.chip_type = chips[i];
        fmt.vic = v;
        fmt.cs = c;
        regs[1] = regs[3] = regs[4] = 0;
        program(frac);
        /* Fractional 4096 modes retain the 4.9 default. */
        bool high = c != COLORSPACE_YUV420 &&
            (v == 96 || v == 97 || v == 106 || v == 107 ||
             (!frac && (v == 101 || v == 102)));
        assert(regs[1] == (frac ? 0x8168 : 0x10000));
        assert(regs[3] == (high || frac ? 0x6a685c00 : 0x6a68dc00));
        assert(regs[4] == (high ? 0x11551293 : frac ? 0x44331290 : 0x65771290));
        runs++;
    }
    printf("PASS %u G12 HPLL v1 register selections\n", runs);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'test'
    subprocess.run([os.environ.get('HOSTCC', 'cc'), '-std=c99', '-Wall', '-Werror',
                    '-x', 'c', '-', '-o', exe], input=fixture, text=True, check=True)
    subprocess.run([exe], check=True)
