#!/usr/bin/env python3
"""Check the hdmi_hdr_status label for each DRM transfer/colour pair."""
import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--negative-controls", action="store_true")
args = parser.parse_args()
MAIN = (ROOT / "drivers/amlogic/media/vout/hdmitx/hdmi_tx_20/hdmi_tx_main.c").read_text()
FUNC = re.search(r"static ssize_t show_hdmi_hdr_status\(.*?\n}\n", MAIN, re.S).group(0)

PRELUDE = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define PAGE_SIZE 4096
typedef long ssize_t_;
#define ssize_t ssize_t_
struct device; struct device_attribute;
enum { T_BT709 = 1, T_BT2020_10 = 14, T_SMPTE_ST_2084 = 16, T_HLG = 18 };
enum { C_BT709 = 1, C_BT2020 = 9 };
enum { EOTF_T_NULL, EOTF_T_DOLBYVISION, EOTF_T_LL_MODE };
struct hdmitx_dev { int hdr10plus_feature, hdmi_current_eotf_type,
	hdr_transfer_feature, hdr_color_feature; };
static struct hdmitx_dev hdmitx_device;
static int hdr_status_pos;
"""
MAIN_C = r"""
static const char *label(int pos, int tf, int cf)
{
	static char buf[PAGE_SIZE];
	memset(buf, 0, sizeof(buf));
	hdr_status_pos = pos;
	hdmitx_device.hdr_transfer_feature = tf;
	hdmitx_device.hdr_color_feature = cf;
	show_hdmi_hdr_status(0, 0, buf);
	return buf;
}
int main(void)
{
	assert(!strcmp(label(1, T_SMPTE_ST_2084, C_BT2020), "HDR10-GAMMA_ST2084"));
	assert(!strcmp(label(1, T_SMPTE_ST_2084, C_BT709), "HDR10-others"));
	assert(!strcmp(label(1, T_HLG, C_BT2020), "HDR10-GAMMA_HLG"));
	/* BT.2020 SDR (hdr mode 4, SDR EOTF) is not HLG. */
	assert(!strcmp(label(1, T_BT2020_10, C_BT2020), "SDR"));
	assert(!strcmp(label(1, T_BT709, C_BT709), "SDR"));
	assert(!strcmp(label(0, T_HLG, C_BT2020), "SDR"));
	return 0;
}
"""


def run(func, name):
    with tempfile.TemporaryDirectory(prefix="hdr-status-") as tmp:
        c = Path(tmp) / (name + ".c")
        c.write_text(PRELUDE + func + MAIN_C)
        subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-variable",
                        "-fsanitize=address,undefined", str(c), "-o", str(c)[:-2]],
                       check=True)
        return subprocess.run([str(c)[:-2]], capture_output=True).returncode == 0


assert "(hdev->hdr_transfer_feature == T_BT2020_10) ||" not in FUNC
assert run(FUNC, "production"), "production labels"
print("PASS: BT.2020 SDR reports SDR; ST2084/HLG/others labels unchanged")
if args.negative_controls:
    legacy = FUNC.replace("(hdev->hdr_transfer_feature == T_HLG)",
                          "((hdev->hdr_transfer_feature == T_BT2020_10) ||\n"
                          "\t\t    (hdev->hdr_transfer_feature == T_HLG))")
    assert legacy != FUNC and not run(legacy, "legacy"), "legacy label not rejected"
    nohlg = FUNC.replace("== T_HLG", "== -1")
    assert nohlg != FUNC and not run(nohlg, "nohlg"), "missing HLG not rejected"
    print("PASS: legacy BT2020-10-as-HLG and dropped-HLG controls fail")
