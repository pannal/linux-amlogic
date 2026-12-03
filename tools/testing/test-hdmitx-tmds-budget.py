#!/usr/bin/env python3
"""Check the HDMI TX TMDS budget with the production colour policy.

The real set_disp_mode_auto colour section, hdmitx_read_current_para and
is_cur_tmds_div40 run on the host twice: as they are, and with the budget
step, the Dolby Vision 4:4:4 tunnel fallback and the Dolby Vision VIC choice
taken out. The second is_cur_tmds_div40 has no lookup of the programmed colour.
The matrix of timings, mode names with and without 420, attr spellings, receiver
limits and Dolby Vision states only varies the inputs of these claims. The AVI
colour of the low-latency VSIF must match the modeset. No kernel build, hardware,
audio or Dolby Vision transport is exercised.
"""
from itertools import product
from pathlib import Path
import argparse
import os
import re
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[2])
root = parser.parse_args().source_root
tx = root / 'drivers/amlogic/media/vout/hdmitx'
main = (tx / 'hdmi_tx_20/hdmi_tx_main.c').read_text()
params = (tx / 'hdmi_common/hdmi_parameters.c').read_text()
inc = root / 'include/linux/amlogic/media/vout'
common = (inc / 'hdmi_tx/hdmi_common.h').read_text()
vinfo = (inc / 'vinfo.h').read_text()


def section(source, start, end):
    begin = source.index(start)
    return source[begin:source.index(end, begin)]


def function(source, signature):
    """The definition, not a forward declaration, of a function."""
    begin = re.search(re.escape(signature) + r'[^;{]*\)\n\{', source).start()
    return source[begin:source.index('\n}', begin) + 2] + '\n'


BUDGET_CALL = '\t\thdmitx_fit_tmds_budget(hdev);\n'
TUNNEL_FIT = 'hdmitx_fit_dv_tunnel(hdev, hdev->hdmi_current_tunnel_mode)'
TUNNEL_VIC = 'vic = hdmitx_dv_tunnel_vic(hdev, vic);'


def without_budget(code):
    assert code.count(BUDGET_CALL) == 1, 'the TMDS budget call moved'
    return (code.replace(BUDGET_CALL, '').replace(TUNNEL_VIC, '')
            .replace(TUNNEL_FIT, 'hdev->hdmi_current_tunnel_mode'))


# Every ordinary path that fits the EDID colour must also fit the budget.
edid_fits = re.findall(r'hdmitx_apply_edid_color\(hdev,[^\n]*\n([^\n]*\n)', main)
assert len(edid_fits) == 3 and all(line == BUDGET_CALL for line in edid_fits), edid_fits

types = section(common, '#define HDMITX_VIC420_OFFSET', '/* Refer to')
types += section(common, 'enum hdmi_vic {', 'struct hdmi_cea_timing')
types += section(common, 'enum hdmi_color_depth {', 'enum hdmi_3d_type')
types += section(common, 'struct parse_cd {', '/* Refer CEA861-D')
types += section(vinfo, 'enum eotf_type {', '};') + '};\n'
types += section(vinfo, 'enum mode_type {', '};') + '};\n'
parse = section(params, 'static struct parse_cd parse_cd_[]', 'const char *hdmi_get_str_cd')
parse += function(params, 'static void hdmi_parse_attr(')
helpers = section(main, 'static bool hdmitx_native_dv_tunnel(', 'static  int  set_disp_mode(')
modeset = section(main, 'pr_info("set_disp_mode_auto - eotf', 'hdmitx_pre_display_init();')
assert modeset.count(TUNNEL_FIT) == 1 and modeset.count('hdmi_current_tunnel_mode') == 2, \
    'the modeset reads the tunnel besides the fitted one and the log'
assert modeset.count(TUNNEL_VIC) == 1, 'the Dolby Vision VIC choice moved'
ll_vsif = section(section(main, 'void hdmitx_set_vsif_pkt(enum eotf_type type,\n', '\n}\n'),
                  '/*Dolby Vision low-latency case*/', '/*SDR case*/')
ll_vsif = ll_vsif[ll_vsif.index('else if'):].replace('else if', 'if', 1)
read_para = function(main, 'static void hdmitx_read_current_para(')
div40 = function(main, 'static bool is_cur_tmds_div40(')
# The baseline always derives the colour from attr, as before the budget.
div40_old, n = re.subn(r'\t/\* EDID and TMDS budget rules[^/]*\*/\n\tif \(programmed\) \{\n'
                       r'(?:\t\t[^\n]*\n)*?\t\}\n', '', div40)
assert n == 1, 'the programmed colour lookup moved'
# DV and HDR packet updates rewrite hdev->para under edid_spinlock, possibly
# in IRQ context: the programmed colour must be read under that lock.
lock = div40.index('\t\tspin_lock_irqsave(&hdev->edid_spinlock, flags);\n')
unlock = div40.index('\t\tspin_unlock_irqrestore(&hdev->edid_spinlock, flags);\n', lock)
para_reads = [m.start() for m in re.finditer(r'hdev->para\b', div40)]
assert para_reads and all(lock < r < unlock for r in para_reads), \
    'is_cur_tmds_div40 reads hdev->para outside edid_spinlock'

# Pixel clocks in kHz, as in hdmi_parameters.c. 4:2:0 records share them.
TIMINGS = [('2160p60hz', 97, 594000), ('2160p50hz', 96, 594000), ('2160p30hz', 95, 297000),
           ('2160p25hz', 94, 297000), ('2160p24hz', 93, 297000), ('smpte60hz', 102, 594000),
           ('smpte24hz', 98, 297000), ('1080p120hz', 63, 297000), ('1080p60hz', 16, 148500),
           ('1080p24hz', 32, 74250), ('720p60hz', 4, 74250)]
Y420 = {96, 97, 101, 102, 106, 107}
CS = {'': None, 'rgb': 0, '422': 1, '444': 2, '420': 3}
ATTRS = [',%s,%s' % (cs, cd) for cs, cd in product(CS, ['', '8bit', '10bit', '12bit', '16bit'])]
# Once more with a 420 mode name: a 2160p50/60 mode set without a colour in attr gets that
# suffix, and keeps it when attr changes.
NAME420 = len(ATTRS)
ATTRS += ATTRS
# edid, native_Mode, Max_TMDS_Clock1, Max_TMDS_Clock2 (x5 MHz), deep color, listing:
# 0 = base VICs, 1 = 4:2:0 capability map, 2 = 4:2:0 only at 2160p50/60; listed_khz.
SINKS = [
    ('HDMI 2.0, 600 MHz, 4:2:0 map', 1, 0x30, 68, 120, 0x38, 1, 594000),
    ('HDMI 2.0, 600 MHz, Y420VDB', 1, 0x30, 68, 120, 0x38, 2, 594000),
    ('HDMI 2.0, 600 MHz, no 4:2:0', 1, 0x30, 68, 120, 0x38, 0, 594000),
    ('HDMI 2.0, 450 MHz', 1, 0x30, 68, 90, 0x38, 1, 594000),
    ('HDMI 2.0 port at 340 MHz', 1, 0x30, 68, 0, 0x38, 2, 297000),
    ('HDMI 1.4, 300 MHz', 1, 0x30, 60, 0, 0x38, 0, 297000),
    ('HDMI 1.3, 165 MHz', 1, 0x30, 33, 0, 0x38, 0, 148500),
    ('no TMDS limit listed', 1, 0x30, 0, 0, 0x38, 1, 594000),
    ('no EDID', 0, 0x30, 68, 120, 0x38, 1, 594000),
    ('RGB only', 1, 0x00, 68, 120, 0x30, 0, 594000),
    ('4:4:4 without 4:2:2', 1, 0x20, 68, 120, 0x38, 0, 594000),
    ('10-bit at most', 1, 0x30, 68, 120, 0x18, 1, 594000),
]
# eotf, tunnel, xbmc_dv_non_ipt, xbmc_aml_linux_force_422, xbmc_dv_vp, native Dolby Vision
# tunnel. Kodi turns video processor 4 into 6 above 41 fps.
STATES = [('SDR/HDR', 'EOTF_T_NULL', 0, 0, 0, 0, False),
          ('VS10 4:2:2', 'EOTF_T_NULL', 0, 0, 1, 0, False),
          ('VS10 non-IPT', 'EOTF_T_DOLBYVISION', 'RGB_8BIT', 1, 0, 0, False),
          ('VS10 non-IPT, old LL 4:4:4', 'EOTF_T_LL_MODE', 'YUV444_10_12BIT', 1, 0, 0, False),
          ('DV-Std tunnel', 'EOTF_T_DOLBYVISION', 'RGB_8BIT', 0, 0, 0, True),
          ('DV-LL 4:2:2 tunnel', 'EOTF_T_LL_MODE', 'YUV422_BIT12', 0, 0, 3, True),
          ('DV-LL RGB tunnel', 'EOTF_T_LL_MODE', 'RGB_10_12BIT', 0, 0, 0, True),
          ('DV-LL 4:4:4 tunnel, VP 4', 'EOTF_T_LL_MODE', 'YUV444_10_12BIT', 0, 0, 4, True),
          ('DV-LL 4:4:4 tunnel, VP 6', 'EOTF_T_LL_MODE', 'YUV444_10_12BIT', 0, 0, 6, True)]

fixture = r"""
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
""" + types + r"""
typedef struct { int held; } spinlock_t;
static void lock_spin(spinlock_t *lock)
{
	if (lock->held++)
		fprintf(stderr, "edid_spinlock taken twice\n"), abort();
}
static void unlock_spin(spinlock_t *lock)
{
	if (--lock->held)
		fprintf(stderr, "edid_spinlock released while not held\n"), abort();
}
#define spin_lock_irqsave(lock, flags) ((flags) = 0UL, lock_spin(lock))
#define spin_unlock_irqrestore(lock, flags) ((void)(flags), unlock_spin(lock))
#define BIT(n) (1U << (n))
#define VIC_MAX_NUM 32
#define pr_info(...) ((void)0)
#define HF_IEEEOUI 0xc45dd8
struct dv_info { int ver, sup_10b_12b_444; };
struct rx_cap {
	unsigned int VIC[VIC_MAX_NUM], VIC_count, native_Mode, hf_ieeeoui;
	unsigned char Max_TMDS_Clock1, ColorDeepSupport;
	unsigned int Max_TMDS_Clock2, dc_30bit_420:1, dc_36bit_420:1;
	struct dv_info dv_info;
};
struct hdmi_format_para { enum hdmi_vic vic; char *name; enum hdmi_color_depth cd;
	enum hdmi_color_space cs; enum hdmi_color_range cr; unsigned int tmds_clk; };
struct hdmitx_dev;
struct hwop { void (*setpacket)(int type, unsigned char *db, unsigned char *hb);
	int (*cntlconfig)(struct hdmitx_dev *hdev, unsigned int cmd, unsigned int arg); };
struct hdmitx_dev { struct hwop hwop; struct rx_cap rxcap; struct hdmi_format_para *para; char fmt_attr[16];
	unsigned char edid_parsing; enum hdmi_vic cur_VIC; unsigned int div40, flag_3dfp;
	enum eotf_type hdmi_current_eotf_type; enum mode_type hdmi_current_tunnel_mode;
	spinlock_t edid_spinlock; };
struct vinfo_s { char *name; };
enum { HDMI_PACKET_VEND, HDMI_PACKET_DRM };
enum { CONF_AVI_BT2020, CONF_AVI_RGBYCC_INDIC, CONF_AVI_Q01, CONF_AVI_YQ01 };
enum { SET_AVI_BT2020, RGB_RANGE_LIM, YCC_RANGE_LIM };
static struct hdmitx_dev hdmitx_device;
static int avi_cs;
static void set_packet(int type, unsigned char *db, unsigned char *hb) { }
static int cntl_config(struct hdmitx_dev *hdev, unsigned int cmd, unsigned int arg)
{
	if (cmd == CONF_AVI_RGBYCC_INDIC)
		avi_cs = arg;
	return 0;
}
static bool xbmc_dv_non_ipt, xbmc_aml_linux_force_422;
static int xbmc_dv_vp;
static struct hdmi_format_para formats[2 * HDMITX_VIC420_OFFSET], tst_para;
static struct hdmi_format_para invalid = { .vic = HDMI_Unknown, .name = "invalid" };
static char names420[2 * HDMITX_VIC420_OFFSET][32];
static struct vinfo_s current_vinfo;
""" + parse + r"""
static bool has_y420(enum hdmi_vic vic)
{
	switch (vic & HDMITX_VIC_MASK) {
	case HDMI_3840x2160p50_16x9: case HDMI_3840x2160p60_16x9:
	case HDMI_4096x2160p50_256x135: case HDMI_4096x2160p60_256x135:
	case HDMI_3840x2160p50_64x27: case HDMI_3840x2160p60_64x27:
		return true;
	default:
		return false;
	}
}
static struct hdmi_format_para *hdmi_get_fmt_paras(enum hdmi_vic vic)
{
	if (vic != HDMI_Unknown && vic < 2 * HDMITX_VIC420_OFFSET && formats[vic].vic == vic)
		return &formats[vic];
	return &invalid;
}
/* all_fmt_paras lists base records first: a 420 name matches its base record. */
static struct hdmi_format_para *lookup(const char *name)
{
	int i;

	for (i = 1; i < 2 * HDMITX_VIC420_OFFSET; i++)
		if (formats[i].name && !strncmp(name, formats[i].name, strlen(formats[i].name)))
			return &formats[i];
	return &invalid;
}
static struct hdmi_format_para *finish(struct hdmi_format_para *para, const char *name,
				       const char *attr)
{
	hdmi_parse_attr(para, name);
	hdmi_parse_attr(para, attr);
	if (strstr(name, "420"))
		para->cs = COLORSPACE_YUV420;
	return para;
}
static struct hdmi_format_para *hdmi_get_fmt_name(const char *name, const char *attr)
{
	struct hdmi_format_para *para = finish(lookup(name), name, attr);

	return para->cs == COLORSPACE_YUV420 && !has_y420(para->vic) ? &invalid : para;
}
static struct hdmi_format_para *hdmi_tst_fmt_name(const char *name, const char *attr)
{
	tst_para = *lookup(name);
	finish(&tst_para, name, attr);
	if (tst_para.cs == COLORSPACE_YUV420 && !has_y420(tst_para.vic))
		tst_para = invalid;
	return &tst_para;
}
static enum hdmi_vic hdmitx_edid_vic_tab_map_vic(const char *name)
{
	enum hdmi_vic vic = lookup(name)->vic;

	return vic != HDMI_Unknown && strstr(name, "420") ? vic + HDMITX_VIC420_OFFSET : vic;
}
static struct vinfo_s *hdmitx_get_current_vinfo(void) { return &current_vinfo; }
""" + helpers

harness = r"""
static enum hdmi_vic run_modeset(struct hdmitx_dev *hdev, bool budget)
{
	char mode[32];
	enum hdmi_vic vic;
	struct hdmi_format_para *para;
	struct vinfo_s *info = &current_vinfo;

	snprintf(mode, sizeof(mode), "%s%s", info->name,
		 strstr(hdev->fmt_attr, "420") && !strstr(info->name, "420") ? "420" : "");
	para = hdmi_get_fmt_name(mode, hdev->fmt_attr);
	hdev->para = para;
	vic = hdmitx_edid_vic_tab_map_vic(mode);
	if (budget) {
		MODESET_PATCHED
	} else {
		MODESET_BASELINE
	}
	return vic;
}
/* The AVI colour of the low-latency VSIF, or -1 for another VSIF. */
static int ll_avi_cs(struct hdmitx_dev *hdev)
{
	unsigned char VEN_DB2[27], VEN_HB[3];
	enum eotf_type type = hdev->hdmi_current_eotf_type;
	enum mode_type tunnel_mode = hdev->hdmi_current_tunnel_mode;

	avi_cs = -1;
	LL_VSIF
	return avi_cs;
}
struct sink { int edid, native, c1, c2, deep, listing, listed_khz; };
struct state { int eotf, tunnel, non_ipt, force_422, vp; };
static const struct { char *name; enum hdmi_vic vic; unsigned int khz; } timings[] = { TIMINGS };
static const char *attrs[] = { ATTRS };
enum { FIRST_420_NAME = FIRST_420_INDEX };
static const struct sink sinks[] = { SINKS };
static const struct state states[] = { STATES };
#define N(a) (sizeof(a) / sizeof((a)[0]))

static void reset_formats(void)
{
	unsigned int i;

	memset(formats, 0, sizeof(formats));
	for (i = 0; i < N(timings); i++) {
		enum hdmi_vic vic = timings[i].vic, y420 = vic + HDMITX_VIC420_OFFSET;

		formats[vic] = (struct hdmi_format_para){ .vic = vic, .name = timings[i].name,
			.tmds_clk = timings[i].khz };
		if (!has_y420(vic))
			continue;
		snprintf(names420[y420], sizeof(names420[y420]), "%s420", timings[i].name);
		formats[y420] = (struct hdmi_format_para){ .vic = y420, .name = names420[y420],
			.tmds_clk = timings[i].khz };
	}
}
static void setup(struct hdmitx_dev *d, const struct sink *s, const struct state *st,
		  const char *attr, const char *mode)
{
	unsigned int i;
	struct rx_cap *rx = &d->rxcap;

	memset(d, 0, sizeof(*d));
	d->hwop.setpacket = set_packet;
	d->hwop.cntlconfig = cntl_config;
	hdmitx_device.hwop = d->hwop;
	reset_formats();
	d->edid_parsing = s->edid;
	rx->native_Mode = s->native;
	rx->Max_TMDS_Clock1 = s->c1;
	rx->Max_TMDS_Clock2 = s->c2;
	rx->ColorDeepSupport = s->deep;
	rx->hf_ieeeoui = s->c2 ? HF_IEEEOUI : 0;
	rx->dc_30bit_420 = rx->dc_36bit_420 = s->c2 != 0;
	rx->dv_info.ver = 2;
	rx->dv_info.sup_10b_12b_444 = 2;
	for (i = 0; i < N(timings) && rx->VIC_count + 2 <= VIC_MAX_NUM; i++) {
		enum hdmi_vic vic = timings[i].vic;
		bool y420 = has_y420(vic) && s->listing != 0;

		if (timings[i].khz <= s->listed_khz && !(y420 && s->listing == 2))
			rx->VIC[rx->VIC_count++] = vic;
		if (y420)
			rx->VIC[rx->VIC_count++] = vic + HDMITX_VIC420_OFFSET;
	}
	strncpy(d->fmt_attr, attr, sizeof(d->fmt_attr) - 1);
	d->hdmi_current_eotf_type = st->eotf;
	d->hdmi_current_tunnel_mode = st->tunnel;
	xbmc_dv_non_ipt = st->non_ipt;
	xbmc_aml_linux_force_422 = st->force_422;
	xbmc_dv_vp = st->vp;
	current_vinfo.name = (char *)mode;
}
int main(void)
{
	unsigned int t, a, s, st, programmed;
	struct hdmitx_dev d;

	for (t = 0; t < N(timings); t++)
	for (a = 0; a < N(attrs); a++)
	for (s = 0; s < N(sinks); s++)
	for (st = 0; st < N(states); st++) {
		struct hdmi_format_para before, after;
		enum hdmi_vic bvic, pvic;
		int ordinary, b0, p0, b1, p1;
		bool name420 = a >= FIRST_420_NAME;
		char name[32];

		if ((name420 || strstr(attrs[a], "420")) && !has_y420(timings[t].vic))
			continue;
		snprintf(name, sizeof(name), "%s%s", timings[t].name, name420 ? "420" : "");
		setup(&d, &sinks[s], &states[st], attrs[a], name);
		bvic = run_modeset(&d, false);
		before = *d.para;
		setup(&d, &sinks[s], &states[st], attrs[a], name);
		pvic = run_modeset(&d, true);
		after = *d.para;
		if (strcmp(d.fmt_attr, attrs[a]))
			return printf("fmt_attr changed for %s\n", attrs[a]), 1;
		printf("M %u %u %u %u %d %d %d %d %d %d %d %d\n", t, a, s, st, bvic, before.cs,
		       before.cd, pvic, after.cs, after.cd, after.vic, ll_avi_cs(&d));

		/* Scrambling of the programmed output, and of attr alone. */
		ordinary = !hdmitx_native_dv_tunnel(&d);
		d.cur_VIC = pvic;
		for (programmed = 0; programmed < 2; programmed++) {
			d.div40 = programmed;
			b0 = div40_baseline(&d, false);
			p0 = is_cur_tmds_div40(&d, false);
			b1 = div40_baseline(&d, true);
			p1 = is_cur_tmds_div40(&d, true);
			if (d.edid_spinlock.held)
				return printf("edid_spinlock held after the div40 check\n"), 1;
			printf("D %u %u %u %u %d %u %d %d %d %d %d\n", t, a, s, st, ordinary,
			       programmed, b0, p0, b1, p1, d.para->vic == d.cur_VIC);
		}

		/* The same request when leaving a Dolby Vision tunnel. */
		setup(&d, &sinks[s], &states[st], attrs[a], name);
		read_current_baseline(&d, ordinary);
		before = *d.para;
		setup(&d, &sinks[s], &states[st], attrs[a], name);
		hdmitx_read_current_para(&d, ordinary);
		after = *d.para;
		printf("R %u %u %u %u %d %d %d %d %d %d\n", t, a, s, st, before.vic, before.cs,
		       before.cd, after.vic, after.cs, after.cd);
	}
	/* A colour record that is not the programmed VIC keeps the attr lookup. */
	setup(&d, &sinks[0], &states[0], ",444,12bit", "2160p60hz");
	d.para = &invalid;
	d.cur_VIC = HDMI_3840x2160p60_16x9;
	printf("X %d %d\n", is_cur_tmds_div40(&d, true), div40_baseline(&d, true));
	return 0;
}
"""


def c_list(items, fmt):
    return ', '.join(fmt(item) for item in items)


source = fixture
source += read_para
source += without_budget(read_para).replace('hdmitx_read_current_para(', 'read_current_baseline(', 1)
source += div40 + div40_old.replace('is_cur_tmds_div40(', 'div40_baseline(', 1)
source += harness.replace('MODESET_PATCHED', modeset).replace('MODESET_BASELINE', without_budget(modeset)) \
    .replace('TIMINGS', c_list(TIMINGS, lambda x: '{"%s", %d, %d}' % x)) \
    .replace('FIRST_420_INDEX', str(NAME420)) \
    .replace('ATTRS', c_list(ATTRS, lambda x: '"%s"' % x)) \
    .replace('SINKS', c_list(SINKS, lambda x: '{%d, %d, %d, %d, %d, %d, %d}' % x[1:])) \
    .replace('STATES', c_list(STATES, lambda x: '{%s, %s, %d, %d, %d}' % x[1:6])) \
    .replace('LL_VSIF', ll_vsif)

TX_KHZ = 600000


def tmds(khz, cs, cd):
    """TMDS character rate per HDMI 2.0: 4:2:2 is 24-bit, 4:2:0 halves the rate."""
    if cs == 1:
        return khz
    bpc = {5: 10, 6: 12, 7: 16}.get(cd, 8)
    return khz * bpc // (16 if cs == 3 else 8)


def budget(sink):
    rx_khz = (sink[4] or sink[3]) * 5000
    return rx_khz if sink[1] and rx_khz and rx_khz < TX_KHZ else TX_KHZ


def fit_within(khz, cs, cd, attr, sink, limit):
    """The colour sent instead of an over-budget request, or None."""
    if cs == 2 and 'bit' in attr and sink[1] and sink[2] & 0x10 and khz <= limit:
        return 1, min(cd, 6)  # 4:2:2 carries at most 12 bits per component
    for depth in range(cd, 3, -1):
        if tmds(khz, cs, depth) <= limit:
            return cs, depth
    return None


def fitted(khz, cs, cd, attr, sink):
    """Expected output for an over-budget request, or None to send it as is.

    Where no colour meets the receiver's limit, the TX still keeps to its own.
    """
    out = fit_within(khz, cs, cd, attr, sink, budget(sink))
    if out is None and tmds(khz, cs, cd) > TX_KHZ:
        out = fit_within(khz, cs, cd, attr, sink, TX_KHZ)
    return out


def div40_mhz(khz, cs, cd):
    """is_cur_tmds_div40 rounds to MHz before scaling, as the kernel does."""
    mhz = khz // 1000 // (2 if cs == 3 else 1)
    if cs != 1:
        mhz = {5: mhz * 5 // 4, 6: mhz * 3 // 2, 7: mhz * 2}.get(cd, mhz)
    return mhz


def lists_base(sink, vic):
    """Whether the receiver lists the VIC itself, not only its 4:2:0 twin."""
    return khz_of(vic) <= sink[7] and not (sink[6] == 2 and (vic & 0xff) in Y420)


def khz_of(vic):
    for _, base, khz in TIMINGS:
        if (vic & 0xff) == base:
            return khz
    raise AssertionError(vic)


with tempfile.TemporaryDirectory(prefix='hdmitx-tmds-') as tmp:
    src, binary = Path(tmp) / 'test.c', Path(tmp) / 'test'
    src.write_text(source)
    subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu99', '-Wall', '-Wno-pointer-sign',
                    '-Wno-unused-function', '-Wno-unused-variable', '-Wno-stringop-overflow',
                    '-fsanitize=address,undefined',
                    '-fno-sanitize-recover=all', '-o', str(binary), str(src)], check=True)
    output = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout

failures, counts = [], {'modesets': 0, 'fitted': 0, 'nothing fits': 0, 'tunnels': 0,
                         'tunnel VICs': 0, 'reads': 0, 'div40': 0}
for line in output.splitlines():
    kind, *fields = line.split()
    values = [int(x) for x in fields]
    if kind == 'X':
        if values[0] != values[1]:
            failures.append('non-programmed colour record changed the div40 lookup: ' + line)
        continue
    t, a, s, st = values[:4]
    attr, sink, state = ATTRS[a], SINKS[s], STATES[st]
    where = '%s%s %s on %s, %s' % (TIMINGS[t][0], '420' if a >= NAME420 else '', attr, sink[0],
                                   state[0])
    if kind == 'D':
        ordinary, sentinel, b0, p0, b1, p1, own = values[4:]
        if p0 != b0:
            failures.append('unprogrammed div40 changed: ' + where)
        counts['div40'] += 1
        continue
    bvic, bcs, bcd, pvic, pcs, pcd = values[4:10]
    counts['modesets' if kind == 'M' else 'reads'] += 1
    if state[6]:
        expected = (bvic, bcs, bcd)
        if (kind == 'M' and state[2] == 'YUV444_10_12BIT'
                and tmds(khz_of(bvic), 2, 6) > budget(sink)):
            expected = (bvic, 1, 6)  # the DV-LL 4:2:2 12-bit tunnel
            counts['tunnels'] += 1
        # No tunnel is 4:2:0: that VIC would halve the HDMI pixel clock.
        if kind == 'M' and bvic >= 0x100 and (not sink[1] or lists_base(sink, bvic)):
            expected = (bvic & 0xff,) + expected[1:]
            counts['tunnel VICs'] += 1
            if values[10] != pvic:
                failures.append('native DV tunnel: VIC %d with the record of %d: %s' % (
                    pvic, values[10], where))
        if (pvic, pcs, pcd) != expected:
            failures.append('%s: native DV tunnel gave cs %d cd %d, expected %s: %s' % (
                kind, pcs, pcd, expected, where))
        # An InfoFrame that disagrees with the link colour gives a wrong picture.
        avi = 0 if state[2] == 'RGB_10_12BIT' else pcs
        if kind == 'M' and state[1] == 'EOTF_T_LL_MODE' and values[11] != avi:
            failures.append('DV-LL AVI cs %d, modeset cs %d: %s' % (values[11], pcs, where))
        continue
    khz, limit = khz_of(bvic), budget(sink)
    if pvic != bvic:
        failures.append('%s: VIC changed %d -> %d: %s' % (kind, bvic, pvic, where))
    fit = None
    if tmds(khz, bcs, bcd) <= limit:
        expected = (bcs, bcd)
    else:
        fit = fitted(khz, bcs, bcd, attr, sink)
        expected = fit or (bcs, bcd)
        if kind == 'M':
            counts['fitted' if fit else 'nothing fits'] += 1
    if (pcs, pcd) != expected:
        failures.append('%s: %s gave cs %d cd %d, expected %s (before: cs %d cd %d)' % (
            kind, where, pcs, pcd, expected, bcs, bcd))
    # HDMI 2.0 is at most 600 MHz TMDS: 18 Gbit/s.
    if tmds(khz, pcs, pcd) > TX_KHZ:
        failures.append('%s: above 18 Gbit/s: %s' % (kind, where))
    if fit and tmds(khz, pcs, pcd) > limit and fit_within(khz, bcs, bcd, attr, sink, limit):
        failures.append('%s: over the receiver limit: %s' % (kind, where))
    if pcd > bcd or (pcs != bcs and (bcs, pcs) != (2, 1)):
        failures.append('%s: raised depth or changed chroma: %s' % (kind, where))
    if pcs == 1 and pcd > 6 and (pcs, pcd) != (bcs, bcd):
        failures.append('%s: made 4:2:2 deeper than 12-bit: %s' % (kind, where))

# The 2160p50/60 ceiling of a 4:2:2 receiver that lists the full timing:
# 12-bit 4:2:2, not 4:4:4, also while the mode name has a 420 suffix. A 4:2:0-only
# listing keeps 4:2:0.
ceilings = 0
for line in output.splitlines():
    kind, *fields = line.split()
    if kind != 'M':
        continue
    t, a, s, st, bvic, bcs, bcd, pvic, pcs, pcd, *_ = (int(x) for x in fields)
    if (TIMINGS[t][0] in ('2160p60hz', '2160p50hz') and ATTRS[a] == ',444,12bit'
            and SINKS[s][0].startswith('HDMI 2.0, 600 MHz') and SINKS[s][6] != 2
            and STATES[st][0] == 'SDR/HDR'):
        ceilings += 1
        if (pcs, pcd) != (1, 6):
            failures.append('2160p50/60 4:4:4 12-bit is not 4:2:2 12-bit on ' + SINKS[s][0])
assert ceilings == 8, ceilings

# div40 of a programmed output must follow what was programmed, also for a native DV tunnel,
# whose colour does not come from attr.
modes, tunnel_div40 = {}, {'checked': 0, 'attr alone differs': 0}
for line in output.splitlines():
    kind, *fields = line.split()
    if kind == 'M':
        v = [int(x) for x in fields]
        modes[tuple(v[:4])] = v
for line in output.splitlines():
    kind, *fields = line.split()
    if kind != 'D':
        continue
    v = [int(x) for x in fields]
    ordinary, sentinel, b1, p1, own = v[4], v[5], v[8], v[9], v[10]
    m = modes[tuple(v[:4])]
    pvic, pcs, pcd = m[7], m[8], m[9]
    if 0x100 <= pvic < 0x200:
        expected = sentinel
    elif own:
        expected = int(div40_mhz(khz_of(pvic), pcs, pcd) > 340)
    elif not ordinary:
        failures.append('native DV tunnel without its colour record: VIC %d' % pvic)
        continue
    else:
        continue
    if not ordinary:
        tunnel_div40['checked'] += 1
        tunnel_div40['attr alone differs'] += b1 != expected
        # Display-led Dolby Vision at 2160p24 is an 8-bit tunnel at 297 MHz.
        if (TIMINGS[v[0]][0], STATES[v[3]][0]) == ('2160p24hz', 'DV-Std tunnel') and expected:
            failures.append('display-led 2160p24 expects div40: ' + ATTRS[v[1]])
    if p1 != expected:
        failures.append('programmed div40 %d, expected %d: %s %s on %s, %s' % (
            p1, expected, TIMINGS[v[0]][0], ATTRS[v[1]], SINKS[v[2]][0], STATES[v[3]][0]))

for failure in failures[:40]:
    print('FAIL:', failure)
assert counts['fitted'] > 0 and counts['tunnels'] > 0 and counts['tunnel VICs'] > 0, counts
assert counts['modesets'] > 1000, counts
assert all(tunnel_div40.values()), tunnel_div40
if failures:
    raise SystemExit('%d failures' % len(failures))
print('PASS: %(modesets)d modesets (%(fitted)d fitted, %(nothing fits)d with nothing that fits, '
      '%(tunnels)d DV 4:4:4 tunnels sent as 4:2:2, %(tunnel VICs)d DV tunnels off a 4:2:0 VIC), '
      '%(reads)d reads, %(div40)d div40 checks' % counts +
      ' (%(checked)d of DV tunnels, %(attr alone differs)d wrong from attr alone)' % tunnel_div40)
