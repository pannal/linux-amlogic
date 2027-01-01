/* SPDX-License-Identifier: GPL-2.0 */
#ifndef DV_LIB_OUTPUT_H
#define DV_LIB_OUTPUT_H

/*
 * Changes to what the Dolby Vision libraries return, for display-led output
 * and player-led YCC.
 *
 * They are made in new_dovi_setting, so the cores and the metadata change on
 * the same frame. The library gets its own values back before it runs again.
 */

#define DV_LUT_SAMPLES 512	/* each curve: 256 words, two 15-bit samples */

#include "dv_source_transport.h"

/*
 * The factors of a curve: 4096 is 1.0, but the libraries also write 4095 for
 * it, which costs a code because the chip cuts the product off.
 */
static void dv_lib_unity_lut(u32 *lut)
{
	int i;

	for (i = 0; i < DV_LUT_SAMPLES / 2; i++) {
		if ((lut[i] & 0x7fff) == 4095)
			lut[i] += 1;
		if (((lut[i] >> 15) & 0x7fff) == 4095)
			lut[i] += 1 << 15;
	}
}

/* Two 12-bit codes more for every intensity but black. */
static void dv_lib_lift_lut(u32 *tm_lut_i)
{
	int i, shift;

	for (i = 0; i < DV_LUT_SAMPLES / 2; i++)
		for (shift = 0; shift <= 15; shift += 15) {
			u32 v = (tm_lut_i[i] >> shift) & 0x7fff;

			if (!v)
				continue;
			tm_lut_i[i] &= ~(0x7fffU << shift);
			tm_lut_i[i] |= min_t(u32, v + 2, 0x7fff) << shift;
		}
}

/* Which output dv_lib_patch() may change. */
enum dv_led { DV_LED_NONE, DV_LED_DISPLAY, DV_LED_PLAYER };

/*
 * What the cores do with DV: the library's way, the same with its fixed code
 * offset corrected (display-led or player-led), or the film's own format.
 */
enum dv_output { DV_OUT_LIB, DV_OUT_CORRECTED, DV_OUT_FILM, DV_OUT_PLAYER };
static enum dv_output dv_pending_output;	/* new_dovi_setting */
static enum dv_output dv_cached_output;		/* dovi_setting */
static enum dv_output dv_applied_output;	/* the cores */
/* FLAG_DISABE_CORE_SETTING kept the cores as they were: dovi_setting holds
 * what they did not get, so the next update has to write everything. */
static bool dv_cores_behind;

/*
 * Colour of the area without video, 8 bits each: black is 0 in IPT and, as in
 * the film, 16 in YCC.
 */
#define VPP_POST_BLEND_BLEND_DUMMY_DATA 0x3968
#define DV_BLACK_IPT 0x008080
#define DV_BLACK_YCC 0x108080
static u32 dv_pending_black = DV_BLACK_IPT;
static u32 dv_applied_black = DV_BLACK_IPT;

static void dv_apply_black(u32 black)
{
	if (black == dv_applied_black)
		return;
	VSYNC_WR_MPEG_REG(VPP_POST_BLEND_BLEND_DUMMY_DATA, black);
	dv_applied_black = black;
}

/* Library registers behind the values patched into new_dovi_setting. */
static bool dv_lib_patched;
static struct dm_reg_ipcore1 dv_lib_reg1;
static struct dm_reg_ipcore2 dv_lib_reg2;
static struct dm_reg_ipcore3 dv_lib_reg3;
static struct dm_lut_ipcore dv_lib_lut1;
static struct dm_lut_ipcore dv_lib_lut2;	/* last valid graphics curves */
static bool dv_lib_lut2_valid;
static bool dv_lib_lut2_kept;	/* the library says to keep the last ones */
static bool dv_lib_newer;

/* A library may leave registers alone that it has not changed. */
static void dv_lib_restore(struct dovi_setting_s *setting)
{
	if (!dv_lib_patched)
		return;
	setting->dm_reg1 = dv_lib_reg1;
	setting->dm_reg2 = dv_lib_reg2;
	setting->dm_reg3 = dv_lib_reg3;
	setting->dm_lut1 = dv_lib_lut1;
	if (dv_lib_lut2_valid)
		setting->dm_lut2 = dv_lib_lut2;
}

/* Dolby Vision goes off: the library and core2 start over. */
static void dv_output_disabled(void)
{
	dv_lib_restore(&new_dovi_setting);
	dv_lib_patched = false;
	dv_lib_lut2_valid = false;
	dv_lib_lut2_kept = false;
	dv_cores_behind = false;
	dv_cached_output = DV_OUT_LIB;
	dv_applied_output = DV_OUT_LIB;
	WRITE_ONCE(xbmc_dv_source_applied, false);
	dv_apply_black(DV_BLACK_IPT);
}

/*
 * Instead of a curve that is not valid, which is one level for all graphics:
 * the same intensity out as in, and 4096 (1.0) for every factor.
 */
static void dv_lib_straight_lut(struct dm_lut_ipcore *lut)
{
	u32 i;

	for (i = 0; i < DV_LUT_SAMPLES / 2; i++) {
		lut->tm_lut_i[i] = (i * 16) | ((i * 16 + 8) << 15);
		lut->tm_lut_s[i] = 4096 | (4096 << 15);
		lut->sm_lut_i[i] = 4096 | (4096 << 15);
		lut->sm_lut_s[i] = 4096 | (4096 << 15);
	}
}

/*
 * After the library filled the setting. film is the source metadata header when
 * the output may carry the film's format, else NULL; lib is the library's.
 * Returns true when the caller has to send the film's header.
 */
static bool dv_lib_patch(struct dovi_setting_s *setting, const u8 *film,
			 const u8 *lib, bool newer, int led, int flag)
{
	struct dm_reg_ipcore2 reg2 = setting->dm_reg2;
	bool was_patched = dv_lib_patched;
	s64 white = 0;

	dv_lib_patched = led != DV_LED_NONE;
	dv_pending_output = DV_OUT_LIB;
	dv_pending_black = DV_BLACK_IPT;
	dv_lib_reg1 = setting->dm_reg1;
	dv_lib_reg2 = setting->dm_reg2;
	dv_lib_reg3 = setting->dm_reg3;
	dv_lib_lut1 = setting->dm_lut1;
	if (newer != dv_lib_newer) {
		dv_lib_newer = newer;
		dv_lib_lut2_valid = false;
		dv_lib_lut2_kept = false;
	}
	/* From CONST_TC2 until the next CHANGE_TC2 the library's graphics curves
	 * are not valid. Take its last valid ones: those on core2 may be patched.
	 */
	if (flag & CP_FLAG_CONST_TC2)
		dv_lib_lut2_kept = true;
	else if (flag & CP_FLAG_CHANGE_TC2)
		dv_lib_lut2_kept = false;
	if (!dv_lib_lut2_kept) {
		dv_lib_lut2 = setting->dm_lut2;
		dv_lib_lut2_valid = true;
	} else if (led && !dv_lib_lut2_valid) {
		/* None since Dolby Vision or this library started. */
		dv_lib_straight_lut(&setting->dm_lut2);
		dv_lib_lut2 = setting->dm_lut2;
		dv_lib_lut2_valid = true;
	} else if ((led || was_patched) && dv_lib_lut2_valid) {
		setting->dm_lut2 = dv_lib_lut2;
	}
	if (!led)
		return false;

	/*
	 * Player-led YCC above black is 1.5 codes low in luma and 1 in chroma.
	 * Two codes in the curves are 1.7 on the output.
	 */
	if (led == DV_LED_PLAYER) {
		dv_pending_output = DV_OUT_PLAYER;
		dv_lib_lift_lut(setting->dm_lut1.tm_lut_i);
		dv_lib_lift_lut(setting->dm_lut2.tm_lut_i);
		setting->dm_reg3.rgb2yuv_off1 += 1;
		setting->dm_reg3.rgb2yuv_off2 += 1;
		return false;
	}

	if (film && dv_src_header_ok(film) &&
	    dv_src_core2_matrices(&reg2, &setting->dm_reg3, film, lib, newer, &white)) {
		setting->dm_reg2 = reg2;
		setting->dm_reg1.frame_fmt1 = DV_SRC_FRAME_FMT1;
		setting->dm_reg1.frame_fmt2 = DV_SRC_FRAME_FMT2;
		setting->dm_reg1.frame_pixel_def = DV_SRC_PIXEL_DEF;
		dv_src_core2_lut(&setting->dm_lut2, &dv_lib_lut2, white,
				 get_unaligned_be32(film + DV_SRC_MD_OFFSET) >> 16,
				 film[DV_SRC_MD_SPACE] == 2, newer);
		if (film[DV_SRC_MD_SPACE] == 0)
			dv_pending_black = DV_BLACK_YCC;
		dv_pending_output = DV_OUT_FILM;
		return true;
	}

	/*
	 * Above black the output is 2-4 codes low in luma and off in chroma;
	 * measured per core3 mode. Core3 adds the chroma codes. Luma added
	 * there would lift black too, so it goes into the curves ahead.
	 */
	if (READ_ONCE(xbmc_dv_offset_fix)) {
		dv_pending_output = DV_OUT_CORRECTED;
		dv_lib_unity_lut(setting->dm_lut1.tm_lut_s);
		dv_lib_unity_lut(setting->dm_lut1.sm_lut_i);
		dv_lib_unity_lut(setting->dm_lut1.sm_lut_s);
		dv_lib_lift_lut(setting->dm_lut1.tm_lut_i);
		dv_lib_lift_lut(setting->dm_lut2.tm_lut_i);
		if (newer) {
			setting->dm_reg3.rgb2yuv_off1 = 0x803;
			setting->dm_reg3.rgb2yuv_off2 = 0x7ff;
		} else {
			setting->dm_reg3.ipt_off2 = 0x802;
			setting->dm_reg3.ipt_off3 = 0x802;
		}
	}
	return false;
}

#endif
