/* SPDX-License-Identifier: GPL-2.0 */
#ifndef DV_LIB_OUTPUT_H
#define DV_LIB_OUTPUT_H

/*
 * Changes to what the Dolby Vision libraries return, for display-led output.
 *
 * They are made in new_dovi_setting, so the cores and the metadata change on
 * the same frame. The library gets its own values back before it runs again.
 */

#define DV_LUT_SAMPLES 512	/* each curve: 256 words, two 15-bit samples */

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

/*
 * What the cores do with display-led DV: the library's way, or the same with
 * its fixed code offset corrected.
 */
enum dv_output { DV_OUT_LIB, DV_OUT_CORRECTED };
static enum dv_output dv_pending_output;	/* new_dovi_setting */
static enum dv_output dv_cached_output;		/* dovi_setting */
static enum dv_output dv_applied_output;	/* the cores */
/* FLAG_DISABE_CORE_SETTING kept the cores as they were: dovi_setting holds
 * what they did not get, so the next update has to write everything. */
static bool dv_cores_behind;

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

/* After the library filled the setting. */
static void dv_lib_patch(struct dovi_setting_s *setting, bool newer,
			 bool display_led, int flag)
{
	bool was_patched = dv_lib_patched;

	dv_lib_patched = display_led;
	dv_pending_output = DV_OUT_LIB;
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
	} else if (display_led && !dv_lib_lut2_valid) {
		/* None since Dolby Vision or this library started. */
		dv_lib_straight_lut(&setting->dm_lut2);
		dv_lib_lut2 = setting->dm_lut2;
		dv_lib_lut2_valid = true;
	} else if ((display_led || was_patched) && dv_lib_lut2_valid) {
		setting->dm_lut2 = dv_lib_lut2;
	}
	if (!display_led)
		return;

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
}

#endif
