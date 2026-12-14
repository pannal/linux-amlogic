/* SPDX-License-Identifier: GPL-2.0 */
#ifndef DV_SOURCE_TRANSPORT_H
#define DV_SOURCE_TRANSPORT_H

/*
 * Display-led Dolby Vision in the film's own colour format.
 *
 * The libraries convert the composed picture to linear light and back to IPT
 * before it goes to the TV. With source transport core1 only composes the
 * picture, core3 only packs it, and the TV gets the film's own matrices in the
 * metadata. Graphics are blended in front of core3, so core2 has to produce the
 * film's format too: its two matrices and its curves are rewritten.
 *
 * dv_lib_patch() in dv_lib_output.h puts it in.
 */

#define DV_SRC_Q 24		/* fixed point of the matrices in this file */

/* 71-byte ETSI GS CCM 001 display management header, big endian */
#define DV_SRC_MD_YCC2RGB 2	/* 9 x s16, 1/8192 */
#define DV_SRC_MD_OFFSET 20	/* 3 x u32, 1/2^28 */
#define DV_SRC_MD_RGB2LMS 32	/* 9 x s16, 1/16384 */
#define DV_SRC_MD_EOTF 50	/* u16, then 8 bytes of parameters */
#define DV_SRC_MD_DEPTH 60
#define DV_SRC_MD_SPACE 61	/* 0 YCC, 2 IPT */
#define DV_SRC_MD_CHROMA 62	/* 0 4:2:0, 1 4:2:2 */
#define DV_SRC_MD_RANGE 63
#define DV_SRC_MD_MIN_PQ 64	/* first byte after the signal description */
#define DV_SRC_MD_SIZE 71

/*
 * Core1 input registers for both bypass bits (measured on the S922X against an
 * integer ETSI composer): no range expansion, and the one luma and two chroma
 * codes the chip subtracts added back. Luma is then exact.
 */
#define DV_SRC_FRAME_FMT1 0x00100100
#define DV_SRC_FRAME_FMT2 0x07feffff
#define DV_SRC_PIXEL_DEF 0x000007fe

static bool dv_src_header_ok(const u8 *md)
{
	u8 space = md[DV_SRC_MD_SPACE];

	return get_unaligned_be16(md + DV_SRC_MD_EOTF) == 0xffff &&
		!get_unaligned_be64(md + DV_SRC_MD_EOTF + 2) &&
		md[DV_SRC_MD_DEPTH] == 12 && md[DV_SRC_MD_CHROMA] == 0 &&
		md[DV_SRC_MD_RANGE] == 1 && (space == 0 || space == 2) &&
		get_unaligned_be32(md + DV_SRC_MD_OFFSET) == (space ? 0 : 1 << 24) &&
		get_unaligned_be32(md + DV_SRC_MD_OFFSET + 4) == 1 << 27 &&
		get_unaligned_be32(md + DV_SRC_MD_OFFSET + 8) == 1 << 27;
}

/*
 * The source metadata, if the output may carry the film's own format. For an
 * RPU that Kodi made from HDR10+ there is none: it takes the library's way.
 */
static const u8 *dv_src_film(const u8 *md, int size, bool display_led)
{
	return display_led && READ_ONCE(xbmc_dv_source_transport) &&
		READ_ONCE(xbmc_dv_source_native) &&
		size >= DV_SRC_MD_SIZE ? md : NULL;
}

static void dv_src_md_matrix(const u8 *md, int pos, int bits, s64 m[9])
{
	int i;

	for (i = 0; i < 9; i++)
		m[i] = (s64)(s16)get_unaligned_be16(md + pos + i * 2) *
			(1 << (DV_SRC_Q - bits));
}

/* Inverse of a header matrix; false when it is close to singular. */
static bool dv_src_md_inverse(const u8 *md, int pos, int bits, s64 m[9])
{
	s64 c[9], det;
	int i, j;

	for (i = 0; i < 9; i++)
		c[i] = (s16)get_unaligned_be16(md + pos + i * 2);
	det = c[0] * (c[4] * c[8] - c[5] * c[7]) -
	      c[1] * (c[3] * c[8] - c[5] * c[6]) +
	      c[2] * (c[3] * c[7] - c[4] * c[6]);
	if ((det < 0 ? -det : det) < 1LL << (3 * bits - 8))
		return false;
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++) {
			int r1 = (j + 1) % 3, r2 = (j + 2) % 3;
			int c1 = (i + 1) % 3, c2 = (i + 2) % 3;
			s64 cof = c[r1 * 3 + c1] * c[r2 * 3 + c2] -
				  c[r1 * 3 + c2] * c[r2 * 3 + c1];

			/* |cof| <= 2^31: cof * 2^(bits + Q) / det without overflow */
			m[i * 3 + j] = div64_s64(cof * (1LL << 31),
						 det >> (bits + DV_SRC_Q - 31));
			if (m[i * 3 + j] >= 16LL << DV_SRC_Q ||
			    m[i * 3 + j] <= -(16LL << DV_SRC_Q))
				return false;
		}
	return true;
}

/*
 * Core registers: s16 pairs, low half first; the last word is the ninth
 * coefficient and, in its high half, the number of fraction bits.
 */
static bool dv_src_unpack(const u32 *reg, s64 m[9])
{
	u32 shift = reg[4] >> 16;
	int i;

	if (shift > 15)
		return false;
	for (i = 0; i < 9; i++)
		m[i] = (s64)(s16)(reg[i / 2] >> (i & 1 ? 16 : 0)) *
			(1 << (DV_SRC_Q - shift));
	return true;
}

static bool dv_src_pack(u32 *reg, const s64 m[9])
{
	s64 peak = 0;
	int shift, i;

	for (i = 0; i < 9; i++)
		peak = max_t(s64, peak, m[i] < 0 ? -m[i] : m[i]);
	for (shift = 15; shift >= 10; shift--)
		if (peak >> (DV_SRC_Q - shift) < 32767)
			break;
	if (shift < 10)
		return false;
	memset(reg, 0, 5 * sizeof(*reg));
	for (i = 0; i < 9; i++) {
		s64 v = (m[i] + (1 << (DV_SRC_Q - shift - 1))) >> (DV_SRC_Q - shift);

		reg[i / 2] |= (u32)(u16)v << (i & 1 ? 16 : 0);
	}
	reg[4] |= (u32)shift << 16;
	return true;
}

static void dv_src_mul(const s64 a[9], const s64 b[9], s64 out[9])
{
	s64 t[9];
	int i, j;

	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			t[i * 3 + j] = (a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] +
				a[i * 3 + 2] * b[6 + j] +
				(1 << (DV_SRC_Q - 1))) >> DV_SRC_Q;
	memcpy(out, t, sizeof(t));
}

/*
 * Graphics in the film's format. The TV computes
 *   lms = film_lms * pq_to_linear(film_ycc2rgb * (code - offset))
 * and has to end up at the lms the library's registers and header give, so:
 *   rgb to lms  = inv(film_lms) * lib_lms * [core3 b2a] * a2b
 *   lms to code = inv(film_ycc2rgb)
 * The newer library hands core3 a different lms, which its b2a converts.
 * *white returns the luma of PQ 1.0, the scale of the brightness curve.
 */
static bool dv_src_core2_matrices(struct dm_reg_ipcore2 *reg2,
				  const struct dm_reg_ipcore3 *reg3,
				  const u8 *film, const u8 *lib, bool newer,
				  s64 *white)
{
	s64 m[9], t[9], c2d[9];

	if (!dv_src_md_inverse(film, DV_SRC_MD_YCC2RGB, 13, c2d) ||
	    !dv_src_md_inverse(film, DV_SRC_MD_RGB2LMS, 14, m))
		return false;
	dv_src_md_matrix(lib, DV_SRC_MD_RGB2LMS, 14, t);
	dv_src_mul(m, t, m);
	if (newer) {
		if (!dv_src_unpack(&reg3->b2a_coeff1, t))
			return false;
		dv_src_mul(m, t, m);
	}
	if (!dv_src_unpack(&reg2->a2b_coeff1, t))
		return false;
	dv_src_mul(m, t, m);
	*white = c2d[0] + c2d[1] + c2d[2];
	/* 219/256 for YCC and 1 for IPT; leave room for other films */
	if (*white < 1LL << (DV_SRC_Q - 1) || *white > 9LL << (DV_SRC_Q - 3))
		return false;
	return dv_src_pack(&reg2->a2b_coeff1, m) &&
		dv_src_pack(&reg2->c2d_coeff1, c2d);
}

/* One curve read at index * step / 2^Q, as index-scaled samples. */
static s64 dv_src_lut_read(const u32 *lut, int i, s64 step)
{
	s64 pos = min_t(s64, i * step, (s64)(DV_LUT_SAMPLES - 1) << DV_SRC_Q);
	int n = pos >> DV_SRC_Q, next = min_t(int, n + 1, DV_LUT_SAMPLES - 1);
	s64 a = (lut[n / 2] >> (n & 1 ? 15 : 0)) & 0x7fff;
	s64 b = (lut[next / 2] >> (next & 1 ? 15 : 0)) & 0x7fff;

	return (a << DV_SRC_Q) + (b - a) * (pos & ((1 << DV_SRC_Q) - 1));
}

static void dv_src_lut_map(u32 *out, const u32 *in, s64 step, s64 gain, u32 offset)
{
	int i;

	for (i = 0; i < DV_LUT_SAMPLES; i++) {
		s64 v = ((dv_src_lut_read(in, i, step) >> 8) * (gain >> 8) +
			 (1LL << (2 * DV_SRC_Q - 17))) >> (2 * DV_SRC_Q - 16);

		if (!(i & 1))
			out[i / 2] = 0;
		out[i / 2] |= (u32)min_t(s64, v + offset, 0x7fff) << (i & 1 ? 15 : 0);
	}
}

/*
 * Behind the matrices core2 computes, from intensity I and saturation S,
 *   I' = tm_i[I] * tm_s[S],  chroma' = chroma * sm_i[I] * sm_s[S]
 * In the film's luma a grey of intensity I is white * I, plus the offset on the
 * output. Saturation has no exact counterpart; the ratios fit a chart of
 * saturated graphics colours best (YCC chroma is smaller than IPT's).
 */
static void dv_src_core2_lut(struct dm_lut_ipcore *out,
			     const struct dm_lut_ipcore *in, s64 white,
			     u32 offset, bool ipt, bool newer)
{
	const s64 one = 1LL << DV_SRC_Q;
	s64 step_i = div64_s64(one * one, white);
	s64 step_s = !ipt ? one * 4 / 3 : newer ? one * 3 / 4 : one;

	dv_src_lut_map(out->tm_lut_i, in->tm_lut_i, step_i, white, offset);
	dv_src_lut_map(out->tm_lut_s, in->tm_lut_s, step_s, one, 0);
	dv_src_lut_map(out->sm_lut_i, in->sm_lut_i, step_i, one, 0);
	dv_src_lut_map(out->sm_lut_s, in->sm_lut_s, step_s, one, 0);
	memcpy(out->g_2_l, in->g_2_l, sizeof(out->g_2_l));
}

#endif
