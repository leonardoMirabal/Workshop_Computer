/*
 * MLRws block mixer kernel (see mix_block.h). Written for the RP2040's
 * Cortex-M0+: 32-bit math only, no division outside a filter glide, the
 * block split into short passes (read, then the ladder one channel at a
 * time) so each loop's state fits in registers.
 */
#include "mix_block.h"

#if defined(PICO_ON_DEVICE) && PICO_ON_DEVICE
#include "pico.h"
#define MB_RAM_FUNC(f) __not_in_flash_func(f)
#else
#define MB_RAM_FUNC(f) f
#endif

#define MB_INLINE static inline __attribute__((always_inline))

#ifndef MLR_SAMPLE_RATE_HZ
#define MLR_SAMPLE_RATE_HZ 32000u
#endif

/* Same tables as mlr.c (lpf_coef, lpf_tanh); tools/sim checks they match. */
#if MLR_SAMPLE_RATE_HZ == 24000u
const uint16_t mb_lpf_coef[MB_LPF_SLOTS] = { 2441, 5539, 12165, 20947, 32768 };
#elif MLR_SAMPLE_RATE_HZ == 28000u
const uint16_t mb_lpf_coef[MB_LPF_SLOTS] = { 2113, 4851, 10812, 18414, 32768 };
#elif MLR_SAMPLE_RATE_HZ == 32000u
const uint16_t mb_lpf_coef[MB_LPF_SLOTS] = { 1864, 4316, 9750, 16571, 32768 };
#else
#error "no filter table for this MLR_SAMPLE_RATE_HZ (24000, 28000 or 32000)"
#endif

/* Ladder input stage: mlr.c's lpf_tanh (tanh over 0..2x full scale in
 * steps of 1/64, Q15), stored as one word per step: the value at the step
 * (low half) and the rise to the next one (high half), so the interpolation
 * is one load. PK(lpf_tanh[i], lpf_tanh[i + 1]). */
#define PK(a, b) ((uint32_t)(a) | ((uint32_t)((b) - (a)) << 16))
#define LPF_TANH_MAX 31588  /* lpf_tanh[128] */
static const uint32_t lpf_tanh_pk[128] = {
	PK(0, 512), PK(512, 1024), PK(1024, 1535), PK(1535, 2045),
	PK(2045, 2555), PK(2555, 3063), PK(3063, 3570), PK(3570, 4075),
	PK(4075, 4578), PK(4578, 5079), PK(5079, 5577), PK(5577, 6073),
	PK(6073, 6566), PK(6566, 7056), PK(7056, 7542), PK(7542, 8025),
	PK(8025, 8505), PK(8505, 8980), PK(8980, 9452), PK(9452, 9919),
	PK(9919, 10382), PK(10382, 10840), PK(10840, 11294), PK(11294, 11742),
	PK(11742, 12186), PK(12186, 12625), PK(12625, 13058), PK(13058, 13486),
	PK(13486, 13908), PK(13908, 14325), PK(14325, 14737), PK(14737, 15142),
	PK(15142, 15542), PK(15542, 15936), PK(15936, 16324), PK(16324, 16706),
	PK(16706, 17081), PK(17081, 17451), PK(17451, 17815), PK(17815, 18173),
	PK(18173, 18524), PK(18524, 18869), PK(18869, 19208), PK(19208, 19541),
	PK(19541, 19868), PK(19868, 20189), PK(20189, 20503), PK(20503, 20812),
	PK(20812, 21114), PK(21114, 21411), PK(21411, 21701), PK(21701, 21986),
	PK(21986, 22264), PK(22264, 22537), PK(22537, 22804), PK(22804, 23065),
	PK(23065, 23320), PK(23320, 23570), PK(23570, 23815), PK(23815, 24053),
	PK(24053, 24287), PK(24287, 24515), PK(24515, 24738), PK(24738, 24955),
	PK(24955, 25168), PK(25168, 25375), PK(25375, 25578), PK(25578, 25775),
	PK(25775, 25968), PK(25968, 26156), PK(26156, 26339), PK(26339, 26518),
	PK(26518, 26693), PK(26693, 26863), PK(26863, 27029), PK(27029, 27190),
	PK(27190, 27348), PK(27348, 27501), PK(27501, 27650), PK(27650, 27796),
	PK(27796, 27937), PK(27937, 28075), PK(28075, 28210), PK(28210, 28340),
	PK(28340, 28468), PK(28468, 28592), PK(28592, 28712), PK(28712, 28829),
	PK(28829, 28943), PK(28943, 29054), PK(29054, 29162), PK(29162, 29267),
	PK(29267, 29369), PK(29369, 29469), PK(29469, 29565), PK(29565, 29659),
	PK(29659, 29750), PK(29750, 29839), PK(29839, 29925), PK(29925, 30009),
	PK(30009, 30090), PK(30090, 30169), PK(30169, 30246), PK(30246, 30321),
	PK(30321, 30393), PK(30393, 30464), PK(30464, 30532), PK(30532, 30599),
	PK(30599, 30663), PK(30663, 30726), PK(30726, 30787), PK(30787, 30846),
	PK(30846, 30903), PK(30903, 30959), PK(30959, 31013), PK(31013, 31066),
	PK(31066, 31117), PK(31117, 31166), PK(31166, 31215), PK(31215, 31261),
	PK(31261, 31306), PK(31306, 31350), PK(31350, 31393), PK(31393, 31435),
	PK(31435, 31475), PK(31475, 31514), PK(31514, 31552), PK(31552, 31588),
};
#undef PK

uint16_t MB_RAM_FUNC(mb_lpf_coef_at)(uint32_t pos)
{
	uint32_t i = pos >> 20;
	if (i >= MB_LPF_OPEN) return mb_lpf_coef[MB_LPF_OPEN];
	uint32_t f = (pos >> 12) & 255u;
	int32_t a = mb_lpf_coef[i], b = mb_lpf_coef[i + 1];
	return (uint16_t)(a + (((b - a) * (int32_t)f) >> 8));
}

void MB_RAM_FUNC(mb_lpf_set_coef)(mb_track_t *t, uint16_t g)
{
	uint32_t g2 = ((uint32_t)g * g) >> 15;
	uint32_t g3 = (g2 * g) >> 15;
	uint32_t g4 = (g2 * g2) >> 15;
	t->lpf_g = g;
	t->lpf_g4 = (uint16_t)(g4 > 32768u ? 32768u : g4);
	t->lpf_r = (uint16_t)((1u << 30) / (32768u + t->lpf_g4));
	uint32_t omg = 32768u - g, r = t->lpf_r;
	t->lpf_g4r = (uint16_t)(((uint32_t)t->lpf_g4 * r) >> 15);
	t->lpf_c[3] = (uint16_t)((omg * r) >> 15);
	t->lpf_c[2] = (uint16_t)((((omg * g) >> 15) * r) >> 15);
	t->lpf_c[1] = (uint16_t)((((omg * g2) >> 15) * r) >> 15);
	t->lpf_c[0] = (uint16_t)((((omg * g3) >> 15) * r) >> 15);
}

/* ------------------------------------------------------------------ */
/* Ladder, one frame (mix_track_route's arithmetic)                   */
/* ------------------------------------------------------------------ */

/* Q15 multiply for |d| < 2^23 without 64-bit math (mlr.c lpf_mul). */
MB_INLINE int32_t lpf_mul(int32_t d, int32_t g)
{
	return (((d >> 8) * g) >> 7) + (((int32_t)(uint8_t)d * g) >> 15);
}

/* mlr.c's overflow guard (see the comment above lpf_states_small there).
 * Per frame: the plain ladder while every state is under 2^20, else the
 * guarded one, and the output clamped where a pan gain multiplies it. A
 * whole block can skip all of that while G <= 1/2 and every state is under
 * 2^19: each stage's output and new state then lie between its input (the
 * input stage is < 2^19) and its state, so nothing grows and the output
 * stays under 2^16. */
#define LPF_S_SMALL  (1 << 20)
#define LPF_S_MAX    ((1 << 23) - 1)

MB_INLINE int lpf_states_small(const int32_t *st)
{
	for (int k = 0; k < 4; k++)
		if ((uint32_t)(st[k] + LPF_S_SMALL) >= 2u * LPF_S_SMALL) return 0;
	return 1;
}

MB_INLINE int lpf_block_plain(const mb_track_t *t, const int32_t *st)
{
	if (t->lpf_g > 16384u) return 0;
	for (int k = 0; k < 4; k++)
		if ((uint32_t)(st[k] + (1 << 19)) >= (1u << 20)) return 0;
	return 1;
}

/* (q * c) >> 15 exactly, for |q| < 2^23 and c < 2^16 (mlr.c lpf_mulq). */
MB_INLINE int32_t lpf_mulq(int32_t q, int32_t c)
{
	int32_t p = (q >> 8) * c;
	return (p >> 7) + ((((p & 127) << 8) + (q & 255) * c) >> 15);
}

/* s * g >> 15 for a pan gain below unity, exact (mlr.c lpf_pan_mul). */
MB_INLINE int32_t lpf_pan_mul(int32_t s, int32_t g)
{
	return (uint32_t)(s + 65536) < 131072u ? (s * g) >> 15 : lpf_mulq(s, g);
}

/* tanh input stage on the fed-back input; returns the ladder input, Q4 */
MB_INLINE int32_t lpf_drive(int32_t xin)
{
	int32_t sign = xin >> 31;
	uint32_t m = (uint32_t)((xin ^ sign) - sign);
	int32_t x;
	if (m >= 65536u) {
		x = LPF_TANH_MAX;
	} else {
		uint32_t w = lpf_tanh_pk[m >> 9];
		x = (int32_t)(w & 0xFFFFu) + ((int32_t)((w >> 16) * (m & 511u)) >> 9);
	}
	return ((x ^ sign) - sign) * 16;
}

/* ladder_frame with the overflow guard (mlr.c lpf_ladder_guarded). */
static int32_t ladder_frame_guarded(int32_t *st, const mb_track_t *t, int32_t s)
{
	int32_t g = (int32_t)t->lpf_g;
	int32_t y4 = ((s * (int32_t)t->lpf_g4r) >> 15) +
	             lpf_mulq(st[0] >> 4, t->lpf_c[0]) +
	             lpf_mulq(st[1] >> 4, t->lpf_c[1]) +
	             lpf_mulq(st[2] >> 4, t->lpf_c[2]) +
	             lpf_mulq(st[3] >> 4, t->lpf_c[3]);
	int32_t in = lpf_drive(s - y4);
	for (int k = 0; k < 4; k++) {
		int32_t v = lpf_mul(in - st[k], g);
		int32_t y = v + st[k];
		int32_t n = y + v;
		st[k] = n > LPF_S_MAX ? LPF_S_MAX : n < -LPF_S_MAX ? -LPF_S_MAX : n;
		in = y;
	}
	return in >> 3;
}

/* Filter one sample with states st[] and the track's coefficients;
 * G < 32768 (the open filter is handled by the callers). */
MB_INLINE int32_t ladder_frame(int32_t *st, const mb_track_t *t, int32_t s)
{
	if (!lpf_states_small(st)) return ladder_frame_guarded(st, t, s);
	int32_t g = (int32_t)t->lpf_g;
	int32_t y4 = ((s * (int32_t)t->lpf_g4r) >> 15) +
	             (((st[0] >> 4) * (int32_t)t->lpf_c[0]) >> 15) +
	             (((st[1] >> 4) * (int32_t)t->lpf_c[1]) >> 15) +
	             (((st[2] >> 4) * (int32_t)t->lpf_c[2]) >> 15) +
	             (((st[3] >> 4) * (int32_t)t->lpf_c[3]) >> 15);
	int32_t in = lpf_drive(s - y4);
	for (int k = 0; k < 4; k++) {
		int32_t v = lpf_mul(in - st[k], g);
		int32_t y = v + st[k];
		st[k] = y + v;
		in = y;
	}
	return in >> 3;  /* x2 make-up after the drive */
}

/* ------------------------------------------------------------------ */
/* Read (packed 12-bit rings)                                         */
/* ------------------------------------------------------------------ */

/* A mono ring holds whole 3-byte groups (an even number of frames), a
 * stereo ring 3-byte frames, so ring frame p never straddles the end of
 * the byte ring and every read below stays inside its group. The samples
 * come back at 16-bit scale, code << 4, exactly as pcm12_at(). The ring is
 * read forward; positions wrap at t->size (any size, not a mask). */

/* Mono ring frame p: sample p, bit 12p. */
MB_INLINE int32_t pk_mono(const uint8_t *b, uint32_t p)
{
	const uint8_t *q = b + p + (p >> 1);
	uint32_t v = (uint32_t)q[0] | ((uint32_t)q[1] << 8);
	if (p & 1u) v >>= 4;
	return (int32_t)(v << 20) >> 16;
}

/* Stereo frame at q (3 bytes): L = sample 2f (12 low bits), R = sample
 * 2f + 1, both << 4. */
MB_INLINE void pk_stereo(const uint8_t *q, int32_t *l, int32_t *r)
{
	uint32_t b0 = q[0], b1 = q[1], b2 = q[2];
	*l = ((int32_t)(b1 << 28) >> 16) | (int32_t)(b0 << 4);
	*r = ((int32_t)(b2 << 24) >> 16) | (int32_t)(b1 & 0xF0u);
}

MB_INLINE void pk_frame(const uint8_t *b, uint32_t p, const int stereo, int32_t *l, int32_t *r)
{
	if (stereo) pk_stereo(b + 3u * p, l, r);
	else        *l = pk_mono(b, p);
}

/* The 12-bit codes of one 3-byte group, sign-extended: the low sample (mono
 * 2j or stereo L) and the high one (mono 2j + 1 or stereo R). At 1x the
 * volume multiplies the code by vol << 4, which is (code << 4) * vol. */
MB_INLINE int32_t pk_lo(uint32_t b0, uint32_t b1) { return ((int32_t)(b1 << 28) >> 20) | (int32_t)b0; }
MB_INLINE int32_t pk_hi(uint32_t b1, uint32_t b2) { return ((int32_t)(b2 << 24) >> 20) | (int32_t)(b1 >> 4); }

/* Ring frame before p. */
MB_INLINE uint32_t ring_prev(uint32_t p, uint32_t size) { return p ? p - 1u : size - 1u; }

/* 1x stereo, len >= 1 frames from q, 3 bytes per frame up. */
static void __attribute__((noinline)) MB_RAM_FUNC(run1x_stereo)(const uint8_t *q, int32_t *oL,
	int32_t *oR, uint32_t len, int32_t v16)
{
	const int32_t *end = oL + len;
	do {
		uint32_t b0 = q[0], b1 = q[1], b2 = q[2];
		q += 3;
		*oL++ = (pk_lo(b0, b1) * v16) >> 8;
		*oR++ = (pk_hi(b1, b2) * v16) >> 8;
	} while (oL != end);
}

/* 1x mono, len >= 1 frames from ring frame p up, all inside the ring: an
 * odd first or last frame alone, the rest a group (two frames, three
 * bytes) at a time. */
static void __attribute__((noinline)) MB_RAM_FUNC(run1x_mono)(const uint8_t *b, uint32_t p, int32_t *o,
	uint32_t len, int32_t vol)
{
	const int32_t v16 = vol << 4;
	const int32_t *end = o + len;
	if (p & 1u) { *o++ = (pk_mono(b, p) * vol) >> 8; p++; }
	uint32_t pairs = (uint32_t)(end - o) >> 1;
	if (pairs) {
		const uint8_t *q = b + p + (p >> 1);
		const uint8_t *qe = q + 3u * pairs;
		do {
			uint32_t b0 = q[0], b1 = q[1], b2 = q[2];
			q += 3;
			o[0] = (pk_lo(b0, b1) * v16) >> 8;
			o[1] = (pk_hi(b1, b2) * v16) >> 8;
			o += 2;
		} while (q != qe);
		p += 2u * pairs;
	}
	if (o != end) *o = (pk_mono(b, p) * vol) >> 8;
}

/* Steady read at exactly 1x with no fraction (speed 256, acc 0): output
 * frame i is source frame pos + i, no interpolation. Runs cut at the end
 * of the ring. */
static void __attribute__((noinline)) MB_RAM_FUNC(read_1x)(mb_track_t *t, int32_t *outL,
	int32_t *outR, uint32_t n)
{
	const uint8_t *b = t->pbuf;
	const uint32_t size = t->size;
	const int stereo = t->stereo;
	const int32_t vol = t->vol;
	uint32_t p = t->pos, i = 0;
	if (n == 0) return;
	while (i < n) {
		uint32_t len = size - p;
		if (len > n - i) len = n - i;
		if (stereo) run1x_stereo(b + 3u * p, outL + i, outR + i, len, vol << 4);
		else        run1x_mono(b, p, outL + i, len, vol);
		i += len;
		p += len;
		if (p >= size) p = 0;
	}
	/* last consumed frame */
	int32_t xl, xr = t->x0[1];
	pk_frame(b, ring_prev(p, size), stereo, &xl, &xr);
	t->pos = p;
	t->x0[0] = (int16_t)xl; t->x0[1] = (int16_t)xr;
}

/* Steady read, any speed: the next frame (at pos) is kept unpacked, so a
 * frame that consumes one source frame unpacks one frame, and one that
 * consumes none unpacks nothing. */
MB_INLINE void read_fast(mb_track_t *t, int32_t *outL, int32_t *outR, uint32_t n, const int stereo)
{
	const uint8_t *b = t->pbuf;
	const uint32_t size = t->size, speed = t->speed;
	const int32_t vol = t->vol;
	uint32_t p = t->pos, acc = t->acc;
	int32_t xl = t->x0[0], xr = t->x0[1], nl, nr = 0;
	pk_frame(b, p, stereo, &nl, &nr);
	for (uint32_t i = 0; i < n; i++) {
		acc += speed;
		uint32_t k = acc >> 8;
		acc = (uint8_t)acc;
		if (k) {
			p += k;
			while (p >= size) p -= size;  /* k <= 4: once, but for rings under 4 frames */
			if (k == 1u) { xl = nl; xr = nr; }
			else pk_frame(b, ring_prev(p, size), stereo, &xl, &xr);
			pk_frame(b, p, stereo, &nl, &nr);
		}
		int32_t f = (int32_t)acc;
		int32_t l = xl + (((nl - xl) * f + 128) >> 8);
		outL[i] = (l * vol) >> 8;
		if (stereo) {
			int32_t rr = xr + (((nr - xr) * f + 128) >> 8);
			outR[i] = (rr * vol) >> 8;
		}
	}
	t->pos = p; t->acc = (uint16_t)acc;
	t->x0[0] = (int16_t)xl;
	if (stereo) t->x0[1] = (int16_t)xr;
}

static void __attribute__((noinline)) MB_RAM_FUNC(read_fast_mono)(mb_track_t *t, int32_t *outL,
	int32_t *outR, uint32_t n)
{
	read_fast(t, outL, outR, n, 0);
}

static void __attribute__((noinline)) MB_RAM_FUNC(read_fast_stereo)(mb_track_t *t, int32_t *outL,
	int32_t *outR, uint32_t n)
{
	read_fast(t, outL, outR, n, 1);
}

/* Per-frame read with mlr.c's underrun, volume glide and wrap handling. */
static uint32_t __attribute__((noinline)) MB_RAM_FUNC(read_general)(mb_track_t *t, int32_t *outL,
	int32_t *outR, uint32_t n, uint32_t avail, uint32_t wrap_k, mb_read_info_t *info)
{
	const uint8_t *b = t->pbuf;
	const uint32_t size = t->size, speed = t->speed;
	const int stereo = t->stereo;
	uint32_t p = t->pos, acc = t->acc, vol = t->vol, vol_target = t->vol_target;
	int32_t xl = t->x0[0], xr = t->x0[1];
	uint32_t cons = 0, under = 0, i = 0;
	bool wrapped = false;
	while (i < n) {
		acc += speed;
		uint32_t k = acc >> 8;
		acc &= 255u;
		if (k) {
			uint32_t c = k <= avail ? k : avail;
			under += k - c;
			if (c) {
				avail -= c;
				cons += c;
				p += c;
				while (p >= size) p -= size;
				pk_frame(b, ring_prev(p, size), stereo, &xl, &xr);
			}
		}
		int32_t f = (int32_t)acc;
		int32_t l = xl, rr = xr;
		if (f && avail) {
			int32_t nl, nr = 0;
			pk_frame(b, p, stereo, &nl, &nr);
			l = xl + (((nl - xl) * f + 128) >> 8);
			if (stereo) rr = xr + (((nr - xr) * f + 128) >> 8);
		}
		if (vol != vol_target) {
			if (vol < vol_target) {
				vol += 4;
				if (vol > vol_target) vol = vol_target;
			} else {
				if (vol < 4) vol = vol_target;
				else         vol -= 4;
				if (vol < vol_target) vol = vol_target;
			}
		}
		outL[i] = (l * (int32_t)vol) >> 8;
		if (stereo) outR[i] = (rr * (int32_t)vol) >> 8;
		i++;
		if (cons >= wrap_k) { wrapped = true; break; }
	}
	t->pos = p; t->acc = (uint16_t)acc; t->vol = (uint16_t)vol;
	t->x0[0] = (int16_t)xl; t->x0[1] = (int16_t)xr;
	info->consumed = cons;
	info->underruns = under;
	info->wrapped = wrapped;
	return i;
}

/* Source frames the next n frames consume: (acc + n * speed) >> 8. */
MB_INLINE uint32_t block_consumption(const mb_track_t *t, uint32_t n)
{
	return ((uint32_t)t->acc + n * (uint32_t)t->speed) >> 8;
}

uint32_t MB_RAM_FUNC(mb_read)(mb_track_t *t, int32_t *outL, int32_t *outR, uint32_t n,
                              uint32_t avail, uint32_t wrap_k, mb_read_info_t *info)
{
	uint32_t total = block_consumption(t, n);
	if (t->vol == t->vol_target && total < avail && total < wrap_k) {
		if (t->speed == 256u && t->acc == 0u) read_1x(t, outL, outR, n);
		else if (t->stereo) read_fast_stereo(t, outL, outR, n);
		else                read_fast_mono(t, outL, outR, n);
		info->consumed = total;
		info->underruns = 0;
		info->wrapped = false;
		return n;
	}
	return read_general(t, outL, outR, n, avail, wrap_k, info);
}

/* ------------------------------------------------------------------ */
/* Route                                                              */
/* ------------------------------------------------------------------ */

/* Ladder over a block, one channel, states and coefficients in locals,
 * mixed straight into one or two accumulators. */
static void __attribute__((noinline)) MB_RAM_FUNC(ladder_block_checked)(const mb_track_t *t, int32_t *st,
	const int32_t *in, uint32_t n, int32_t *mA, int32_t gA, uint32_t shA,
	int32_t *mB, int32_t gB, uint32_t shB, int both)
{
	for (uint32_t i = 0; i < n; i++) {
		int32_t u = ladder_frame(st, t, in[i]);
		mA[i] += shA ? lpf_pan_mul(u, gA) : u;
		if (both) mB[i] += shB ? lpf_pan_mul(u, gB) : u;
	}
}

MB_INLINE void ladder_block(const mb_track_t *t, int32_t *st, const int32_t *in, uint32_t n,
                            int32_t *mA, int32_t gA, uint32_t shA,
                            int32_t *mB, int32_t gB, uint32_t shB, const int both)
{
	if (!lpf_block_plain(t, st)) {  /* frame by frame, with the overflow guard */
		ladder_block_checked(t, st, in, n, mA, gA, shA, mB, gB, shB, both);
		return;
	}
	const int32_t g = t->lpf_g, g4r = t->lpf_g4r;
	const int32_t c0 = t->lpf_c[0], c1 = t->lpf_c[1], c2 = t->lpf_c[2], c3 = t->lpf_c[3];
	int32_t s0 = st[0], s1 = st[1], s2 = st[2], s3 = st[3];
	const int32_t *end = in + n;
	do {  /* n >= 1 */
		int32_t s = *in++;
		/* summed one term at a time: GCC then keeps it in one register */
		int32_t y4 = (s * g4r) >> 15;
		y4 += ((s0 >> 4) * c0) >> 15;
		y4 += ((s1 >> 4) * c1) >> 15;
		y4 += ((s2 >> 4) * c2) >> 15;
		y4 += ((s3 >> 4) * c3) >> 15;
		int32_t u = lpf_drive(s - y4);
		int32_t v, y;
		v = lpf_mul(u - s0, g); y = v + s0; s0 = y + v; u = y;
		v = lpf_mul(u - s1, g); y = v + s1; s1 = y + v; u = y;
		v = lpf_mul(u - s2, g); y = v + s2; s2 = y + v; u = y;
		v = lpf_mul(u - s3, g); y = v + s3; s3 = y + v; u = y;
		u >>= 3;
		*mA++ += (u * gA) >> shA;
		if (both) *mB++ += (u * gB) >> shB;
	} while (in != end);
	st[0] = s0; st[1] = s1; st[2] = s2; st[3] = s3;
}

MB_INLINE void gain_block(const int32_t *in, uint32_t n, int32_t *mA, int32_t gA, uint32_t shA,
                          int32_t *mB, int32_t gB, uint32_t shB, const int both)
{
	for (uint32_t i = 0; i < n; i++) {
		int32_t s = in[i];
		mA[i] += (s * gA) >> shA;
		if (both) mB[i] += (s * gB) >> shB;
	}
}

/* mlr.c adds s * g >> 15, or s itself at unity gain (which also keeps a
 * filtered |s| >= 2^16 from overflowing): the same as s * gain >> shift
 * with these, chosen once per block. */
MB_INLINE int32_t gain_mul(uint16_t g) { return g == 32768u ? 1 : (int32_t)g; }
MB_INLINE uint32_t gain_shift(uint16_t g) { return g == 32768u ? 0u : 15u; }

MB_INLINE uint16_t pan_slew(uint16_t cur, uint16_t target)
{
	if (cur < target) return (uint16_t)((uint32_t)(target - cur) > 64u ? cur + 64u : target);
	return (uint16_t)((uint32_t)(cur - target) > 64u ? cur - 64u : target);
}

/* Per-frame route: filter glide, balance glide and gain slew. */
static void route_general(mb_track_t *t, const int32_t *inL, const int32_t *inR,
                          int32_t *mixL, int32_t *mixR, uint32_t n)
{
	const int stereo = t->stereo;
	for (uint32_t i = 0; i < n; i++) {
		if (t->lpf_pos != t->lpf_target) {
			uint32_t pos = t->lpf_pos, target = t->lpf_target, step = t->lpf_step;
			if (pos < target) pos = (target - pos > step) ? pos + step : target;
			else              pos = (pos - target > step) ? pos - step : target;
			t->lpf_pos = pos;
			mb_lpf_set_coef(t, mb_lpf_coef_at(pos));
		}
		int32_t sl = inL[i], sr = stereo ? inR[i] : 0;
		if (t->lpf_g >= 32768u) {
			int32_t *st = t->lpf_s[0];
			st[0] = st[1] = st[2] = st[3] = sl * 16;
			if (stereo) {
				st = t->lpf_s[1];
				st[0] = st[1] = st[2] = st[3] = sr * 16;
			}
		} else {
			sl = ladder_frame(t->lpf_s[0], t, sl);
			if (stereo) sr = ladder_frame(t->lpf_s[1], t, sr);
		}
		if (t->pan_pos != t->pan_target) {
			const int32_t step = t->pan_step;
			int32_t d = t->pan_target - t->pan_pos;
			t->pan_pos = (d > step) ? t->pan_pos + step : (d < -step) ? t->pan_pos - step : t->pan_target;
			if (t->pan_update) t->pan_update(t->pan_ctx, t->pan_pos, &t->pan_gl, &t->pan_gr);
		}
		uint16_t gl = t->pan_gl_cur, gr = t->pan_gr_cur;
		if (gl != t->pan_gl) t->pan_gl_cur = gl = pan_slew(gl, t->pan_gl);
		if (gr != t->pan_gr) t->pan_gr_cur = gr = pan_slew(gr, t->pan_gr);
		if (!stereo) sr = sl;
		if (gl) mixL[i] += (gl == 32768u) ? sl : lpf_pan_mul(sl, gl);
		if (gr) mixR[i] += (gr == 32768u) ? sr : lpf_pan_mul(sr, gr);
	}
}

void MB_RAM_FUNC(mb_route)(mb_track_t *t, const int32_t *inL, const int32_t *inR,
                           int32_t *mixL, int32_t *mixR, uint32_t n)
{
	if (n == 0) return;
	if (t->lpf_pos != t->lpf_target || t->pan_pos != t->pan_target ||
	    t->pan_gl_cur != t->pan_gl || t->pan_gr_cur != t->pan_gr) {
		route_general(t, inL, inR, mixL, mixR, n);
		return;
	}
	const int32_t gl = gain_mul(t->pan_gl), gr = gain_mul(t->pan_gr);
	const uint32_t shl = gain_shift(t->pan_gl), shr = gain_shift(t->pan_gr);
	if (t->lpf_g >= 32768u) {
		/* open: passthrough, states follow the signal (only the last frame
		 * leaves a trace) */
		int32_t ql = inL[n - 1] * 16;
		int32_t *st = t->lpf_s[0];
		st[0] = st[1] = st[2] = st[3] = ql;
		if (t->stereo) {
			int32_t qr = inR[n - 1] * 16;
			st = t->lpf_s[1];
			st[0] = st[1] = st[2] = st[3] = qr;
			gain_block(inL, n, mixL, gl, shl, 0, 0, 0, 0);
			gain_block(inR, n, mixR, gr, shr, 0, 0, 0, 0);
		} else {
			gain_block(inL, n, mixL, gl, shl, mixR, gr, shr, 1);
		}
		return;
	}
	if (t->stereo) {
		ladder_block(t, t->lpf_s[0], inL, n, mixL, gl, shl, 0, 0, 0, 0);
		ladder_block(t, t->lpf_s[1], inR, n, mixR, gr, shr, 0, 0, 0, 0);
	} else {
		ladder_block(t, t->lpf_s[0], inL, n, mixL, gl, shl, mixR, gr, shr, 1);
	}
}

uint32_t MB_RAM_FUNC(mb_render)(mb_track_t *t, int32_t *mixL, int32_t *mixR, uint32_t n,
                                uint32_t avail, uint32_t wrap_k, uint32_t *consumed)
{
	if (n == 0 || n > MB_MAX_BLOCK) return 0;
	uint32_t total = block_consumption(t, n);
	if (total >= avail || total >= wrap_k) return 0;
	int32_t bl[MB_MAX_BLOCK], br[MB_MAX_BLOCK];
	mb_read_info_t info;
	mb_read(t, bl, br, n, avail, wrap_k, &info);
	mb_route(t, bl, br, mixL, mixR, n);
	*consumed = info.consumed;
	return n;
}
