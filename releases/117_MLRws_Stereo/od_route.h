/* Input routing of a take's source and an overdub pass (main.cpp's audio
 * loop), kept apart so the host test checks it (tools/sim/test_od_route.c,
 * make -f od_route.mk test). Pure functions, inlined into the caller (RAM
 * code there). Needs mlr.h (MLR_CH_*). */
#ifndef OD_ROUTE_H
#define OD_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

/* Record source for a track's recorded_channel. A+B is a saturating full
 * sum: each input stays at unity and Knob X tames hot signals. */
static inline __attribute__((always_inline)) int16_t record_source_in(uint8_t ch, int in1, int in2)
{
	if (ch == MLR_CH_AB) {
		int sum = in1 + in2;
		if (sum >  2047) sum =  2047;
		if (sum < -2048) sum = -2048;
		return (int16_t)sum;
	}
	return (int16_t)((ch == MLR_CH_B) ? in2 : in1);
}

/* A 12-bit input through Knob X (level 0..255), saturated to 12 bits. */
static inline __attribute__((always_inline)) int16_t od_gain12(int in, uint16_t level)
{
	int32_t v = ((int32_t)in * (int32_t)level) >> 8;
	if (v > 2047) v = 2047;
	if (v < -2048) v = -2048;
	return (int16_t)v;
}

/* What an overdub pass mixes into its track (mlr_od_input, mlr_od_input_r),
 * 12-bit, Knob X applied. src_ch: the source the grid picks (grid_rec_source:
 * the arm key's In 1 / In 2 / A+B in dual mono, A+B in stereo mode).
 * Stereo input mode and a stereo track: In 1 into L, In 2 into R. Else the
 * one source into both (a mono track uses L only; a stereo track in dual
 * mono gets the source in both channels). */
static inline __attribute__((always_inline)) void od_route(bool stereo_mode, uint32_t track_ch, uint8_t src_ch,
	int in1, int in2, uint16_t level, int16_t *l, int16_t *r)
{
	if (track_ch > 1u && stereo_mode) {
		*l = od_gain12(in1, level);
		*r = od_gain12(in2, level);
		return;
	}
	*l = *r = od_gain12(record_source_in(src_ch, in1, in2), level);
}

#endif
