/**
 * adpcm.h — 6-bit ADPCM codec (header-only).
 *
 * IMA-style adaptive step (the standard 89-entry step table), widened to a
 * 6-bit code: sign + 5 magnitude bits, so the quantizer is 4x finer than
 * 4-bit IMA. The step-index table was tuned in simulation on piano, drums,
 * a sweep and quiet piano at 24 kHz (+3..+8 dB SNR below 8 kHz over 4-bit
 * IMA at 32 kHz, same bitrate per track). Four codes pack into three bytes.
 */

#ifndef ADPCM_H
#define ADPCM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADPCM_CODE_BITS 6
#define ADPCM_SIGN      0x20u
#define ADPCM_MAG_MASK  0x1Fu

typedef struct {
	int16_t predictor;
	int8_t  step_index;
} adpcm_state_t;

static const int16_t ima_step_table[89] = {
	7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,
	50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,
	337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,
	1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,
	6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,
	22385,24623,27086,29794,32767
};

/* Step-index change per magnitude (0..31): small codes shrink the step,
 * large ones grow it. */
static const int8_t adpcm_index_table[32] = {
	-1, -1, -1, -1, -1,  1,  2,  2,  3,  3,  4,  4,  5,  6,  6,  7,
	 7,  8,  8,  9,  9, 10, 10, 11, 12, 12, 13, 13, 14, 14, 15, 15
};

static inline int adpcm_clamp_index(int idx) {
	if (idx < 0)  return 0;
	if (idx > 88) return 88;
	return idx;
}

static inline int16_t adpcm_clamp16(int32_t v) {
	if (v > 32767)  return 32767;
	if (v < -32768) return -32768;
	return (int16_t)v;
}

/* Reconstruction step for a magnitude: step/32 plus step, step/2 .. step/16
 * for its set bits (mid-rise, the same in the encoder and the decoder). */
static inline int adpcm_delta(int step, unsigned mag)
{
	int delta = step >> 5;
	if (mag & 16) delta += step;
	if (mag & 8)  delta += step >> 1;
	if (mag & 4)  delta += step >> 2;
	if (mag & 2)  delta += step >> 3;
	if (mag & 1)  delta += step >> 4;
	return delta;
}

/** Encode one 16-bit sample -> 6-bit code. Updates state. */
static inline uint8_t adpcm_encode(int16_t sample, adpcm_state_t *s)
{
	int step = ima_step_table[s->step_index];
	int diff = sample - s->predictor;
	unsigned code = 0;

	if (diff < 0) {
		code = ADPCM_SIGN;
		diff = -diff;
	}
	if (diff >= step)      { code |= 16; diff -= step; }
	if (diff >= step >> 1) { code |= 8;  diff -= step >> 1; }
	if (diff >= step >> 2) { code |= 4;  diff -= step >> 2; }
	if (diff >= step >> 3) { code |= 2;  diff -= step >> 3; }
	if (diff >= step >> 4) { code |= 1; }

	/* reconstruct (same as decode) to keep encoder/decoder in sync */
	int delta = adpcm_delta(step, code & ADPCM_MAG_MASK);
	int32_t pred = s->predictor;
	pred += (code & ADPCM_SIGN) ? -delta : delta;
	s->predictor  = adpcm_clamp16(pred);
	s->step_index = (int8_t)adpcm_clamp_index(s->step_index + adpcm_index_table[code & ADPCM_MAG_MASK]);

	return (uint8_t)code;
}

/** Decode one 6-bit code -> 16-bit sample. Updates state. */
static inline int16_t adpcm_decode(uint8_t code, adpcm_state_t *s)
{
	int step = ima_step_table[s->step_index];
	int delta = adpcm_delta(step, code & ADPCM_MAG_MASK);
	int32_t pred = s->predictor;
	pred += (code & ADPCM_SIGN) ? -delta : delta;
	s->predictor  = adpcm_clamp16(pred);
	s->step_index = (int8_t)adpcm_clamp_index(s->step_index + adpcm_index_table[code & ADPCM_MAG_MASK]);
	return s->predictor;
}

/* Packing: sample n's code sits at bit 6n of the stream, little-endian
 * (four codes in three bytes). */
static inline uint32_t adpcm_bytes_for(uint32_t samples)
{
	return (samples * ADPCM_CODE_BITS + 7u) >> 3;
}

/** The code of sample n in a packed stream. */
static inline uint8_t adpcm_code_at(const uint8_t *data, uint32_t n)
{
	uint32_t bit = n * ADPCM_CODE_BITS;
	const uint8_t *p = data + (bit >> 3);
	uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
	return (uint8_t)((v >> (bit & 7u)) & 0x3Fu);
}

#ifdef __cplusplus
}
#endif

#endif /* ADPCM_H */
