/**
 * pcm12.h — 12-bit PCM track storage (header-only).
 *
 * Samples are stored as their top 12 bits (the card's ADC and DAC are
 * 12-bit), no codec. Sample n sits at bit 12n of the stream, little-endian:
 * two samples in three bytes. A track's frame is `channels` samples in a
 * row (mono: one, stereo: L then R, three bytes), so frame f, channel c is
 * sample f * channels + c. Any sample can be read directly: there is no
 * decoder state and seeking is just an address.
 */

#ifndef PCM12_H
#define PCM12_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PCM12_BITS 12

/* Bytes that hold `samples` packed samples (the last byte may be half used). */
static inline uint32_t pcm12_bytes_for(uint32_t samples)
{
	return (samples * PCM12_BITS + 7u) >> 3;
}

/* Byte where sample n starts (bit 12n). */
static inline uint32_t pcm12_byte_of(uint32_t n)
{
	return n + (n >> 1);
}

/* A 16-bit-scale sample as a 12-bit code: rounded to the nearest step of 16
 * and clamped to the 12-bit range. */
static inline uint32_t pcm12_from16(int32_t s16)
{
	int32_t v = (s16 + 8) >> 4;
	if (v >  2047) v =  2047;
	if (v < -2048) v = -2048;
	return (uint32_t)v & 0xFFFu;
}

/* Sample n of a packed stream, back at 16-bit scale (code << 4). */
static inline int16_t pcm12_at(const uint8_t *data, uint32_t n)
{
	const uint8_t *p = data + pcm12_byte_of(n);
	uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
	if (n & 1u) v >>= 4;
	return (int16_t)((int32_t)(v << 20) >> 16);
}

/* The 12-bit code of sample n (0..0xFFF). */
static inline uint32_t pcm12_code_at(const uint8_t *data, uint32_t n)
{
	const uint8_t *p = data + pcm12_byte_of(n);
	uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
	if (n & 1u) v >>= 4;
	return v & 0xFFFu;
}

/* Store a 12-bit code as sample n, leaving the other half of the shared
 * byte as it is (a reader of the neighbouring sample sees no change). */
static inline void pcm12_put_code(uint8_t *data, uint32_t n, uint32_t code)
{
	uint8_t *p = data + pcm12_byte_of(n);
	if (n & 1u) {
		p[0] = (uint8_t)((p[0] & 0x0Fu) | ((code & 0x0Fu) << 4));
		p[1] = (uint8_t)(code >> 4);
	} else {
		p[0] = (uint8_t)code;
		p[1] = (uint8_t)((p[1] & 0xF0u) | (code >> 8));
	}
}

#ifdef __cplusplus
}
#endif

#endif /* PCM12_H */
