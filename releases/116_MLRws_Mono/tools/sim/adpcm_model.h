/*
 * What a track's ADPCM stream in flash must hold, for the host tests: the
 * 6-bit codes and the keyframes, built with the engine's own codec
 * (adpcm.h) the way mlr.c builds them.
 *
 * A take encodes its input from a fresh encoder, with a keyframe (the
 * encoder state) every MLR_KEYFRAME_INTERVAL samples. An overdub pass
 * decodes the old codes from keyframe 0 (what the refill plays), mixes the
 * input in, and re-encodes from keyframe 0; the keyframes it reaches replace
 * the old ones. A pass that ends early (a junction) leaves the old codes and
 * keyframes after the point it reached.
 */
#ifndef SIM_ADPCM_MODEL_H
#define SIM_ADPCM_MODEL_H
#include <stdlib.h>
#include <string.h>
#include "mlr.h"

typedef struct {
	uint32_t n;            /* samples */
	uint32_t nkf;          /* keyframes in the header */
	uint8_t *code;         /* n codes */
	adpcm_state_t *kf;     /* MLR_MAX_KEYFRAMES */
} amodel_t;

static void amodel_alloc(amodel_t *m)
{
	m->n = m->nkf = 0;
	m->code = calloc(MLR_MAX_SAMPLES + 8, 1);
	m->kf = calloc(MLR_MAX_KEYFRAMES + 1, sizeof *m->kf);
}

static void amodel_copy(amodel_t *d, const amodel_t *s)
{
	d->n = s->n;
	d->nkf = s->nkf;
	memcpy(d->code, s->code, s->n);
	memcpy(d->kf, s->kf, (MLR_MAX_KEYFRAMES + 1) * sizeof *d->kf);
}

/* A take of n 16-bit-scale samples (mlr.c rec_push16). */
static void amodel_take(amodel_t *m, const int16_t *in, uint32_t n)
{
	adpcm_state_t e = { 0, 0 };
	m->n = n;
	m->kf[0] = e;
	m->nkf = 1;
	for (uint32_t q = 0; q < n; q++) {
		m->code[q] = adpcm_encode(in[q], &e);
		if ((q + 1) % MLR_KEYFRAME_INTERVAL == 0 && m->nkf < MLR_MAX_KEYFRAMES)
			m->kf[m->nkf++] = e;
	}
}

/* Sequential decode from keyframe 0, as forward playback from the start. */
static void amodel_decode(const amodel_t *m, int16_t *out)
{
	adpcm_state_t d = m->kf[0];
	for (uint32_t q = 0; q < m->n; q++) out[q] = adpcm_decode(m->code[q], &d);
}

/* One overdub pass in progress. */
typedef struct {
	adpcm_state_t dec, enc;   /* old codes in, new codes out */
	uint32_t pos;             /* samples re-encoded this pass */
	adpcm_state_t kf[MLR_MAX_KEYFRAMES + 1];
} apass_t;

static void apass_begin(apass_t *p, const amodel_t *m)
{
	p->dec = p->enc = m->kf[0];
	p->pos = 0;
}

/* The old value of stored sample q (the pass decodes them in order). */
static int16_t apass_old(apass_t *p, const amodel_t *m, uint32_t q)
{
	return adpcm_decode(m->code[q], &p->dec);
}

/* What od_step writes for stored sample q: v at 16-bit scale. */
static void apass_put(apass_t *p, amodel_t *m, uint32_t q, int32_t v)
{
	m->code[q] = adpcm_encode((int16_t)v, &p->enc);
	p->pos = q + 1;
	if (p->pos % MLR_KEYFRAME_INTERVAL == 0 && p->pos / MLR_KEYFRAME_INTERVAL < MLR_MAX_KEYFRAMES)
		p->kf[p->pos / MLR_KEYFRAME_INTERVAL] = p->enc;
}

/* The pass ends (at the end of the track, or early): the keyframes it
 * reached go to the header, the rest stay. */
static void apass_end(apass_t *p, amodel_t *m)
{
	for (uint32_t k = 1; k <= p->pos / MLR_KEYFRAME_INTERVAL && k < MLR_MAX_KEYFRAMES; k++)
		m->kf[k] = p->kf[k];
	p->pos = 0;
}

/* mlr.c od_step's mix (dub q8, input at 12-bit scale), 16-bit scale. */
static int32_t amodel_od_mix(int16_t old, int16_t in12, uint16_t dub)
{
	int32_t v = ((old * (int32_t)dub) >> 8) + (int32_t)in12 * 16;
	if (v >  (2047 << 4)) v =  (2047 << 4);
	if (v < -(2048 << 4)) v = -(2048 << 4);
	return v;
}

/* Compare flash (header + audio) with the model. Returns the number of
 * codes that differ (first in *first), or -1 if the keyframes differ (index
 * in *first). */
static long amodel_compare(const amodel_t *m, const mlr_track_header_t *h, const uint8_t *audio, uint32_t *first)
{
	uint32_t nkf = h->num_keyframes < m->nkf ? h->num_keyframes : m->nkf;
	for (uint32_t k = 0; k < nkf; k++) {
		if (h->keyframes[k].ch[0].predictor != m->kf[k].predictor ||
		    h->keyframes[k].ch[0].step_index != m->kf[k].step_index) {
			*first = k;
			return -1;
		}
	}
	long bad = 0;
	for (uint32_t q = 0; q < m->n; q++) {
		if (adpcm_code_at(audio, q) != m->code[q]) {
			if (!bad) *first = q;
			bad++;
		}
	}
	return bad;
}

#endif
