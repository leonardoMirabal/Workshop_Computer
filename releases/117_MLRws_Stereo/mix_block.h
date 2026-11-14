/*
 * MLRws block mixer kernel: renders one track for a block of output frames
 * (mono or true stereo) into a pair of mix accumulators.
 *
 * Per output frame, in mlr.c's per-sample order:
 *   read:  advance a Q8 speed accumulator, consume whole source frames from
 *          a ring of packed 12-bit samples (forward through the ring),
 *          linear interpolation (Q8, rounded) between the last consumed
 *          frame and the next one, volume glide (+-4 per frame) and volume
 *          (Q8);
 *   route: filter glide (one coefficient set per frame), the 3-pole ladder
 *          low-pass per channel (same arithmetic as mlr.c's
 *          mix_track_route), balance glide and gain slew, then
 *          mixL += L * gl >> 15, mixR += R * gr >> 15 (a mono track sends its
 *          one channel to both).
 *
 * Everything is integer, 32-bit, and bit-exact with the per-sample engine
 * (tools/sim/test_mix_block.c checks it). No division in the steady path;
 * a filter glide recomputes the coefficients every frame (one divide), as
 * the per-sample engine does.
 *
 * Use:
 *   - Steady block (no wrap, no underrun, no fade or crossfade to apply):
 *     mb_render(). It returns 0 without touching anything when the block
 *     would reach the wrap point or the end of the ring data.
 *   - The ring holds raw packed 12-bit PCM (pcm12.h), as core 1 copies it
 *     from flash: the read unpacks. It is consumed forward only (mlr.c's
 *     core 1 fills it in play order, reverse playback included), and its
 *     size need not be a power of two.
 *   - Otherwise: mb_read() into a frame buffer (stops right after the frame
 *     that wraps, so the caller can start a fade there), apply fades or
 *     crossfades to the buffer per frame, then mb_route() the frames.
 *   - A muted track: mb_read() only (the per-sample engine still advances
 *     the ring and the volume glide of a muted track, but not its filter or
 *     balance).
 */
#ifndef MIX_BLOCK_H
#define MIX_BLOCK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MB_MAX_BLOCK  32u          /* frames per call, at most */
#define MB_LPF_SLOTS  5u
#define MB_LPF_OPEN   (MB_LPF_SLOTS - 1u)

/* Balance glide hook: new target gains (Q15) for a balance position (same
 * units as mlr.c's pan_pos, 1/2^20 step). Called once per frame while the
 * position glides. NULL keeps the target gains as they are. */
typedef void (*mb_pan_fn)(void *ctx, int32_t pan_pos, uint16_t *gl, uint16_t *gr);

typedef struct mb_track {
	/* source ring: raw 12-bit PCM bytes (pcm12.h), sample n at bit 12n,
	 * little-endian; a mono frame is one sample (two in three bytes), a
	 * stereo frame is L then R (three bytes). Ring frame p starts at byte
	 * pcm12_byte_of(p) (mono) or 3p (stereo); any alignment. The ring holds
	 * `size` frames (mono: an even number, so a frame never straddles its
	 * end), any size >= 2. Samples read back at 16-bit scale (code << 4, as
	 * pcm12_at). */
	const uint8_t *pbuf;
	uint32_t size;          /* ring size in frames */
	uint32_t pos;           /* ring frame consumed next, 0 .. size - 1 */
	uint16_t acc;           /* speed accumulator fraction, 0..255 */
	uint16_t speed;         /* Q8, 256 = 1x, at most 4x */
	uint8_t  stereo;        /* 1: L/R frames */
	int16_t  x0[2];         /* last consumed frame (mlr.c last_pcm) */

	uint16_t vol;           /* Q8, glides +-4 per frame to vol_target */
	uint16_t vol_target;

	/* ladder filter, as mlr_track_t; set with mb_lpf_set_coef() */
	uint16_t lpf_g, lpf_g3, lpf_r, lpf_g3r, lpf_c[4];
	uint32_t lpf_pos, lpf_target, lpf_step;  /* slot << 20, glide per frame */
	int32_t  lpf_s[2][4];   /* states per channel, Q4 */

	/* balance: target gains, current (slewed 64 per frame) gains, glide */
	uint16_t pan_gl, pan_gr, pan_gl_cur, pan_gr_cur;
	int32_t  pan_pos, pan_target, pan_step;
	mb_pan_fn pan_update;
	void    *pan_ctx;
} mb_track_t;

typedef struct {
	uint32_t consumed;      /* source frames consumed (ring position moved by this) */
	uint32_t underruns;     /* frames that were due but not in the ring */
	bool     wrapped;       /* the last frame read is the one that wrapped */
} mb_read_info_t;

/* Ladder coefficient table for the build rate (MLR_SAMPLE_RATE_HZ, default
 * 32 kHz) and the helpers that fill a track's coefficients, same math as
 * mlr.c's lpf_coef / lpf_coef_at / lpf_set_coef. */
extern const uint16_t mb_lpf_coef[MB_LPF_SLOTS];
uint16_t mb_lpf_coef_at(uint32_t pos);
void     mb_lpf_set_coef(mb_track_t *t, uint16_t g);

/*
 * Read up to n frames (n <= MB_MAX_BLOCK) into outL[] / outR[] (outR is
 * not written for a mono track): source frame, interpolation, volume glide
 * and volume, nothing else. avail: frames in the ring from t->r on (in the
 * read direction); an underrun holds the last frame as mlr.c does. wrap_k:
 * the wrap happens on the wrap_k-th consumption from here (forward:
 * loop_end - playhead; reverse: playhead - loop_start + 1; at least 1;
 * UINT32_MAX: none). Reading stops right after the frame that reaches it,
 * with info->wrapped set; the frames consumed after the wrap in that frame
 * are info->consumed - wrap_k. Returns the frames read.
 */
uint32_t mb_read(mb_track_t *t, int32_t *outL, int32_t *outR, uint32_t n,
                 uint32_t avail, uint32_t wrap_k, mb_read_info_t *info);

/* Filter, balance and mix n frames that mb_read() produced (possibly faded
 * by the caller in between). */
void mb_route(mb_track_t *t, const int32_t *inL, const int32_t *inR,
              int32_t *mixL, int32_t *mixR, uint32_t n);

/*
 * The whole block in one call (mb_read + mb_route through a stack buffer,
 * with fast loops when nothing glides). Returns n, or 0 with nothing done
 * if the block would reach wrap_k or use all of avail (the caller then
 * uses mb_read / mb_route). *consumed gets the source frames consumed.
 */
uint32_t mb_render(mb_track_t *t, int32_t *mixL, int32_t *mixR, uint32_t n,
                   uint32_t avail, uint32_t wrap_k, uint32_t *consumed);

#ifdef __cplusplus
}
#endif
#endif
