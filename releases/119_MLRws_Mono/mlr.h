/**
 * mlr.h — MLR track engine v2: ring-buffer streaming playback + JIT flash.
 *
 * Playback always reads from per-track RAM ring buffers (never flash).
 * Core 1 refills rings from flash XIP and handles recording writes.
 * Recording streams ADPCM pages to flash just-in-time with sector
 * erase-ahead, so there is no upfront delay and no flush on stop.
 *
 * Core 0: encode samples, decode from ring buffers (RAM only).
 * Core 1: refill rings from flash, erase/write during recording.
 */

#ifndef MLR_H
#define MLR_H

#include <stdint.h>
#include <stdbool.h>
#include "adpcm.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Constants                                                          */
/* ------------------------------------------------------------------ */

#ifndef MLR_SAMPLE_RATE_HZ
#define MLR_SAMPLE_RATE_HZ     24000u
#endif

#define MLR_NUM_TRACKS         6
#define MLR_GRID_COLS          16

/* Number of audio channels stored per track. Tracks are mono and can be
 * routed independently to either output in grid mode. */
#define MLR_NUM_CHANNELS       1

/* Flash layout — 2 MB total.
 * Firmware reserve and track size are set from CMake so the build can
 * validate the flash partition and fail if the program grows too large. */
#ifndef MLR_FIRMWARE_RESERVE
#define MLR_FIRMWARE_RESERVE   (160 * 1024)
#endif
#ifndef MLR_TRACK_FLASH_SIZE
#define MLR_TRACK_FLASH_SIZE   (312 * 1024)
#endif
#define MLR_HEADER_SIZE        4096               /* first sector = header+kf */
#define MLR_AUDIO_SIZE         (MLR_TRACK_FLASH_SIZE - MLR_HEADER_SIZE)
#define MLR_TRACK_OFFSET(t)    (MLR_FIRMWARE_RESERVE + (t) * MLR_TRACK_FLASH_SIZE)

/* ADPCM: 6-bit codes, four mono samples in three bytes (adpcm.h). */
#define MLR_MAX_SAMPLES        (MLR_AUDIO_SIZE * 8u / ADPCM_CODE_BITS)

/* Keyframes every N sample-frames for instant seeking */
#define MLR_KEYFRAME_INTERVAL  1024
#define MLR_MAX_KEYFRAMES      ((MLR_MAX_SAMPLES / MLR_KEYFRAME_INTERVAL) + 1)

/* Per-track playback ring buffer (decoded PCM, consumed by core 0) */
#define MLR_RING_SAMPLES       8192  /* frames (~341ms at 24kHz mono); power-of-two keeps ring indexing cheap */
#define MLR_DECLICK_SHIFT      4
#define MLR_DECLICK_SAMPLES    (1u << MLR_DECLICK_SHIFT)  /* 16-sample crossfade */
#define MLR_FADE_SAMPLES       ((int)(MLR_SAMPLE_RATE_HZ / 400u))  /* 2.5ms V-fade samples (total 5ms); signed: scales signed samples */
#define MLR_SEEK_PREVIEW_SHIFT 7
#define MLR_SEEK_PREVIEW_SAMPLES (1u << MLR_SEEK_PREVIEW_SHIFT) /* CUT-page overlap crossfade bridge */
#define MLR_SEEK_PRIME_SAMPLES (MLR_KEYFRAME_INTERVAL * 2)  /* post-seek refill to cover direction changes */
/* Old audio a cut keeps in the ring for core 0 until the handoff and its
 * crossfade (at 4x: ~1500 frames at 32 kHz); the rest is dropped so the
 * prime always fits. */
#define MLR_SEEK_KEEP_SAMPLES  2048u
#define MLR_PERF_UI_SECTIONS   8

/* CV rotation: the seam (recording end -> start) a rotation can put inside a
 * cycle is faded out and back in over this many source samples each side. */
#define MLR_SEAM_XFADE_SAMPLES 128u
#define MLR_ROT_HIST_LEN       8u     /* power of two */
#define MLR_ROT_RANGE_DEFAULT  100u   /* % of the track that +5 V on CV In 2 rotates by */

#define MLR_TRANS_HANDOFF 0x01u
#define MLR_TRANS_FADE    0x02u
#define MLR_TRANS_XFADE   0x04u
#define MLR_TRANS_WRAP    0x08u

/* Recording page ring (ADPCM pages, core 0 fills, core 1 writes) */
#define MLR_PAGE_SIZE          256
#define MLR_PAGE_RING_COUNT    32

/* Flash sector size */
#ifndef MLR_SECTOR_SIZE
#define MLR_SECTOR_SIZE        4096
#endif

/* Track header magic. v4 added record_speed_shift field; 'MLR6' is the
 * 6-bit codec, so 4-bit ('MLR4') tracks from earlier firmware load empty. */
#define MLR_MAGIC              0x4D4C5236  /* 'MLR6' — mono 6-bit ADPCM */
#define MLR_CV1_PITCH_ENABLED_MODE   0u
#define MLR_CV1_PITCH_DISABLED_MODE  1u

/* Header rate_mark byte. Before 1.2.0 this byte was pan_class and only ever
 * held 0..2, so any other value is free. Tracks without MLR_RATE_MARK_24K hold
 * 48 kHz audio from earlier firmware and are converted at boot. */
#define MLR_RATE_MARK_24K            0x80u  /* audio stored at MLR_SAMPLE_RATE_HZ */
#define MLR_RATE_MARK_CONVERTING     0x81u  /* 48 -> 24 kHz conversion interrupted */

/* Per-track record source (recorded_channel). A+B records the two inputs
 * summed into the mono buffer and plays it at unity on both outputs (pan is
 * ignored). Older firmware masks the byte with 0x01, so an A+B track
 * plays there as an A track. */
#define MLR_CH_A               0u   /* Audio In 1 */
#define MLR_CH_B               1u   /* Audio In 2 */
#define MLR_CH_AB              2u   /* Audio In 1 + 2 summed, dual-mono out, pan ignored */
#define MLR_CH_MAX             MLR_CH_AB

/* Unknown channel values fall back to A. */
static inline uint8_t mlr_channel_clamp(uint8_t ch)
{
	return (ch > MLR_CH_MAX) ? (uint8_t)MLR_CH_A : ch;
}

/* ------------------------------------------------------------------ */
/* Pattern / recall / scene constants                                 */
/* ------------------------------------------------------------------ */

#define MLR_NUM_PATTERNS       4
#define MLR_NUM_RECALLS        4
#define MLR_PATTERN_MAX_EVENTS 64

/* Event types stored in pattern/recall event structs */
#define MLR_EVT_CUT            1
#define MLR_EVT_STOP           2
#define MLR_EVT_START          3
#define MLR_EVT_SPEED          4
#define MLR_EVT_REVERSE        5
#define MLR_EVT_LOOP           6
#define MLR_EVT_LOOP_CLR       7
#define MLR_EVT_VOLUME         8
#define MLR_EVT_PAT_PLAY      9   /* param: pattern index in track field */
#define MLR_EVT_PAT_STOP     10   /* param: pattern index in track field */
#define MLR_EVT_RECALL       11   /* param: recall slot in track field */
#define MLR_EVT_RECALL_UNDO  12   /* undo last recall */
#define MLR_EVT_MASTER       13   /* master volume: raw=((track<<8)|param_a), 0..4095 */
#define MLR_EVT_GROUP_CUT    14   /* CUT event broadcast to every member of track's group */
#define MLR_EVT_GROUP_LOOP   15   /* loop-a-section broadcast to every member of track's group */
#define MLR_EVT_GROUP_SPEED  16   /* speed change broadcast to every member of track's group */
#define MLR_EVT_GROUP_REVERSE 17  /* reverse change broadcast to every member of track's group */
#define MLR_EVT_GROUP_VOLUME 18   /* volume change broadcast to every member of track's group */
#define MLR_EVT_CHANNEL      19   /* per-track input/output channel: param_a=0/1 */
#define MLR_EVT_CUT_RELEASE  20   /* CUT key release for CV/pulse gate playback only */
#define MLR_EVT_PAN          21   /* per-track pan: param_a = -MLR_PAN_STEPS..+MLR_PAN_STEPS */
#define MLR_EVT_LPF          22   /* per-track low-pass: param_a = 0..MLR_LPF_SLOTS-1 */

/* Per-track 3-pole (-18 dB/oct) ladder low-pass, Moog style with a little
 * fixed resonance (feedback k = 1, ~+0.7 dB peak at every setting) (grid
 * modes): 5 slots on the REC mixer keys, 0 = darkest (-3 dB at 100 Hz, near
 * closed), 400 Hz, 1.5 kHz, 5 kHz, MLR_LPF_OPEN = fully open (bypassed).
 * Tracks default to open (MLR_LPF_DEFAULT), as in MLRws Stereo. */
#define MLR_LPF_SLOTS          5
#define MLR_LPF_OPEN           (MLR_LPF_SLOTS - 1)
#ifndef MLR_LPF_DEFAULT
#define MLR_LPF_DEFAULT        MLR_LPF_OPEN
#endif
#define MLR_LPF_GLIDE_SAMPLES  (MLR_SAMPLE_RATE_HZ / 20u) /* cutoff glides one key per 50 ms */
#define MLR_PAN_GLIDE_SAMPLES  (MLR_SAMPLE_RATE_HZ / 10u)  /* pan glides one step per 100 ms */

/* Per-track pan (grid modes): -MLR_PAN_STEPS = hard Out 1, 0 = centre,
 * +MLR_PAN_STEPS = hard Out 2, equal-power law. */
#define MLR_PAN_STEPS          6

/* Volume slots: 5 levels (cols 2–6 on REC page). Slot 1 = unity. */
#define MLR_NUM_VOL_SLOTS      5

/* Pattern states */
#define MLR_PAT_IDLE           0
#define MLR_PAT_RECORDING      1
#define MLR_PAT_PLAYING        2
#define MLR_PAT_STOPPED        3   /* has data, not playing */
#define MLR_PAT_ARMED          4   /* waiting for first event to start recording */

/* Scene flash layout — stored after the track area */
#define MLR_SCENE_OFFSET       (MLR_FIRMWARE_RESERVE + MLR_NUM_TRACKS * MLR_TRACK_FLASH_SIZE)
#define MLR_SCENE_MAGIC        0x4D4C5332  /* 'MLS2' */
#ifndef MLR_SCENE_SECTORS
#define MLR_SCENE_SECTORS      3
#endif



/* ------------------------------------------------------------------ */
/* Types                                                              */
/* ------------------------------------------------------------------ */

typedef struct {
	int16_t predictor;
	int8_t  step_index;
	uint8_t _pad;
} mlr_keyframe_t;

/* Per-channel keyframe wrapper; one channel remains for dual-mono tracks. */
typedef struct {
	mlr_keyframe_t ch[MLR_NUM_CHANNELS];
} mlr_keyframe_channels_t;

/* Stored in flash (first sector of each track) */
typedef struct {
	uint32_t              magic;
	uint32_t              sample_count;
	uint32_t              adpcm_bytes;
	uint32_t              num_keyframes;
	int8_t                record_speed_shift;  /* speed at time of recording */
	uint8_t               recorded_channel;    /* MLR_CH_A / MLR_CH_B / MLR_CH_AB: record source (In 1, In 2, In 1 + 2). */
	uint8_t               rate_mark;           /* MLR_RATE_MARK_*; 0..2 (old pan_class) = 48 kHz audio. */
	uint8_t               cv1_pitch_mode;      /* 0/0xFF = update CV1 pitch on cuts, 1 = leave CV1 pitch unchanged. */
	mlr_keyframe_channels_t keyframes[MLR_MAX_KEYFRAMES];
} mlr_track_header_t;

#if defined(__cplusplus)
static_assert(sizeof(mlr_track_header_t) <= MLR_HEADER_SIZE,
	"mlr_track_header_t exceeds MLR_HEADER_SIZE; reduce track size or header contents");
#else
_Static_assert(sizeof(mlr_track_header_t) <= MLR_HEADER_SIZE,
	"mlr_track_header_t exceeds MLR_HEADER_SIZE; reduce track size or header contents");
#endif

/* ---- Pattern / recall event (8 bytes, tightly packed) ---- */
typedef struct {
	uint32_t       timestamp_ms;   /* ms since pattern record started   */
	uint8_t        type;           /* MLR_EVT_*                         */
	uint8_t        track;          /* 0–6                               */
	int8_t         param_a;        /* column (cut), speed_shift, loop_start, reverse */
	int8_t         param_b;        /* loop_end (only for MLR_EVT_LOOP)  */
} mlr_event_t;

/* ---- Timed pattern recorder / player ---- */
typedef struct {
	mlr_event_t    events[MLR_PATTERN_MAX_EVENTS];
	uint16_t       count;          /* number of recorded events          */
	uint16_t       play_idx;       /* next event to fire during playback */
	uint32_t       loop_len_ms;    /* total loop duration in ms          */
	uint32_t       rec_start_ms;   /* absolute time when recording began */
	uint32_t       play_start_ms;  /* absolute time when playback began  */
	uint8_t        state;          /* MLR_PAT_*                          */
	uint8_t        event_flash;    /* decremented by UI; >0 = darken LED */
} mlr_pattern_t;

/* ---- Recall (snapshot — instant replay, no timestamps) ---- */
typedef struct {
	mlr_event_t    events[MLR_PATTERN_MAX_EVENTS];
	uint16_t       count;
	bool           recording;
	bool           has_data;
} mlr_recall_t;

/* ---- Per-track saved state (for scene persistence) ---- */
typedef struct {
	int8_t         speed_shift;
	uint8_t        reverse;        /* bool stored as byte for alignment */
	int8_t         loop_col_start; /* -1 = no loop */
	int8_t         loop_col_end;
	uint8_t        volume_slot;    /* 0..4: mixer column index (grid cols 2..6); slot 1 = unity */
	uint8_t        _pad[3];        /* align to 8 bytes */
} mlr_track_scene_t;

/* Playback ring — decoded PCM, core 1 fills, core 0 reads */
typedef struct {
	volatile uint32_t w;   /* write index in frames (core 1) */
	volatile uint32_t r;   /* read index in frames (core 0) */
	int16_t  buf[MLR_RING_SAMPLES * MLR_NUM_CHANNELS];  /* last: keeps w and r at small offsets */
} mlr_pcm_ring_t;

/* Recording page ring — ADPCM pages, core 0 fills, core 1 flushes */
typedef struct {
	uint8_t  pages[MLR_PAGE_RING_COUNT][MLR_PAGE_SIZE];
	volatile uint8_t w;    /* write slot (core 0) */
	volatile uint8_t r;    /* read slot (core 1) */
	uint32_t fill;         /* bytes in current page */
} mlr_page_ring_t;

/* Rotation used for one core-1 fill wrap (core 1 only). */
typedef struct {
	uint32_t ring_idx;  /* PCM ring index of the first sample after the wrap */
	uint32_t rot;
} mlr_rot_event_t;

/* Per-track state */
typedef struct {
	/* Core 0 hot path first. Thumb-1 loads reach byte fields below 32,
	 * halfwords below 64 and words below 128 without a literal-pool offset;
	 * the PCM ring (16 KB) used to push everything past that. */
	bool           playing;
	bool           muted;               /* true = skip mix, keep position */
	bool           reverse;             /* true = play backwards         */
	bool           stop_pending;        /* ramp to zero before hard stop */
	bool           has_content;
	bool           fade_out_active;
	volatile uint8_t  transition_flags;
	uint8_t        recorded_channel;
	int8_t         pan;                  /* -MLR_PAN_STEPS..+MLR_PAN_STEPS (grid modes; scene) */
	bool           loop_active;
	uint8_t        declick_count;       /* remaining crossfade samples */
	uint8_t        out_hist_pos;        /* next history slot to write */
	uint8_t        declick_hist_pos;    /* frozen history read start for active xfade */
	bool              seek_xfade_active;
	volatile bool     wrap_preview_ready;
	volatile bool  fill_seek_pending;  /* set by cut, core 1 refills */
	volatile bool     seek_handoff_pending;
	volatile bool     seek_serving;     /* core 1 in handle_seek (fill_seek_pending already clear) */
	uint16_t       volume_frac;         /* fixed 8.8: current (slewed)    */
	uint16_t       volume_target;       /* fixed 8.8: target from slot    */
	uint16_t       speed_frac;          /* fixed 8.8: effective playback */
	uint16_t       speed_accum;         /* fractional accumulator        */
	uint16_t       fade_out_count;
	uint16_t       fade_in_count;
	int16_t        last_pcm[MLR_NUM_CHANNELS];  /* held sample for sub-1x speeds */
	int16_t        interp_prev[MLR_NUM_CHANNELS]; /* previous sample for interp */
	int16_t        last_out[MLR_NUM_CHANNELS];   /* last post-volume output sample */
	uint16_t       lpf_g;                /* per-stage TPT coefficient at lpf_pos, Q15 (32768 = open) */
	uint16_t       lpf_g3r;              /* G^3 / (1 + G^3), Q15 */
	uint16_t       lpf_c[4];             /* (1-G) G^(2-k) / (1 + G^3), Q15: state k's share of y3 (c[3] = 0) */
	uint16_t       pan_gl, pan_gr;       /* target gains, Q15 (32768 = unity) */
	uint16_t       pan_gl_cur, pan_gr_cur; /* slewed gains used by the mixer */
	uint16_t          seek_xfade_pos;
	uint32_t       playhead;           /* current sample in track */
	volatile uint32_t lpf_pos;           /* cutoff position, slot << 20 (0 = darkest .. 4 << 20 = open);
	                                      * glides to lpf_target at one key per 50 ms; read by the grid display */
	uint32_t       lpf_target, lpf_step; /* destination (slot << 20) and per-sample step */
	int32_t        lpf_s[4];             /* ladder stage states, Q4 (1/16-sample precision) */
	int32_t        pan_pos;              /* base pan as heard, pan << 20 once the glide lands */
	uint32_t       length_samples;
	uint32_t       loop_start_sample;   /* first sample of sub-loop */
	uint32_t       loop_end_sample;     /* one past last sample     */
	/* Per-sample skip threshold for maybe_start_wrap_preview_xfade(): set by
	 * Core 1 when wrap_preview_ready becomes true, read by Core 0 to skip the
	 * heavy check while the playhead is still far from the wrap boundary. */
	volatile uint32_t wrap_preview_arm_playhead;
	mlr_pcm_ring_t pcm;                /* PCM ring (core 0 reads, core 1 writes) */

	/* metadata (from flash header) */
	uint32_t       length_bytes;

	/* core 1 decode state for ring fill */
	uint32_t       fill_code_pos;      /* stored sample the next code is read from */
	adpcm_state_t  fill_decode[MLR_NUM_CHANNELS];
	uint32_t       fill_sample_pos;    /* frame position of fill head */
	bool           fill_dec_synced;    /* core 1: decoder is at fill_sample_pos (false after a
	                                    * reverse chunk, which leaves it at the chunk's end) */

	/* seek target (set by core 0, consumed by core 1) */
	volatile uint32_t seek_target_sample;
	volatile bool     seek_reverse_pending;
	volatile bool     seek_reverse_target;
	volatile bool     seek_start_pending;
	volatile bool     seek_target_live;    /* core 0: a direction change asked for during a crossfade;
	                                        * seek_target_sample is set where it hands over */

	/* seek handoff (set by core 1, consumed by core 0) */
	volatile uint32_t seek_handoff_r;
	volatile uint32_t seek_handoff_playhead;
	volatile uint16_t seek_handoff_speed_accum;
	volatile bool     seek_handoff_start_pending;
	volatile bool     seek_handoff_reverse_pending;
	volatile bool     seek_handoff_reverse_target;
	int16_t           seek_preview[MLR_SEEK_PREVIEW_SAMPLES * MLR_NUM_CHANNELS];
	volatile uint16_t seek_preview_count;
	bool              wrap_preview_reverse;
	uint8_t           wrap_preview_accum;   /* speed_accum the preview was rendered from */
	uint32_t          wrap_preview_start;
	uint32_t          wrap_preview_end;
	uint16_t          wrap_preview_speed_frac;

	/* CV rotation. splice_q16 (written by core 0) is how far the whole
	 * recording is rotated, as a Q16 fraction of the track length: grid
	 * position v plays audio (v + rot) mod length, and a loop is a fixed grid
	 * window over the rotated material. Core 1 latches it into fill_rot at each
	 * fill wrap and each seek; the playhead, cuts and LEDs stay in grid
	 * positions. */
	volatile uint16_t splice_q16;
	uint32_t          fill_rot;               /* samples, for the cycle being filled */
	mlr_rot_event_t   rot_hist[MLR_ROT_HIST_LEN];  /* recent fill wraps (core 1 only) */
	uint8_t           rot_hist_w;
	uint8_t           rot_hist_n;
	uint8_t           xfade_seam_fade;        /* core 0: the old place's fade to its seam inside a cut's
	                                           * crossfade, 1 + frames left (0: none, 1: silent) */
	volatile uint32_t wrap_preview_ring_idx;  /* fill wrap the preview was rendered for */
	uint32_t          wrap_preview_rot;

	/* loop-a-section: sub-loop boundaries (set by core 0) */
	int            loop_col_start;      /* grid column (inclusive)  */
	int            loop_col_end;        /* grid column (inclusive)  */

	/* speed & reverse (set by core 0) */
	int8_t         speed_shift;         /* -3..+3: musical speed slot    */
	int8_t         record_speed_shift;  /* speed when track was recorded */
	int16_t        out_hist[MLR_NUM_CHANNELS][MLR_DECLICK_SAMPLES]; /* recent output for overlap xfade */

	/* per-track volume (set by core 0) */
	uint8_t        volume_slot;         /* 0..4: mixer column index (grid cols 2..6); slot 1 = unity */

	/* per-track input/output channel routing (set by core 0).
	 * MLR_CH_A = Audio1/Out1, MLR_CH_B = Audio2/Out2, MLR_CH_AB = Audio1 + 2
	 * summed, unity on both outputs (pan ignored). Persisted in the track header. */
	uint8_t        rate_mark;            /* Header rate_mark, persisted as-is. */
	int16_t        pan_cv_q8;            /* CV In 1 offset, 1/256 steps; held, not saved */
	bool           pan_keep;             /* pan set by the sample manager: survives the rescan */
	bool           lane_pan_pending;     /* RAM-only: a lane picked on the track's audio; its
	                                      * next overdub moves it to that lane's side */
	uint8_t        lpf_slot;             /* 0..MLR_LPF_OPEN (scene) */
	uint16_t       lpf_g3, lpf_r;        /* G^3 and 1 / (1 + G^3), Q15: zero-delay feedback solve */
	bool           cv1_pitch_enabled;    /* true = cut keys on this row update CV1 pitch. */
	bool           channel_user_chosen;  /* RAM-only: true once the user has explicitly picked
	                                      * a channel on the grid; suppresses auto-detect override */
	uint8_t        pending_channel;      /* RAM-only: target channel queued behind a fade-out. */
	bool           channel_swap_pending; /* RAM-only: when true, fade-out completion applies
	                                      * pending_channel before starting fade-in. */

	/* keyframes: read from the track header in flash (core 1 only; saves
	 * ~2.5 KB of RAM per track). Recording keeps its own list until the
	 * header is written. */
	uint32_t          num_keyframes;
} mlr_track_t;

/* ------------------------------------------------------------------ */
/* Globals                                                            */
/* ------------------------------------------------------------------ */

extern mlr_track_t     mlr_tracks[MLR_NUM_TRACKS];
extern volatile int    mlr_rec_track;
extern volatile bool   mlr_flushing;  /* true while header being written */
extern volatile bool   mlr_copying;   /* true while async track copy owns flash */
extern mlr_page_ring_t mlr_page_ring;
extern volatile uint16_t mlr_master_level_raw; /* 0..4095 master level (grid/pattern/scene controlled) */
extern volatile bool     mlr_master_override;   /* true = suppress pattern master events until loop wrap */

extern mlr_pattern_t   mlr_patterns[MLR_NUM_PATTERNS];
extern mlr_recall_t    mlr_recalls[MLR_NUM_RECALLS];
extern volatile bool   mlr_scene_saving;  /* true during flash scene write */
extern volatile uint8_t mlr_rot_range_pct; /* CV rotation range, 1..100 %, card-wide; saved in the scene */
extern volatile bool   mlr_pan_enabled;  /* playing modes: outputs follow pan + filter; off: route by channel */
extern volatile bool   mlr_settings_save_pending; /* set by the sample manager; core 1 saves the scene afterwards */
#define MLR_CV2_MODE_ROTATION  0u
#define MLR_CV2_MODE_FILTER    1u
extern volatile uint8_t mlr_cv2_mode;    /* what CV In 2 drives on its target track (scene; default filter) */
/* Which tracks each CV input acts on: a mask (bit t = track t + 1), or 0 for
 * the last-touched track (scene). */
#define MLR_CV_TARGET_LAST     0u
#define MLR_CV_TARGET_ALL      ((1u << MLR_NUM_TRACKS) - 1u)
extern volatile uint8_t mlr_cv1_target;  /* CV In 1: pan offset */
extern volatile uint8_t mlr_cv2_target;  /* CV In 2: filter cutoff / rotation */
/* Input monitor (scene), on/off: Off = never mix the dry input into the
 * outputs; On (MLR_MON_ALWAYS) = In 1 + In 2 summed on both outputs,
 * armed or not. MLR_MON_ARMED (monitor only while armed/recording/switch
 * Up) is no longer selectable: scenes that saved it load as On. The
 * MLR_MONITOR_DEFAULT_MODE build option sets the mode for scenes without
 * the setting (default On; 1 is read as On). */
#define MLR_MON_OFF            0u
#define MLR_MON_ARMED          1u
#define MLR_MON_ALWAYS         2u
#ifndef MLR_MONITOR_DEFAULT_MODE
#define MLR_MONITOR_DEFAULT_MODE MLR_MON_ALWAYS
#endif
#if MLR_MONITOR_DEFAULT_MODE > 2
#error "MLR_MONITOR_DEFAULT_MODE must be 0 (off) or 2 (on)"
#endif
#define MLR_MON_DEFAULT ((MLR_MONITOR_DEFAULT_MODE == MLR_MON_OFF) ? MLR_MON_OFF : MLR_MON_ALWAYS)
extern volatile uint8_t mlr_monitor_mode;
/* Record flow (scene): Switch = arm, then the switch records; Direct =
 * a tap on an arm key records a track with audio at once, and arms an
 * empty track to start on the input level. Default: Direct. */
#define MLR_REC_FLOW_SWITCH    0u
#define MLR_REC_FLOW_DIRECT    1u
extern volatile uint8_t mlr_rec_flow;

/* Record mode (scene): Replace = a take records the track from scratch;
 * Overdub = a take on a track with audio layers the input over it, in
 * place, in whole-track passes (16-wide grids; 8x8 and gridless always
 * replace). mlr_dub_q8 is how much of the old audio each pass keeps, Q8
 * (256 = all of it, 0 = the pass overwrites). */
#define MLR_REC_REPLACE        0u
#define MLR_REC_OVERDUB        1u
#define MLR_DUB_SLOTS          5
#define MLR_DUB_DEFAULT_Q8     230u   /* ~90 % */
extern volatile uint8_t  mlr_rec_overdub;
extern volatile uint16_t mlr_dub_q8;
uint16_t mlr_dub_slot_q8(int slot);        /* slot 0..4 = 0 / 50 / 75 / 90 / 100 % */
int      mlr_dub_q8_slot(uint16_t q8);     /* nearest slot */

/* Overdub session (core 0). mlr_overdub_start() begins one: Wait until
 * playback reaches sample 0 (a stopped track starts from 0 at once), then
 * Active passes, each re-encoding the whole track with
 * new = old * dub + input. mlr_stop_record() turns Active into Finish (the
 * rest of the pass is re-encoded with dub 100 % and no input) and cancels a
 * Wait. At the wrap after Finish the header is written once. While Wait or
 * Active, cuts, stops and loop/speed/reverse changes to the track are
 * ignored; during Finish they commit at once (a junction: new audio up to
 * the commit point, the previous audio after it). */
#define MLR_OD_IDLE            0u
#define MLR_OD_WAIT            1u
#define MLR_OD_ACTIVE          2u
#define MLR_OD_FINISH          3u
#define MLR_OD_MIN_SAMPLES     (2u * MLR_SAMPLE_RATE_HZ)  /* refill lead + page backlog must fit */
extern volatile int     mlr_od_track;   /* session track, -1 = none */
extern volatile uint8_t mlr_od_state;   /* MLR_OD_* */
extern int16_t          mlr_od_input;   /* core 0: this sample's input (12-bit, Knob X applied),
                                         * set before mlr_play_mix_dual() while Active */
bool     mlr_overdub_allowed(int track);  /* 1x forward, no loop/rotation/gate, >= 2 s, idle engine */
bool     mlr_overdub_resume(int track);   /* finishing pass of this track: overdub on again, at once */
bool     mlr_overdub_start(int track);    /* false = refused, nothing changed */

extern volatile int    mlr_recall_active;  /* currently selected recall (-1=none) */

/* Per-track group-membership bitmask (see mlr.c for invariant). */
extern uint8_t         mlr_track_groups[MLR_NUM_TRACKS];

/* Per-track gated-playback flag — toggled by the UI, persisted with the scene. */
extern bool            mlr_gate_mode[MLR_NUM_TRACKS];

#ifdef MLR_PERF_PROFILING
typedef struct {
	volatile uint32_t process_sample_count;
	volatile uint32_t pcm_ring_min[MLR_NUM_TRACKS];
	volatile uint32_t pcm_underruns[MLR_NUM_TRACKS];
	volatile uint32_t page_ring_max;
	volatile uint32_t seek_count[MLR_NUM_TRACKS];
	volatile uint32_t grid_frame_drops;
	volatile uint32_t grid_event_drops;
	volatile uint32_t grid_poll_events_max;
	volatile uint32_t grid_poll_backlog_max;
	volatile uint32_t grid_poll_backlog_last;
	volatile uint32_t rec_page_flush_count;
	volatile uint32_t scene_save_count;
	volatile uint32_t refill_max_us;
	volatile uint32_t seek_max_us;
	volatile uint32_t flash_erase_max_us;
	volatile uint32_t flash_program_max_us;
} mlr_perf_t;

extern volatile mlr_perf_t mlr_perf;
extern volatile uint32_t mlr_perf_reset_request;
extern volatile uint32_t mlr_perf_process_sample_count;
extern volatile uint32_t mlr_perf_process_sample_last_us;
extern volatile uint32_t mlr_perf_process_sample_max_us;
#define MLR_PERF_HIST_BUCKETS 32  /* ProcessSample time, 2 us per bucket, last = 62 us and over */
extern volatile uint32_t mlr_perf_process_sample_hist[MLR_PERF_HIST_BUCKETS];
/* Core-0 cycle counts (SysTick, 192 MHz): whole audio ISR, the mixer, and
 * the ladder filters inside it, per sample. Sums are cycles >> 4. */
extern volatile uint32_t mlr_perf_isr_cyc_max, mlr_perf_isr_cyc_sum, mlr_perf_isr_count;
extern volatile uint32_t mlr_perf_mix_cyc_max, mlr_perf_mix_cyc_sum;
extern volatile uint32_t mlr_perf_filt_cyc_max, mlr_perf_filt_cyc_sum;
void mlr_perf_note_isr_cycles(uint32_t cycles);
/* Probes along the audio ISR: probe(i) books the cycles since the previous
 * probe into slot i (max and sum >> 4). probe_start() marks the ISR entry. */
#define MLR_PERF_PROBES 8
extern volatile uint32_t mlr_perf_probe_max[MLR_PERF_PROBES], mlr_perf_probe_sum[MLR_PERF_PROBES];
void mlr_perf_probe_start(void);
void mlr_perf_probe(int i);
uint32_t mlr_perf_cycles_now(void);
extern volatile uint32_t mlr_perf_process_sample_overruns;
extern volatile uint32_t mlr_perf_process_sample_ui_max_us;
extern volatile uint32_t mlr_perf_process_sample_ui_overruns;
extern volatile uint32_t mlr_perf_process_sample_audio_max_us;
extern volatile uint32_t mlr_perf_process_sample_audio_overruns;
extern volatile uint32_t mlr_perf_ui_section_last_us[MLR_PERF_UI_SECTIONS];
extern volatile uint32_t mlr_perf_ui_section_max_us[MLR_PERF_UI_SECTIONS];
extern volatile uint32_t mlr_perf_ui_section_overruns[MLR_PERF_UI_SECTIONS];
extern volatile uint32_t mlr_perf_pcm_ring_avail[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_pcm_ring_min[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_pcm_underruns[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_seek_underruns[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_reverse_toggle_avail[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_reverse_handoff_avail[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_reverse_handoff_count[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_page_ring_max;
extern volatile uint32_t mlr_perf_seek_count[MLR_NUM_TRACKS];
extern volatile uint32_t mlr_perf_grid_frame_drops;
extern volatile uint32_t mlr_perf_grid_event_drops;
extern volatile uint32_t mlr_perf_grid_poll_events_last;
extern volatile uint32_t mlr_perf_grid_poll_events_max;
extern volatile uint32_t mlr_perf_grid_poll_backlog_last;
extern volatile uint32_t mlr_perf_grid_poll_backlog_max;
extern volatile uint32_t mlr_perf_rec_page_flush_count;
extern volatile uint32_t mlr_perf_scene_save_count;
extern volatile uint32_t mlr_perf_refill_max_us;
extern volatile uint32_t mlr_perf_seek_max_us;
extern volatile uint32_t mlr_perf_flash_erase_max_us;
extern volatile uint32_t mlr_perf_flash_program_max_us;
extern volatile uint32_t mlr_perf_adc_mux_resets;
extern volatile uint32_t mlr_perf_adc_fifo_level_max;
/* CV rotation diagnostics. */
extern volatile uint32_t mlr_perf_rot_seam_fades;    /* seams faded out and back in */
extern volatile uint32_t mlr_perf_rot_seam_hard;     /* seams too close to the cycle edge to smooth */
extern volatile uint32_t mlr_perf_rot_preview_waits; /* wrap preview skipped: next wrap's rotation unknown */
extern volatile uint32_t mlr_perf_rot_xfade_skips;   /* wrap crossfade skipped: preview for another wrap */
extern volatile uint32_t mlr_perf_rot_map_errors;    /* decoder not at the rotated audio position */
extern volatile uint32_t mlr_perf_rot_samples;       /* samples checked */
extern volatile uint32_t mlr_perf_fill_resyncs;   /* forward fill re-seeked after reverse chunks */
extern volatile uint32_t mlr_perf_erase_holds;     /* erases held back for a low playback buffer */
extern volatile uint32_t mlr_perf_erase_hold_max_us; /* longest hold */
extern volatile uint32_t mlr_perf_erase_forced;    /* erases that went ahead at the cap */
extern volatile uint32_t mlr_perf_rec_page_drops;  /* record samples dropped: page ring full */
/* Overdub diagnostics. */
extern volatile uint32_t mlr_perf_overdub_passes;       /* passes completed */
extern volatile uint32_t mlr_perf_overdub_commits;      /* sessions committed at a wrap */
extern volatile uint32_t mlr_perf_overdub_junctions;    /* sessions committed early (junction) */
extern volatile uint32_t mlr_perf_overdub_starves;      /* ...of which: playback ring ran dry */
extern volatile uint32_t mlr_perf_overdub_overflows;    /* ...of which: page ring full */
extern volatile uint32_t mlr_perf_overdub_erase_holds;  /* erases held: refill not past the sector */
extern volatile uint32_t mlr_perf_overdub_ring_max;     /* most pages queued during overdub */
void mlr_perf_reset(void);
void mlr_perf_count_grid_frame_drop(void);
void mlr_perf_count_monome_ws_event_drop(void);
void mlr_perf_note_grid_poll(uint32_t processed, uint32_t backlog_before, uint32_t backlog_after);
void mlr_perf_count_process_sample(void);
void mlr_perf_note_process_sample_us(uint32_t elapsed_us, bool ui_tick);
void mlr_perf_note_ui_section_us(uint32_t section, uint32_t elapsed_us);
void mlr_perf_count_adc_mux_reset(void);
void mlr_perf_note_adc_fifo_level(uint32_t level);
#endif

/* ------------------------------------------------------------------ */
/* Core 0 API                                                         */
/* ------------------------------------------------------------------ */

/* Convert 48 kHz tracks from firmware before 1.2.0 to 24 kHz in place, and
 * clear any track whose conversion was interrupted. Call once at boot before
 * mlr_init(), with core 1 and audio not yet running. progress (may be NULL)
 * is called with done/total output sectors for each track converted. */
typedef void (*mlr_convert_progress_fn)(int track, uint32_t done, uint32_t total);
void     mlr_convert_legacy_tracks(mlr_convert_progress_fn progress);

void     mlr_init(void);
void     mlr_rescan_track(int track);  /* re-read header from flash (call only when track is stopped) */
void     mlr_start_record(int track);
void     mlr_record_sample(int16_t sample);  /* mono: single sample */
void     mlr_record_sample16(int16_t sample16);  /* mono, 16-bit scale */
void     mlr_stop_record(void);
int16_t  mlr_play_mix(uint8_t volume);
int16_t  mlr_play_mix_dual(int16_t *out_right);
void     mlr_cut(int track, int column);
void     mlr_cut_sample(int track, uint32_t sample_pos);
void     mlr_stop_track(int track);
void     mlr_clear_track(int track);
bool     mlr_rewrite_track_header(int track);  /* persist header-only metadata changes */
uint8_t  mlr_copy_track_mask(int src_track, uint8_t dst_mask);
void     mlr_set_loop(int track, int col_start, int col_end);
void     mlr_clear_loop(int track);
void     mlr_set_speed(int track, int speed_shift);
void     mlr_set_speed_frac(int track, uint16_t speed_frac); /* fixed 8.8, clamped to 64..1024 */
void     mlr_set_speed_frac_nondeclick(int track, uint16_t speed_frac); /* fixed 8.8, clamped to 64..1024 */
void     mlr_set_reverse(int track, bool reverse);
bool     mlr_get_reverse(int track);  /* direction once a pending change has landed */
void     mlr_set_volume(int track, int slot);
void     mlr_set_pan(int track, int pan);
void     mlr_set_pan_cv(int track, int offset_q8);  /* CV offset on top of the base pan */
void     mlr_set_lpf(int track, int slot);
void     mlr_set_lpf_pos(int track, uint32_t pos);  /* direct, no glide (CV): slot << 20 */
void     mlr_set_lpf_pos_mask(uint8_t mask, uint32_t pos);  /* same, for a set of tracks */
int      mlr_pan_effective_q8(int track);  /* gliding base + CV, clamped, in 1/256 steps */
int      mlr_pan_default(int track);       /* hard to the track's channel side */
void     mlr_pan_gains(int pan, uint16_t *gl, uint16_t *gr);
int      mlr_get_column(int track);
void     mlr_get_loop_cols(int track, int *col_start, int *col_end);
uint8_t  mlr_consume_wrap_events(void);
uint32_t mlr_get_rec_progress(void);
int      mlr_get_flush_track(void);
bool     mlr_track_seek_pending(int track);   /* a cut/loop/direction change not landed yet */
bool     mlr_track_flash_pending(int track);  /* a header write/erase or a copy still to reach flash */
/* Every build (the host tests read them). */
extern volatile uint32_t mlr_flash_verify_retries;   /* page programs redone after a bad read-back */
extern volatile uint32_t mlr_flash_verify_failures;  /* pages still wrong after the retries */

/* ---- Track groups ---- */
void     mlr_groups_default(void);              /* reset every track to solo */
void     mlr_leave_group(int track);            /* remove track from its group */

/* Group helpers used by gesture handlers and pattern replay. Play-column
 * actions broadcast. CUT-page handlers choose between choke and broadcast
 * behavior depending on how the grouped tracks were started. */
void     mlr_group_stop_track(int track);
void     mlr_choke_group_cut(int track, int column);
void     mlr_choke_group_resume(int track, int column);
void     mlr_set_recorded_channel(int track, uint8_t channel);
void     mlr_choke_group_set_loop(int track, int col_start, int col_end);

/* ---- Pattern engine (core 0) ---- */
void     mlr_clock_set_ms(uint32_t now_ms);        /* sample-derived core-0 clock */
void     mlr_pattern_event(const mlr_event_t *e);  /* record into active patterns */
void     mlr_pattern_arm(int pat);                  /* arm: wait for first event to start recording */
void     mlr_pattern_rec_start(int pat);
void     mlr_pattern_rec_stop(int pat);
void     mlr_pattern_play_start(int pat);
void     mlr_pattern_play_stop(int pat);
void     mlr_pattern_clear(int pat);
void     mlr_pattern_tick(uint32_t now_ms);         /* call at pattern playback tick rate */
void     mlr_recall_check_active_match(void);       /* dim active recall if restored playheads drift */

#define MLR_PLAYBACK_SOURCE_NONE    0
#define MLR_PLAYBACK_SOURCE_PATTERN 1
#define MLR_PLAYBACK_SOURCE_RECALL  2
extern volatile uint8_t mlr_event_playback_source;

/* Called by mlr.c from event_exec() for every pattern/recall event that is
 * replayed. Implemented in main.cpp so the card can mirror events (cuts in
 * particular) to CV/pulse outputs. Keep it short — called from audio core. */
void     mlr_event_playback_hook(const mlr_event_t *e);

/* ---- Recall engine (core 0) ---- */
void     mlr_recall_event(const mlr_event_t *e);   /* record into armed recalls */
void     mlr_recall_arm(int slot);
void     mlr_recall_rec_stop(int slot);
void     mlr_recall_snapshot(int slot);  /* instant capture of all track state */
void     mlr_recall_exec(int slot);
void     mlr_recall_exec_and_record(int slot);  /* exec + feed events into pattern recorder */
void     mlr_recall_undo(void);          /* restore state from before last recall */
void     mlr_recall_undo_and_record(void);      /* undo + feed events into pattern recorder */
void     mlr_recall_task(void);          /* service one pending recall event */
void     mlr_recall_clear(int slot);

/* ---- Scene persistence ---- */
void     mlr_scene_load(void);      /* called from mlr_init() */
void     mlr_scene_save_start(void);/* triggers async save on core 1 */
void     mlr_scene_reset_params_to_defaults(void); /* reset current scene params without deleting audio/patterns/recalls */

/* ------------------------------------------------------------------ */
/* Core 1 API                                                         */
/* ------------------------------------------------------------------ */

/** Call frequently from core 1 loop. Refills playback rings,
 *  flushes recording pages, handles erase-ahead. */
void mlr_io_task(void);

#ifdef __cplusplus
}
#endif

#endif /* MLR_H */
