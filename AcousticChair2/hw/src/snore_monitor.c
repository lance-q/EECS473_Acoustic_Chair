#include "snore_monitor.h"
#include "microphone.h"
#include "snore_detector.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <stddef.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

/* Status line sent over USB CDC. Static: the USB driver sends from this
   buffer after CDC_Transmit_FS() returns, so it must outlive the call. */
static char status_msg[240];

/* Mono PCM (the selected microphone) read from the ring buffer per update. */
#define AUDIO_CHUNK_SAMPLES 256U

/* Per-second statistics, printed and cleared once per second. */
typedef struct {
    int32_t peak;
    uint32_t samples;
    uint32_t predictions;
    float max_score;
    uint32_t worst_feed_ms;
    uint32_t ring_max;
    uint32_t errors;
} SnoreStats;

/* One SAI receiver for two microphones. */
static Microphone mic;
static int16_t pcm_block[AUDIO_CHUNK_SAMPLES];

/* Microphone slot (0 = left I2S slot, 1 = right slot) the ring will carry
   once every scheduled switch has happened. */
static uint8_t planned_slot = 0;

static SnoreStats stats;

/* Persistent state. */
static float last_score = 0.0f;
static int last_snore_error = 0;
static uint32_t last_dropped = 0;
static uint32_t last_print = 0;

/* Which side a snore in this second came from. */
typedef enum { SIDE_NONE, SIDE_LEFT, SIDE_RIGHT, SIDE_BOTH } SnoreSide;

#if SNORE_CONFIRM_WINDOW_S < 1U || SNORE_CONFIRM_WINDOW_S > 15U
#error "SNORE_CONFIRM_WINDOW_S must be 1..15 (history is a 16-bit word)."
#endif
/* history keeps one more bit than the window, to tell whether the oldest
   second of the window starts a segment or continues an older one. */
#define SNORE_WINDOW_MASK  ((1U << SNORE_CONFIRM_WINDOW_S) - 1U)
#define SNORE_HISTORY_MASK ((1U << (SNORE_CONFIRM_WINDOW_S + 1U)) - 1U)

/* Per-side snore state.
   Off -> on:  SNORE_CONFIRM_SEGMENTS separate snore segments in the last
               SNORE_CONFIRM_WINDOW_S seconds.
   On -> off:  SNORE_RELEASE_MS after the last snoring second of that side. */
typedef struct {
    uint32_t last_snore_ms;
    uint16_t history;       /* bit k = this side snored k seconds ago (bit 0 = this second) */
    bool active;
} SideState;

static SideState left_side;
static SideState right_side;

/* Number of separate snore segments in the window: a snoring second whose
   previous second was not snoring starts a segment. */
static uint32_t snore_segments(uint16_t history)
{
    uint32_t starts = (uint32_t)(history & ~(history >> 1)) & SNORE_WINDOW_MASK;
    uint32_t n = 0;
    while (starts != 0U) {
        starts &= starts - 1U;
        n++;
    }
    return n;
}

/* Restart the detector after an error or an audio gap. The per-side history
   is cleared as well, so a side needs new snores before it can turn on.
   A side that is already on keeps its SNORE_RELEASE_MS hold. */
static void restart_detector(void)
{
    snore_detector_reset();
    left_side.history = 0U;
    right_side.history = 0U;
}

/* Last second's calibrated microphone powers and side, for the status line. */
static float left_power = 0.0f;
static float right_power = 0.0f;
static SnoreSide last_side = SIDE_NONE;

extern uint8_t _estack;
extern uint8_t _Min_Stack_Size;
extern void *_sbrk(ptrdiff_t incr);

/* Heap space never handed out by _sbrk (the heap high-water margin). */
static uint32_t heap_headroom_bytes(void)
{
    uint32_t top = (uint32_t)_sbrk(0);
    uint32_t limit = (uint32_t)&_estack - (uint32_t)&_Min_Stack_Size;
    return limit - top;
}

static void reset_stats(void)
{
    stats = (SnoreStats){0};
}

/* Called at a slice boundary of the detector. If the other microphone was
   clearly louder since the last call (about one slice), switch to it at the
   next slice boundary. The ring already holds up to 2048 samples of the
   current slice (less than one 3000-sample slice), so that boundary has not
   been written yet and the switch lands exactly on it. */
static void choose_feed_slot(void)
{
    float p[2];
    microphone_take_select_levels(&mic, &p[0], &p[1]);
    p[0] *= MIC_LEFT_POWER_GAIN;
    p[1] *= MIC_RIGHT_POWER_GAIN;

    uint8_t other = (uint8_t)(1U - planned_slot);
    if (p[other] > p[planned_slot] * MIC_SELECT_MARGIN) {
        planned_slot = other;
        uint32_t next_boundary = microphone_samples_read(&mic) + snore_detector_slice_room();
        microphone_schedule_slot(&mic, planned_slot, next_boundary);
    }
}

/* Feed n frames of the chosen microphone to the detector and record the result. */
static void feed_detector(size_t n)
{
    /* Blocks for MFE + CNN (~26 ms at 80 MHz) whenever a slice completes. */
    float score = 0.0f;
    uint32_t t0 = HAL_GetTick();
    SnoreStatus status = snore_detector_feed(pcm_block, n, &score);
    uint32_t feed_ms = HAL_GetTick() - t0;

    if (feed_ms > stats.worst_feed_ms) {
        stats.worst_feed_ms = feed_ms;
    }

    if (status == SNORE_PREDICTION_READY) {
        stats.predictions++;
        last_score = score;
        if (score > stats.max_score) {
            stats.max_score = score;
        }
    } else if (status == SNORE_ERROR) {
        stats.errors++;
        last_snore_error = snore_detector_last_error();
        restart_detector();
    }
}

/* Read new audio of the selected microphone and feed it to the detector. */
static void process_audio(void)
{
    /* Audio level in the ring before reading = how far behind the loop is. */
    uint32_t ring_level = microphone_ring_level(&mic);
    if (ring_level > stats.ring_max) {
        stats.ring_max = ring_level;
    }

    /* Never read past the current slice, so slice boundaries are seen here. */
    size_t want = AUDIO_CHUNK_SAMPLES;
    size_t room = snore_detector_slice_room();
    if (want > room) {
        want = room;
    }
    size_t count = microphone_read_ring(&mic, pcm_block, want);

    /* An audio gap breaks the sliding window: restart the detector. */
    uint32_t dropped = mic.ring_dropped_blocks;
    if (dropped != last_dropped) {
        last_dropped = dropped;
        restart_detector();
    }

    if (count == 0U) {
        return;
    }

    stats.samples += count;
    for (size_t i = 0; i < count; i++) {
        int32_t v = (int32_t)pcm_block[i];
        if (v < 0) {
            v = -v;
        }
        if (v > stats.peak) {
            stats.peak = v;
        }
    }

    feed_detector(count);

    /* Slice complete (or the detector was reset): plan the next slice's microphone. */
    if (snore_detector_slice_room() == snore_detector_slice_samples()) {
        choose_feed_slot();
    }
}

/* This second's loudness of each microphone, calibrated and mapped to chair sides. */
static void read_side_levels(void)
{
    float l, r;
    microphone_take_levels(&mic, &l, &r);
    l *= MIC_LEFT_POWER_GAIN;
    r *= MIC_RIGHT_POWER_GAIN;
#if MIC_SWAP_SIDES
    left_power = r;
    right_power = l;
#else
    left_power = l;
    right_power = r;
#endif
}

/* The louder side, or both if neither is SIDE_MARGIN times louder. */
static SnoreSide louder_side(void)
{
    if (left_power > right_power * SIDE_MARGIN) {
        return SIDE_LEFT;
    }
    if (right_power > left_power * SIDE_MARGIN) {
        return SIDE_RIGHT;
    }
    return SIDE_BOTH;
}

static void side_update(SideState *side, bool snored, uint32_t now)
{
    side->history = (uint16_t)(((uint32_t)side->history << 1 | (snored ? 1U : 0U)) & SNORE_HISTORY_MASK);
    if (snored) {
        side->last_snore_ms = now;
    }

    if (side->active) {
        /* On: stays on until SNORE_RELEASE_MS after the last snoring second. */
        side->active = (now - side->last_snore_ms) < SNORE_RELEASE_MS;
    } else {
        /* Off: needs enough separate snore segments in the window (a single noise is not enough). */
        side->active = snored && snore_segments(side->history) >= SNORE_CONFIRM_SEGMENTS;
    }
}

/* Once per second: decide whether this second had a snore, which side it
   came from, and update each side's on/off state. Returns whether a snore was heard. */
static bool update_snore_state(uint32_t now)
{
    bool snoring = (stats.predictions > 0U && stats.max_score >= SNORE_THRESHOLD);

    read_side_levels();
    last_side = snoring ? louder_side() : SIDE_NONE;

    side_update(&left_side, last_side == SIDE_LEFT || last_side == SIDE_BOTH, now);
    side_update(&right_side, last_side == SIDE_RIGHT || last_side == SIDE_BOTH, now);

    return snoring;
}

static const char *side_name(SnoreSide side)
{
    switch (side) {
    case SIDE_LEFT:  return "L";
    case SIDE_RIGHT: return "R";
    case SIDE_BOTH:  return "LR";
    default:         return "-";
    }
}

/* Chair side of the microphone currently written into the ring. */
static SnoreSide feed_side(void)
{
    uint8_t slot = microphone_slot(&mic);
#if MIC_SWAP_SIDES
    return (slot == 0U) ? SIDE_RIGHT : SIDE_LEFT;
#else
    return (slot == 0U) ? SIDE_LEFT : SIDE_RIGHT;
#endif
}

/* True if the host has enumerated the CDC port and the previous line is sent. */
static bool cdc_ready(void)
{
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        return false;
    }
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return hcdc != NULL && hcdc->TxState == 0U;
}

static void print_status(bool snoring)
{
    /* Skip this line if USB is unplugged, the port is not open, or the
       previous line is still in flight (its buffer must not be overwritten). */
    if (!cdc_ready()) {
        return;
    }

    char *msg = status_msg;
    int n = snprintf(
        msg,
        sizeof(status_msg),
        "%s score=%3d%% max=%3d%% pred=%lu L=%lu R=%lu side=%s in=%s segL=%lu segR=%lu "
        "peak=%ld samples=%lu feed=%lums ring=%lu drop=%lu "
        "err=%lu/%d sai=%08lX headroom=%lu\r\n",
        snoring ? "SNORING " : "-       ",
        (int)(last_score * 100.0f),
        (int)(stats.max_score * 100.0f),
        (unsigned long)stats.predictions,
        (unsigned long)left_power,
        (unsigned long)right_power,
        side_name(last_side),
        side_name(feed_side()),
        (unsigned long)snore_segments(left_side.history),
        (unsigned long)snore_segments(right_side.history),
        (long)stats.peak,
        (unsigned long)stats.samples,
        (unsigned long)stats.worst_feed_ms,
        (unsigned long)stats.ring_max,
        (unsigned long)mic.ring_dropped_blocks,
        (unsigned long)stats.errors,
        last_snore_error,
        (unsigned long)mic.error_code,
        (unsigned long)heap_headroom_bytes()
    );

    if (n > 0 && (size_t)n < sizeof(status_msg)) {
        CDC_Transmit_FS((uint8_t *)msg, (uint16_t)n);
    }
}

bool SnoreMonitor_Init(SAI_HandleTypeDef *hsai)
{
    /* Snore detector (Edge Impulse, 48 kHz model). */
    if (!snore_detector_init(48000U)) {
        return false;
    }
    if (!microphone_init(&mic, hsai)) {
        return false;
    }
    /* Start stereo DMA recording; the DMA interrupt writes the selected
       microphone (left slot at start) into the mono ring buffer. */
    planned_slot = 0;
    if (!microphone_start(&mic)) {
        return false;
    }

    reset_stats();
    last_print = HAL_GetTick();
    return true;
}

void SnoreMonitor_Update(void)
{
    process_audio();

    if (HAL_GetTick() - last_print >= 1000U) {
        last_print = HAL_GetTick();
        bool snoring = update_snore_state(last_print);
        print_status(snoring);
        reset_stats();
    }
}

/* Either side is snoring (confirmed by SNORE_CONFIRM_SEGMENTS, held for SNORE_RELEASE_MS). */
bool SnoreMonitor_IsSnoring(void)
{
    return left_side.active || right_side.active;
}

bool SnoreMonitor_IsLeftSnoring(void)
{
    return left_side.active;
}

bool SnoreMonitor_IsRightSnoring(void)
{
    return right_side.active;
}
