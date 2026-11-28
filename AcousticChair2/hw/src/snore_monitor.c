#include "snore_monitor.h"
#include "microphone.h"
#include "snore_detector.h"
#include <stdio.h>
#include <stddef.h>

extern UART_HandleTypeDef huart2;

/* Mono (L+R)/2 PCM read from the microphone ring buffer per update. */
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

static SnoreStats stats;

/* Persistent state. */
static float last_score = 0.0f;
static int last_snore_error = 0;
static uint32_t last_dropped = 0;
static uint32_t last_print = 0;

/* Which side a snore in this second came from. */
typedef enum { SIDE_NONE, SIDE_LEFT, SIDE_RIGHT, SIDE_BOTH } SnoreSide;

/* Per-side snore hold: a side stays active until SNORE_RELEASE_MS after
   the last snore localized to it. */
typedef struct {
    uint32_t last_snore_ms;
    bool heard;
    bool active;
} SideState;

static SideState left_side;
static SideState right_side;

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

/* Read new audio, track its peak and feed it to the detector. */
static void process_audio(void)
{
    /* Audio level in the ring before reading = how far behind the loop is. */
    uint32_t ring_level = microphone_ring_level(&mic);
    if (ring_level > stats.ring_max) {
        stats.ring_max = ring_level;
    }

    /* Mono (L+R)/2 samples captured by the DMA interrupt. */
    size_t count = microphone_read_ring(&mic, pcm_block, AUDIO_CHUNK_SAMPLES);

    /* An audio gap breaks the sliding window: restart the detector. */
    uint32_t dropped = mic.ring_dropped_blocks;
    if (dropped != last_dropped) {
        last_dropped = dropped;
        snore_detector_reset();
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

    /* Blocks for MFE + CNN (~26 ms at 80 MHz) whenever a slice completes. */
    float score = 0.0f;
    uint32_t t0 = HAL_GetTick();
    SnoreStatus status = snore_detector_feed(pcm_block, count, &score);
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
        snore_detector_reset();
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
    if (snored) {
        side->last_snore_ms = now;
        side->heard = true;
    }
    side->active = side->heard && (now - side->last_snore_ms) < SNORE_RELEASE_MS;
}

/* Once per second: decide whether this second had a snore, which side it
   came from, and apply each side's hold. Returns whether a snore was heard. */
static bool update_snore_state(uint32_t now)
{
    bool snoring = (stats.predictions > 0U && stats.max_score >= SNORE_THRESHOLD);

    read_side_levels();
    last_side = snoring ? louder_side() : SIDE_NONE;

    side_update(&left_side,
                last_side == SIDE_LEFT || last_side == SIDE_BOTH, now);
    side_update(&right_side,
                last_side == SIDE_RIGHT || last_side == SIDE_BOTH, now);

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

static void print_status(bool snoring)
{
    char msg[240];

    int n = snprintf(
        msg,
        sizeof(msg),
        "%s score=%3d%% max=%3d%% pred=%lu L=%lu R=%lu side=%s "
        "peak=%ld samples=%lu feed=%lums ring=%lu drop=%lu "
        "err=%lu/%d sai=%08lX headroom=%lu\r\n",
        snoring ? "SNORING " : "-       ",
        (int)(last_score * 100.0f),
        (int)(stats.max_score * 100.0f),
        (unsigned long)stats.predictions,
        (unsigned long)left_power,
        (unsigned long)right_power,
        side_name(last_side),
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

    if (n > 0 && (size_t)n < sizeof(msg)) {
        HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)n, 100U);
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
    /* Feed the detector with (left + right) / 2. */
    if (!microphone_set_channel(&mic, MICROPHONE_MIX)) {
        return false;
    }
    /* Start stereo DMA recording; the DMA interrupt fills the mono ring buffer. */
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

bool SnoreMonitor_IsLeftSnoring(void)
{
    return left_side.active;
}

bool SnoreMonitor_IsRightSnoring(void)
{
    return right_side.active;
}
