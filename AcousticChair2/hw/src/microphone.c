#include "microphone.h"
#include <string.h>

static Microphone *active_mic = NULL; // One SAI receiver handles both L/R channels.

static int16_t convert_pcm24_to_pcm16(uint32_t raw);
static void ring_push_half(Microphone *mic, size_t start);

static void reset_levels(MicrophoneLevels *lv) {
    lv->sum[0] = 0;
    lv->sum[1] = 0;
    lv->sumsq[0] = 0;
    lv->sumsq[1] = 0;
    lv->count = 0;
}

static void reset_stream(Microphone *mic) {
    mic->ring_head = 0;
    mic->ring_tail = 0;
    mic->ring_dropped_blocks = 0;

    mic->slot = 0;
    mic->next_slot = 0;
    mic->switch_pending = false;
    mic->switch_at = 0;
    mic->samples_written = 0;
    mic->samples_read = 0;

    reset_levels(&mic->levels);
    reset_levels(&mic->select_levels);
}

/*
* 
*/
bool microphone_init(Microphone *mic, SAI_HandleTypeDef *hsai) {
    if (mic == NULL || hsai == NULL) { return false;}

    mic->initialized = false;
    mic->recording = false;
    mic->hsai = NULL;
    mic->dma_events = 0;
    mic->error_code = 0;

    reset_stream(mic);

    if (hsai->hdmarx == NULL ||
        HAL_SAI_GetState(hsai) != HAL_SAI_STATE_READY) { // SAI and RX DMA must already be initialized
        return false;
    }

    if (hsai->hdmarx->Init.Mode != DMA_CIRCULAR ||
        hsai->hdmarx->Init.MemDataAlignment != DMA_MDATAALIGN_WORD ||
        hsai->hdmarx->Init.PeriphDataAlignment != DMA_PDATAALIGN_WORD) { // Expect 32-bit circular DMA transfers
        return false;
    }
    mic->hsai = hsai;

    memset(mic->buffer, 0, sizeof(mic->buffer));

    mic->initialized = true;
    return true;
}

/*
* 
*/
bool microphone_start(Microphone *mic) {
    if (mic == NULL || !mic->initialized || mic->recording) { return false;}
    if (active_mic != NULL && active_mic != mic) { return false;}

    mic->dma_events = 0;
    mic->error_code = 0;

    reset_stream(mic);

    active_mic = mic;
    mic->recording = true;

    HAL_StatusTypeDef status = HAL_SAI_Receive_DMA(mic->hsai, (uint8_t *)mic->buffer, MICROPHONE_BUFFER_SIZE);

    if (status != HAL_OK) { // only indicates whether the DMA transfer was successfully started, not whether it has been completed
        mic->recording = false;
        active_mic = NULL;
        return false;
    }

    return true;
}

/*
* 
*/
bool microphone_stop(Microphone *mic) {
    if (mic == NULL || !mic->recording) { return false;}
    if (HAL_SAI_DMAStop(mic->hsai) != HAL_OK) { return false;}

    mic->recording = false;
    active_mic = NULL;

    return true;
}

void HAL_SAI_RxHalfCpltCallback(SAI_HandleTypeDef *hsai) { // First half of the DMA buffer is filled
    if (active_mic != NULL && active_mic->recording && active_mic->hsai == hsai) {
        active_mic->dma_events++;

        ring_push_half(active_mic, 0U);
    }
}

void HAL_SAI_RxCpltCallback(SAI_HandleTypeDef *hsai) { // Second half of the DMA buffer is filled
    if (active_mic != NULL && active_mic->recording && active_mic->hsai == hsai) {
        active_mic->dma_events++;

        ring_push_half(active_mic, MICROPHONE_BUFFER_SIZE / 2U);
    }
}


#define RING_INDEX_RANGE (2U * MICROPHONE_RING_SAMPLES)

static uint32_t ring_used(uint32_t head, uint32_t tail) {
    return (head >= tail) ? (head - tail) : (head + RING_INDEX_RANGE - tail);
}

static uint32_t ring_advance(uint32_t index, uint32_t n) {
    index += n;
    return (index >= RING_INDEX_RANGE) ? (index - RING_INDEX_RANGE) : index;
}

static uint32_t ring_slot(uint32_t index) {
    return (index >= MICROPHONE_RING_SAMPLES) ? (index - MICROPHONE_RING_SAMPLES) : index;
}

/*
* 
*/
uint32_t microphone_ring_level(const Microphone *mic) {
    if (mic == NULL) { return 0;}
    return ring_used(mic->ring_head, mic->ring_tail);
}

static void ring_push_half(Microphone *mic, size_t start) {
    uint32_t head = mic->ring_head;
    uint32_t used = ring_used(head, mic->ring_tail);

    if (MICROPHONE_RING_SAMPLES - used < MICROPHONE_BLOCK_SAMPLES) {
        mic->ring_dropped_blocks++;
        return;
    }

    // Per-block loudness totals, added to the running totals once below.
    int32_t sum_l = 0, sum_r = 0;
    uint64_t sumsq_l = 0, sumsq_r = 0;

    uint8_t slot = mic->slot;
    bool pending = mic->switch_pending;
    const uint32_t pos = mic->samples_written;
    const uint32_t switch_at = mic->switch_at;

    for (size_t i = 0; i < MICROPHONE_BLOCK_SAMPLES; i++) {
        int32_t left = convert_pcm24_to_pcm16(mic->buffer[start + i * 2U]);
        int32_t right = convert_pcm24_to_pcm16(mic->buffer[start + i * 2U + 1U]);

        sum_l += left;
        sum_r += right;
        sumsq_l += (uint64_t)(left * left);
        sumsq_r += (uint64_t)(right * right);

        // Scheduled microphone switch, exactly at stream position switch_at.
        if (pending && (int32_t)(pos + (uint32_t)i - switch_at) >= 0) {
            slot = mic->next_slot;
            pending = false;
        }

        int32_t sample = (slot == 0U) ? left : right;
        mic->ring[ring_slot(ring_advance(head, (uint32_t)i))] = (int16_t)sample;
    }

    mic->slot = slot;
    mic->switch_pending = pending;
    mic->samples_written = pos + MICROPHONE_BLOCK_SAMPLES;

    MicrophoneLevels *all[2] = { &mic->levels, &mic->select_levels };
    for (int k = 0; k < 2; k++) {
        all[k]->sum[0] += sum_l;
        all[k]->sum[1] += sum_r;
        all[k]->sumsq[0] += sumsq_l;
        all[k]->sumsq[1] += sumsq_r;
        all[k]->count += MICROPHONE_BLOCK_SAMPLES;
    }

    __DMB(); // Publish samples before advancing the head.
    mic->ring_head = ring_advance(head, MICROPHONE_BLOCK_SAMPLES);
}

/*
*
*/
uint32_t microphone_samples_read(const Microphone *mic) {
    return (mic == NULL) ? 0U : mic->samples_read;
}

/*
*
*/
uint8_t microphone_slot(const Microphone *mic) {
    return (mic == NULL) ? 0U : mic->slot;
}

/*
*
*/
void microphone_schedule_slot(Microphone *mic, uint8_t slot, uint32_t at_sample) {
    if (mic == NULL || slot > 1U) { return;}

    // All three fields change together with respect to the DMA interrupt.
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    mic->next_slot = slot;
    mic->switch_at = at_sample;
    mic->switch_pending = true;
    __set_PRIMASK(mask);
}

/*
* 
*/
size_t microphone_read_ring(Microphone *mic, int16_t *output, size_t capacity) {
    if (mic == NULL || output == NULL || capacity == 0U) { return 0;}

    uint32_t tail = mic->ring_tail;
    uint32_t available = ring_used(mic->ring_head, tail);

    __DMB(); // Read the samples only after observing the head.

    size_t n = (available < capacity) ? available : capacity;

    for (size_t i = 0; i < n; i++) {
        output[i] = mic->ring[ring_slot(ring_advance(tail, (uint32_t)i))];
    }

    __DMB(); // Finish reading before releasing the space to the interrupt.
    mic->ring_tail = ring_advance(tail, (uint32_t)n);
    mic->samples_read += (uint32_t)n;

    return n;
}

void HAL_SAI_ErrorCallback(SAI_HandleTypeDef *hsai) { // SAI error callback
    if (active_mic != NULL && active_mic->hsai == hsai) {
        active_mic->error_code = HAL_SAI_GetError(hsai);
        active_mic->recording = false;
    }
}

static int16_t convert_pcm24_to_pcm16(uint32_t raw) { // Convert 24-bit signed audio to 16-bit PCM.
    uint32_t value = raw & 0x00FFFFFFU;

    int32_t sample = (int32_t)value;

    if (value & 0x00800000U) { // Sign-extend 24-bit two's-complement.
        sample -= 0x01000000;
    }

    // return (int16_t)(sample / 256);
    int32_t s = sample / 128;
    if (s > 32767) s = 32767;
    if (s < -32768) s = -32768;
    return (int16_t)s;
}

static void take_power(MicrophoneLevels *lv, float *left_power, float *right_power) {
    // Snapshot and clear atomically: the DMA interrupt updates these totals.
    uint32_t mask = __get_PRIMASK();
    __disable_irq();

    int64_t sum[2] = { lv->sum[0], lv->sum[1] };
    uint64_t sumsq[2] = { lv->sumsq[0], lv->sumsq[1] };
    uint32_t n = lv->count;
    reset_levels(lv);

    __set_PRIMASK(mask);

    float power[2] = { 0.0f, 0.0f };
    if (n > 0U) {
        for (int c = 0; c < 2; c++) {
            // Variance = mean of squares - square of mean (removes DC offset).
            double mean = (double)sum[c] / (double)n;
            double var = (double)sumsq[c] / (double)n - mean * mean;
            power[c] = var > 0.0 ? (float)var : 0.0f;
        }
    }

    *left_power = power[0];
    *right_power = power[1];
}

/*
*
*/
void microphone_take_levels(Microphone *mic, float *left_power, float *right_power) {
    if (mic == NULL || left_power == NULL || right_power == NULL) { return;}
    take_power(&mic->levels, left_power, right_power);
}

/*
*
*/
void microphone_take_select_levels(Microphone *mic, float *left_power, float *right_power) {
    if (mic == NULL || left_power == NULL || right_power == NULL) { return;}
    take_power(&mic->select_levels, left_power, right_power);
}
