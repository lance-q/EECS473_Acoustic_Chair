
#include "microphone.h"

// One SAI receiver handles both L/R channels.
static Microphone *active_mic = NULL;

static int16_t convert_pcm24_to_pcm16(uint32_t raw);
static void ring_push_half(Microphone *mic, size_t start);

bool microphone_init(Microphone *mic,
                     SAI_HandleTypeDef *hsai)
{
    if (mic == NULL || hsai == NULL) {
        return false;
    }

    mic->initialized = false;
    mic->recording = false;
    mic->hsai = NULL;
    mic->dma_events = 0;
    mic->processed_events = 0;
    mic->missed_blocks = 0;
    mic->error_code = 0;
    mic->channel = MICROPHONE_LEFT;
    mic->ring_head = 0;
    mic->ring_tail = 0;
    mic->ring_dropped_blocks = 0;

    // SAI and RX DMA must already be initialized.
    if (hsai->hdmarx == NULL ||
        HAL_SAI_GetState(hsai) != HAL_SAI_STATE_READY) {
        return false;
    }

    // Expect 32-bit circular DMA transfers.
    if (hsai->hdmarx->Init.Mode != DMA_CIRCULAR ||
        hsai->hdmarx->Init.MemDataAlignment
            != DMA_MDATAALIGN_WORD ||
        hsai->hdmarx->Init.PeriphDataAlignment
            != DMA_PDATAALIGN_WORD) {
        return false;
    }

    mic->hsai = hsai;

    for (size_t i = 0;
         i < MICROPHONE_BUFFER_SIZE;
         i++) {
        mic->buffer[i] = 0;
    }

    mic->initialized = true;
    return true;
}

bool microphone_start(Microphone *mic)
{
    if (mic == NULL || !mic->initialized ||
        mic->recording) {
        return false;
    }

    if (active_mic != NULL && active_mic != mic) {
        return false;
    }

    mic->dma_events = 0;
    mic->processed_events = 0;
    mic->missed_blocks = 0;
    mic->error_code = 0;
    mic->ring_head = 0;
    mic->ring_tail = 0;
    mic->ring_dropped_blocks = 0;

    active_mic = mic;
    mic->recording = true;

    HAL_StatusTypeDef status = HAL_SAI_Receive_DMA(
        mic->hsai,
        (uint8_t *)mic->buffer,
        MICROPHONE_BUFFER_SIZE
    );

    if (status != HAL_OK) {
        mic->recording = false;
        active_mic = NULL;
        return false;
    }

    return true;
}

bool microphone_stop(Microphone *mic)
{
    if (mic == NULL || !mic->recording) {
        return false;
    }

    if (HAL_SAI_DMAStop(mic->hsai) != HAL_OK) {
        return false;
    }

    mic->recording = false;
    active_mic = NULL;

    return true;
}

// First half of the DMA buffer is filled.
void HAL_SAI_RxHalfCpltCallback(
    SAI_HandleTypeDef *hsai)
{
    if (active_mic != NULL &&
        active_mic->recording &&
        active_mic->hsai == hsai) {
        active_mic->dma_events++;
        ring_push_half(active_mic, 0U);
    }
}

// Second half of the DMA buffer is filled.
void HAL_SAI_RxCpltCallback(
    SAI_HandleTypeDef *hsai)
{
    if (active_mic != NULL &&
        active_mic->recording &&
        active_mic->hsai == hsai) {
        active_mic->dma_events++;
        ring_push_half(active_mic, MICROPHONE_BUFFER_SIZE / 2U);
    }
}

// Interrupt context: convert one finished DMA half (BLOCK_SAMPLES stereo frames,
// layout L0, R0, L1, R1, ...) to mono and append it to the ring.
// If the ring cannot hold the whole block, the block is dropped and counted.
#define RING_INDEX_RANGE (2U * MICROPHONE_RING_SAMPLES)

// Samples between tail and head; both indices are in [0, RING_INDEX_RANGE).
static uint32_t ring_used(uint32_t head, uint32_t tail)
{
    return (head >= tail) ? (head - tail) : (head + RING_INDEX_RANGE - tail);
}

static uint32_t ring_advance(uint32_t index, uint32_t n)
{
    index += n;
    return (index >= RING_INDEX_RANGE) ? (index - RING_INDEX_RANGE) : index;
}

static uint32_t ring_slot(uint32_t index)
{
    return (index >= MICROPHONE_RING_SAMPLES) ? (index - MICROPHONE_RING_SAMPLES) : index;
}

uint32_t microphone_ring_level(const Microphone *mic)
{
    if (mic == NULL) {
        return 0;
    }
    return ring_used(mic->ring_head, mic->ring_tail);
}

static void ring_push_half(Microphone *mic, size_t start)
{
    uint32_t head = mic->ring_head;
    uint32_t used = ring_used(head, mic->ring_tail);

    if (MICROPHONE_RING_SAMPLES - used < MICROPHONE_BLOCK_SAMPLES) {
        mic->ring_dropped_blocks++;
        return;
    }

    const MicrophoneChannel channel = mic->channel;

    for (size_t i = 0; i < MICROPHONE_BLOCK_SAMPLES; i++) {
        int32_t left = convert_pcm24_to_pcm16(mic->buffer[start + i * 2U]);
        int32_t right = convert_pcm24_to_pcm16(mic->buffer[start + i * 2U + 1U]);
        int16_t sample;

        if (channel == MICROPHONE_LEFT) {
            sample = (int16_t)left;
        } else if (channel == MICROPHONE_RIGHT) {
            sample = (int16_t)right;
        } else {
            sample = (int16_t)((left + right) / 2);
        }

        mic->ring[ring_slot(ring_advance(head, (uint32_t)i))] = sample;
    }

    // Publish samples before advancing the head.
    __DMB();
    mic->ring_head = ring_advance(head, MICROPHONE_BLOCK_SAMPLES);
}

size_t microphone_read_ring(
    Microphone *mic,
    int16_t *output,
    size_t capacity)
{
    if (mic == NULL || output == NULL || capacity == 0U) {
        return 0;
    }

    uint32_t tail = mic->ring_tail;
    uint32_t available = ring_used(mic->ring_head, tail);
    // Read the samples only after observing the head.
    __DMB();

    size_t n = (available < capacity) ? available : capacity;

    for (size_t i = 0; i < n; i++) {
        output[i] = mic->ring[ring_slot(ring_advance(tail, (uint32_t)i))];
    }

    // Finish reading before releasing the space to the interrupt.
    __DMB();
    mic->ring_tail = ring_advance(tail, (uint32_t)n);

    return n;
}

// SAI error callback.
void HAL_SAI_ErrorCallback(
    SAI_HandleTypeDef *hsai)
{
    if (active_mic != NULL &&
        active_mic->hsai == hsai) {
        active_mic->error_code =
            HAL_SAI_GetError(hsai);
        active_mic->recording = false;
    }
}

// Convert 24-bit signed audio to 16-bit PCM.
static int16_t convert_pcm24_to_pcm16(
    uint32_t raw)
{
    uint32_t value = raw & 0x00FFFFFFU;

    int32_t sample = (int32_t)value;

    // Sign-extend 24-bit two's-complement.
    if (value & 0x00800000U) {
        sample -= 0x01000000;
    }

    return (int16_t)(sample / 256);
}

// Original mono reading function.
// Kept for compatibility with the existing module.
size_t microphone_read_pcm(
    Microphone *mic,
    int16_t *output,
    size_t capacity)
{
    if (mic == NULL || output == NULL ||
        !mic->recording ||
        capacity < MICROPHONE_BLOCK_SAMPLES) {
        return 0;
    }

    uint32_t event = mic->dma_events;

    if (event == mic->processed_events) {
        return 0;
    }

    uint32_t pending =
        event - mic->processed_events;

    if (pending > 1U) {
        mic->missed_blocks += pending - 1U;
    }

    mic->processed_events = event;

    // Odd event: first half completed.
    // Even event: second half completed.
    size_t start = (event & 1U)
        ? 0U
        : MICROPHONE_BUFFER_SIZE / 2U;

    for (size_t i = 0;
         i < MICROPHONE_BLOCK_SAMPLES;
         i++) {

        uint32_t raw_left =
            mic->buffer[start + i * 2U];

        uint32_t raw_right =
            mic->buffer[start + i * 2U + 1U];

        int32_t left =
            convert_pcm24_to_pcm16(raw_left);

        int32_t right =
            convert_pcm24_to_pcm16(raw_right);

        if (mic->channel == MICROPHONE_LEFT) {
            output[i] = (int16_t)left;
        }
        else if (mic->channel == MICROPHONE_RIGHT) {
            output[i] = (int16_t)right;
        }
        else {
            output[i] =
                (int16_t)((left + right) / 2);
        }
    }

    // Reject a block if DMA advanced during copy.
    if (mic->dma_events != event) {
        mic->missed_blocks++;
        return 0;
    }

    return MICROPHONE_BLOCK_SAMPLES;
}

// NEW: Stereo reading function.
// DMA layout: L0, R0, L1, R1, L2, R2, ...
//
// Both channels come from the same DMA block.
size_t microphone_read_stereo(
    Microphone *mic,
    int16_t *left,
    int16_t *right,
    size_t capacity)
{
    if (mic == NULL ||
        left == NULL ||
        right == NULL ||
        !mic->recording ||
        capacity < MICROPHONE_BLOCK_SAMPLES) {
        return 0;
    }

    uint32_t event = mic->dma_events;

    if (event == mic->processed_events) {
        return 0;
    }

    uint32_t pending =
        event - mic->processed_events;

    if (pending > 1U) {
        mic->missed_blocks += pending - 1U;
    }

    mic->processed_events = event;

    size_t start = (event & 1U)
        ? 0U
        : MICROPHONE_BUFFER_SIZE / 2U;

    for (size_t i = 0;
         i < MICROPHONE_BLOCK_SAMPLES;
         i++) {

        uint32_t raw_left =
            mic->buffer[start + i * 2U];

        uint32_t raw_right =
            mic->buffer[start + i * 2U + 1U];

        left[i] =
            convert_pcm24_to_pcm16(raw_left);

        right[i] =
            convert_pcm24_to_pcm16(raw_right);
    }

    // Reject data if DMA advanced while copying.
    if (mic->dma_events != event) {
        mic->missed_blocks++;
        return 0;
    }

    return MICROPHONE_BLOCK_SAMPLES;
}

bool microphone_set_channel(
    Microphone *mic,
    MicrophoneChannel channel)
{
    if (mic == NULL ||
        !mic->initialized ||
        mic->recording) {
        return false;
    }

    if (channel != MICROPHONE_LEFT &&
        channel != MICROPHONE_RIGHT &&
        channel != MICROPHONE_MIX) {
        return false;
    }

    mic->channel = channel;
    return true;
}
