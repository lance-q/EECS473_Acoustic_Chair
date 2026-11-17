
#ifndef MICROPHONE_H
#define MICROPHONE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32l4xx_hal.h"

// 256 slots, 32-bit for each slot (1 KB). Kept small because the interrupt
// copies each finished half into the mono ring buffer below.
#define MICROPHONE_BUFFER_SIZE 256U

// Each DMA half contains 64 stereo frames (1.33 ms at 48 kHz).
#define MICROPHONE_BLOCK_SAMPLES (MICROPHONE_BUFFER_SIZE / 4U)

// Mono PCM ring buffer filled from the DMA interrupt (any size).
// 3072 samples = 64 ms at 48 kHz: covers a blocking snore inference (~26 ms)
// plus the once-per-second UART prints, with margin. Kept small for RAM.
#define MICROPHONE_RING_SAMPLES 3072U

typedef enum {
    MICROPHONE_LEFT,
    MICROPHONE_RIGHT,
    MICROPHONE_MIX
} MicrophoneChannel;

typedef struct {
    SAI_HandleTypeDef *hsai;

    MicrophoneChannel channel;

    // Raw I2S data written by DMA
    uint32_t buffer[MICROPHONE_BUFFER_SIZE];

    bool initialized;
    volatile bool recording;

    // Number of completed DMA half-buffers
    volatile uint32_t dma_events;

    // Number of processed DMA half-buffers
    uint32_t processed_events;

    // Number of missed audio blocks
    uint32_t missed_blocks;

    // HAL error information
    volatile uint32_t error_code;

    // Mono PCM (selected by `channel`) written by the DMA interrupt.
    // Indices run in [0, 2 * MICROPHONE_RING_SAMPLES) so full and empty are
    // distinguishable for any size; slot = index mod MICROPHONE_RING_SAMPLES.
    int16_t ring[MICROPHONE_RING_SAMPLES];
    volatile uint32_t ring_head;     // written by the interrupt
    volatile uint32_t ring_tail;     // written by microphone_read_ring()

    // DMA blocks dropped because the ring was full (audio gap).
    volatile uint32_t ring_dropped_blocks;

} Microphone;

bool microphone_init(
    Microphone *mic,
    SAI_HandleTypeDef *hsai
);

bool microphone_start(Microphone *mic);

bool microphone_stop(Microphone *mic);

// Read one mono PCM block.
size_t microphone_read_pcm(
    Microphone *mic,
    int16_t *output,
    size_t capacity
);

// Read left and right from the same DMA block.
// NEW: Supports testing two ICS-43434 microphones.
size_t microphone_read_stereo(
    Microphone *mic,
    int16_t *left,
    int16_t *right,
    size_t capacity
);

// Read up to `capacity` mono samples from the interrupt-filled ring buffer.
// Uses the channel selected by microphone_set_channel() (LEFT/RIGHT/MIX).
// Returns the number of samples copied (0 if none are available).
// Do not mix with microphone_read_pcm()/microphone_read_stereo() for audio
// processing; those read the DMA buffer directly and can miss blocks.
size_t microphone_read_ring(
    Microphone *mic,
    int16_t *output,
    size_t capacity
);

// Number of unread samples currently in the ring buffer.
uint32_t microphone_ring_level(const Microphone *mic);

bool microphone_set_channel(
    Microphone *mic,
    MicrophoneChannel channel
);

#endif
