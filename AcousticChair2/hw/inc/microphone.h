#ifndef MICROPHONE_H
#define MICROPHONE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32l4xx_hal.h"

#define MICROPHONE_BUFFER_SIZE 256U // for DMA buffer

#define MICROPHONE_BLOCK_SAMPLES (MICROPHONE_BUFFER_SIZE / 4U)

#define MICROPHONE_RING_SAMPLES 3072U // for Ring buffer

typedef enum {
    MICROPHONE_LEFT,
    MICROPHONE_RIGHT,
    MICROPHONE_MIX
} MicrophoneChannel;

typedef struct {
    SAI_HandleTypeDef *hsai;
    MicrophoneChannel channel;

    uint32_t buffer[MICROPHONE_BUFFER_SIZE];

    bool initialized;
    volatile bool recording;

    volatile uint32_t dma_events;   // Number of completed DMA half-buffers
    // uint32_t processed_events;      // Number of processed DMA half-buffers
    // uint32_t missed_blocks;         // Number of missed audio blocks
    volatile uint32_t error_code;   // HAL error information

    int16_t ring[MICROPHONE_RING_SAMPLES];
    volatile uint32_t ring_head;     // written by the interrupt
    volatile uint32_t ring_tail;     // written by microphone_read_ring()
    volatile uint32_t ring_dropped_blocks; // DMA blocks dropped because the ring was full

} Microphone;

bool microphone_init(Microphone *mic, SAI_HandleTypeDef *hsai);
bool microphone_start(Microphone *mic);
bool microphone_stop(Microphone *mic);

size_t microphone_read_ring(Microphone *mic, int16_t *output, size_t capacity);
uint32_t microphone_ring_level(const Microphone *mic);
bool microphone_set_channel(Microphone *mic, MicrophoneChannel channel);

// size_t microphone_read_pcm(Microphone *mic, int16_t *output, size_t capacity); // Read one mono PCM block
// size_t microphone_read_stereo(Microphone *mic, int16_t *left, int16_t *right, size_t capacity);


#endif
