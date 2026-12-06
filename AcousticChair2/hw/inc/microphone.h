#ifndef MICROPHONE_H
#define MICROPHONE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32l4xx_hal.h"

#define MICROPHONE_BUFFER_SIZE 256U // for DMA buffer

#define MICROPHONE_BLOCK_SAMPLES (MICROPHONE_BUFFER_SIZE / 4U)

#define MICROPHONE_RING_SAMPLES 2048U // for Ring buffer (42.7 ms at 48 kHz; inference blocks ~26 ms)

/* Running loudness totals per I2S slot: index 0 = left slot, 1 = right slot. */
typedef struct {
    int64_t sum[2];
    uint64_t sumsq[2];
    uint32_t count;
} MicrophoneLevels;

typedef struct {
    SAI_HandleTypeDef *hsai;

    uint32_t buffer[MICROPHONE_BUFFER_SIZE]; // DMA buffer

    bool initialized;
    volatile bool recording;

    volatile uint32_t dma_events; // increment with each interrupt callback
    volatile uint32_t error_code;

    int16_t ring[MICROPHONE_RING_SAMPLES]; // ring buffer of the selected microphone (mono)
    volatile uint32_t ring_head;           // point to next slot that will be written
    volatile uint32_t ring_tail;           // point to next slot that will be read
    volatile uint32_t ring_dropped_blocks;

    /* Selected microphone slot (0 = left, 1 = right) written into the ring,
       and a pending switch at an exact sample of the ring's stream. */
    volatile uint8_t slot;
    volatile uint8_t next_slot;
    volatile bool switch_pending;
    volatile uint32_t switch_at;       // stream position (samples_written) of the switch
    volatile uint32_t samples_written; // samples pushed into the ring since start
    uint32_t samples_read;             // samples taken out of the ring since start

    MicrophoneLevels levels;        // cleared by microphone_take_levels()
    MicrophoneLevels select_levels; // cleared by microphone_take_select_levels()

} Microphone;

bool microphone_init(Microphone *mic, SAI_HandleTypeDef *hsai);
bool microphone_start(Microphone *mic);
bool microphone_stop(Microphone *mic);

size_t microphone_read_ring(Microphone *mic, int16_t *output, size_t capacity);
uint32_t microphone_ring_level(const Microphone *mic);

/* Stream position of the next sample microphone_read_ring() will return. */
uint32_t microphone_samples_read(const Microphone *mic);

/* Slot whose samples are currently being written into the ring. */
uint8_t microphone_slot(const Microphone *mic);

/* Switch the ring to `slot` starting exactly at stream position `at_sample`
   (which must not have been written yet). Replaces any pending switch. */
void microphone_schedule_slot(Microphone *mic, uint8_t slot, uint32_t at_sample);

/* Per-slot power (DC removed) since the last call of the same function. */
void microphone_take_levels(Microphone *mic, float *left_power, float *right_power);
void microphone_take_select_levels(Microphone *mic, float *left_power, float *right_power);


#endif
