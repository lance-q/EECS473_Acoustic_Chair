#ifndef MICROPHONE_H
#define MICROPHONE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32l4xx_hal.h"


/**
 * Audio timing (48 kHz sample rate)
 *
 * Each second is split into 16 slices: 48,000 / 16 = 3000 samples <-> 62.5 ms per slice.
 * 
 * DMA buffer: 256 words = 128 stereo frames (1 frame = left + right slot).
 * Each interrupt handles half the buffer: 64 frames -> 64 mono samples (1.33 ms).
 * 
 * Ring: 2048 mono samples = 42.7 ms.
 */
#define MICROPHONE_BUFFER_SIZE 256U
#define MICROPHONE_BLOCK_SAMPLES (MICROPHONE_BUFFER_SIZE / 4U)
#define MICROPHONE_RING_SAMPLES 2048U


/**
 * ---- The MicrophoneLevels struct ----
 * Stores loudness totals per I2S slot: index 0 = left slot, 1 = right slot.
 */
typedef struct {
    int64_t sum[2];
    uint64_t sumsq[2];
    uint32_t count;
} MicrophoneLevels;


/**
 * ---- The Microphone struct ----
 * Holds the DMA buffer, the mono ring buffer, and the microphone selection state.
 */
typedef struct {

    SAI_HandleTypeDef *hsai;
    uint32_t buffer[MICROPHONE_BUFFER_SIZE]; // the DMA buffer
    bool initialized;
    volatile bool recording;

    volatile uint32_t dma_events; // increment with each interrupt callback
    volatile uint32_t error_code;

    int16_t ring[MICROPHONE_RING_SAMPLES]; // the ring buffer
    volatile uint32_t ring_head;           // point to next slot that will be written
    volatile uint32_t ring_tail;           // point to next slot that will be read
    volatile uint32_t ring_dropped_blocks;

    volatile uint8_t slot;                  // which microphone is being written into the ring right now (0 = left, 1 = right)
    volatile uint8_t next_slot;             // which microphone to switch to
    volatile bool switch_pending;           // whether a switch is scheduled and waiting. Set back to false once the switch happens
    volatile uint32_t switch_at;            // the sample position where the switch happens.
    volatile uint32_t samples_written;
    uint32_t samples_read;

    MicrophoneLevels levels;                // read every second to find which side is snoring (for the air control)
    MicrophoneLevels select_levels;         // read and cleared every slice to pick which microphone to feed to the model

} Microphone;


/**
 * ---- Lifecycle ---- 
 */
/* Set up the microphone on an already-initialized SAI with circular DMA. Returns false on failure. */
bool microphone_init(Microphone *mic, SAI_HandleTypeDef *hsai);

/* Clear the ring and start recording. Returns false if not initialized, already recording, or DMA fails. */
bool microphone_start(Microphone *mic);

/* Stop recording. Returns false if not recording or DMA fails to stop. */
bool microphone_stop(Microphone *mic);


/**
 * ---- Ring buffer ---- 
 */
/* Read up to <capacity> samples from the ring into <output>. Returns how many were read (0 if empty). */
size_t microphone_read_ring(Microphone *mic, int16_t *output, size_t capacity);

/* Return the number of unread samples in the ring. */
uint32_t microphone_ring_level(const Microphone *mic);


/**
 * ---- Microphone selection ---- 
 */
/* Return each microphone's power since the last call, then reset. Called every slice to pick which microphone to feed. */
void microphone_take_select_levels(Microphone *mic, float *left_power, float *right_power);

/* Return the total number of samples read from the ring since start. */
uint32_t microphone_samples_read(const Microphone *mic);

/* Switch the ring to <slot> (0 = left, 1 = right) at sample position <at_sample>. */
void microphone_schedule_slot(Microphone *mic, uint8_t slot, uint32_t at_sample);

/* Return the microphone currently written into the ring (0 = left, 1 = right). */
uint8_t microphone_slot(const Microphone *mic);


/**
 * ---- Loudness per side ---- 
 */
/* Return each microphone's power since the last call, then reset. Called every second to find the louder side. */
void microphone_take_levels(Microphone *mic, float *left_power, float *right_power);


#endif
