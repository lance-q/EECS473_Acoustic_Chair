#ifndef SNORE_DETECTOR_H
#define SNORE_DETECTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/**
 * ---- SnoreStatus ----
 * Result of snore_detector_feed().
 */
typedef enum {
    SNORE_ERROR = -1,
    SNORE_WAITING = 0,
    SNORE_PREDICTION_READY = 1
} SnoreStatus;

/*
 * ---- Setup ----
 */
/* Set up the model. Returns false if <actual_sample_rate_hz> is more than 1% off the model's 48 kHz. */
bool snore_detector_init(uint32_t actual_sample_rate_hz);

/* Drop the unfinished slice and the 1 s window. The next score comes after another full second. */
void snore_detector_reset(void);

/*
 * ---- Feeding audio ----
 */
/* Add <count> samples. Runs the model each time a slice (3000 samples) fills. Writes the snore score (0 to 1) to <snore_score> once a full second has been fed. */
SnoreStatus snore_detector_feed(const int16_t *pcm, size_t count, float *snore_score);

/* Return how many more samples the current slice needs. */
uint32_t snore_detector_slice_room(void);

/*
 * ---- Info and debugging ----
 */
/* Return the error code of the last failure (Edge Impulse error, or -2 if the "Snoring" label is missing). */
int snore_detector_last_error(void);

/* Return how long the last run took: feature extraction <dsp_ms> and model <cls_ms>, in ms. */
void snore_detector_last_timing(int *dsp_ms, int *cls_ms);

/* Return the model's sample rate (48000 Hz). */
uint32_t snore_detector_model_frequency(void);

/* Return the number of samples in one slice (3000). */
uint32_t snore_detector_slice_samples(void);


#ifdef __cplusplus
}
#endif

#endif