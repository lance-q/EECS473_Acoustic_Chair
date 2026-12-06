#ifndef SNORE_DETECTOR_H
#define SNORE_DETECTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SNORE_ERROR = -1,
    SNORE_WAITING = 0,
    SNORE_PREDICTION_READY = 1
} SnoreStatus;

bool snore_detector_init(uint32_t actual_sample_rate_hz);

SnoreStatus snore_detector_feed(const int16_t *pcm, size_t count, float *snore_score);

void snore_detector_reset(void);

int snore_detector_last_error(void);

void snore_detector_last_timing(int *dsp_ms, int *cls_ms);

uint32_t snore_detector_model_frequency(void);
uint32_t snore_detector_slice_samples(void);

uint32_t snore_detector_slice_room(void);

#ifdef __cplusplus
}
#endif

#endif