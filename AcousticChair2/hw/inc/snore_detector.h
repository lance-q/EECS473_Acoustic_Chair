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

/* The sample rate must match the exported model's configuration. */
bool snore_detector_init(uint32_t actual_sample_rate_hz);

/* May block during MFE processing and neural-network inference. */
SnoreStatus snore_detector_feed(const int16_t *pcm,
                                size_t count,
                                float *snore_score);

/* Call after gaps in input audio (for example, DMA overrun). */
void snore_detector_reset(void);

/* SDK error from the last failed continuous inference. */
int snore_detector_last_error(void);

/* MFE (dsp) and neural-network (cls) time of the last inference, in ms. */
void snore_detector_last_timing(int *dsp_ms, int *cls_ms);

/* Model-specific values provided by the exported Edge Impulse metadata. */
uint32_t snore_detector_model_frequency(void);
uint32_t snore_detector_slice_samples(void);

#ifdef __cplusplus
}
#endif

#endif /* SNORE_DETECTOR_H */