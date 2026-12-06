#include "snore_detector.h"

#include <cstring>

#include "model-parameters/model_metadata.h"
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

#if EI_CLASSIFIER_FREQUENCY != 48000
#error "This adapter was written for the 48000 Hz snoring model."
#endif
#if EI_CLASSIFIER_LABEL_COUNT != 2
#error "Expected the exported model to have two classification labels."
#endif
#if (EI_CLASSIFIER_SLICE_SIZE == 0)
#error "The Edge Impulse audio slice size must be positive."
#endif

namespace {

/* WARNING: default model = 12000 int16_t = 24 KB RAM.
   This and the Edge Impulse feature buffers may exceed 64 KB total SRAM.
   Placed in SRAM2 (not zeroed at startup; cleared in snore_detector_init). */
__attribute__((section(".ram2"), aligned(4)))
static int16_t audio_slice[EI_CLASSIFIER_SLICE_SIZE];
static size_t slice_filled = 0;
static uint32_t completed_slices = 0;
static bool ready = false;
static int last_error = 0;
// Timing of the last run_classifier_continuous() call, filled by the SDK.
static int last_dsp_ms = 0;
static int last_cls_ms = 0;

static int read_pcm_as_float(size_t offset, size_t length, float *out) {
    if (out == nullptr ||
        offset > EI_CLASSIFIER_SLICE_SIZE ||
        length > EI_CLASSIFIER_SLICE_SIZE - offset) {
        return -1;
    }

    // Edge Impulse audio DSP expects PCM magnitudes, not values scaled to [-1, 1].
    for (size_t i = 0; i < length; ++i) {
        out[i] = static_cast<float>(audio_slice[offset + i]);
    }
    return 0;
}

} // namespace

extern "C" void snore_detector_last_timing(int *dsp_ms, int *cls_ms) {
    if (dsp_ms != nullptr) {
        *dsp_ms = last_dsp_ms;
    }
    if (cls_ms != nullptr) {
        *cls_ms = last_cls_ms;
    }
}

extern "C" uint32_t snore_detector_model_frequency(void) {
    return static_cast<uint32_t>(EI_CLASSIFIER_FREQUENCY);
}

extern "C" uint32_t snore_detector_slice_samples(void) {
    return static_cast<uint32_t>(EI_CLASSIFIER_SLICE_SIZE);
}

extern "C" uint32_t snore_detector_slice_room(void) {
    return static_cast<uint32_t>(EI_CLASSIFIER_SLICE_SIZE - slice_filled);
}

extern "C" bool snore_detector_init(uint32_t actual_sample_rate_hz) {
    ready = false;
    last_error = 0;
    slice_filled = 0;
    completed_slices = 0;

    if (actual_sample_rate_hz == 0) {
        return false;
    }

    const uint32_t expected = EI_CLASSIFIER_FREQUENCY;
    const uint32_t diff = (actual_sample_rate_hz >= expected)
        ? actual_sample_rate_hz - expected
        : expected - actual_sample_rate_hz;

    // Allow a maximum 1% clock mismatch; not a resampler.
    if (diff > expected / 100U) {
        return false;
    }

    std::memset(audio_slice, 0, sizeof audio_slice);
    run_classifier_init();
    ready = true;
    return true;
}

extern "C" void snore_detector_reset(void) {
    if (!ready) { return;}
    slice_filled = 0;
    completed_slices = 0;
    last_error = 0;
    run_classifier_init();
}

extern "C" int snore_detector_last_error(void) {
    return last_error;
}

extern "C" SnoreStatus snore_detector_feed(const int16_t *pcm, size_t count, float *snore_score) {
    if (!ready || pcm == nullptr || snore_score == nullptr) {
        return SNORE_ERROR;
    }

    SnoreStatus status = SNORE_WAITING;
    while (count != 0U) {
        const size_t remaining = EI_CLASSIFIER_SLICE_SIZE - slice_filled;
        const size_t n = count < remaining ? count : remaining;

        std::memcpy(audio_slice + slice_filled, pcm, n * sizeof(*pcm));
        slice_filled += n;
        pcm += n;
        count -= n;

        if (slice_filled != EI_CLASSIFIER_SLICE_SIZE) {
            continue;
        }

        signal_t signal = {};
        signal.total_length = EI_CLASSIFIER_SLICE_SIZE;
        signal.get_data = &read_pcm_as_float;

        ei_impulse_result_t result = {};
        const EI_IMPULSE_ERROR err = run_classifier_continuous(&signal, &result, false);
        slice_filled = 0;
        last_dsp_ms = result.timing.dsp;
        last_cls_ms = result.timing.classification;

        if (err != EI_IMPULSE_OK) {
            last_error = static_cast<int>(err);
            return SNORE_ERROR;
        }

        if (completed_slices < EI_CLASSIFIER_SLICES_PER_MODEL_WINDOW) {
            ++completed_slices;
        }
        if (completed_slices < EI_CLASSIFIER_SLICES_PER_MODEL_WINDOW) {
            continue;
        }

        // Do not rely on the order of categories.
        bool found = false;
        for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; ++i) {
            const char *label = result.classification[i].label;
            if (label != nullptr && std::strcmp(label, "Snoring") == 0) {
                *snore_score = result.classification[i].value;
                found = true;
                break;
            }
        }
        if (!found) {
            last_error = -2;
            return SNORE_ERROR;
        }
        status = SNORE_PREDICTION_READY;
    }
    return status;
}