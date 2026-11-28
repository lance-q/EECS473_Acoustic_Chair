#ifndef SNORE_MONITOR_H
#define SNORE_MONITOR_H

/* Microphone capture + snore detection -> left/right snoring flags.
   Wraps the microphone driver and the Edge Impulse snore detector and
   prints one status line per second on USART2. */

#include "main.h"
#include <stdbool.h>

/* Snore score (0..1) at or above this counts as a snore. */
#define SNORE_THRESHOLD 0.80f

/* Snores come once per breath, so keep reporting snoring on a side until
   no snore has been heard on that side for this long. */
#define SNORE_RELEASE_MS 5000U

/* Side detection: one microphone must be this many times louder (power
   ratio) than the other for the snore to count as that side. Otherwise
   it is a tie and both sides are marked. 1.5 is about 1.8 dB. */
#define SIDE_MARGIN 1.5f

/* Calibration: each microphone's power is multiplied by its gain before
   comparing. Make a sound centred between the mics and adjust until the
   logged L and R are about equal. */
#define MIC_LEFT_POWER_GAIN 1.0f
#define MIC_RIGHT_POWER_GAIN 1.0f

/* Set to 1 if the I2S left-slot microphone sits on the chair's right side. */
#define MIC_SWAP_SIDES 0

/* Start the detector and the stereo microphone DMA. Returns false on error. */
bool SnoreMonitor_Init(SAI_HandleTypeDef *hsai);

/* Call every main-loop pass: feeds audio to the detector and, once per
   second, updates the snoring flags and prints the status line. */
void SnoreMonitor_Update(void);

/* Per-side snoring: true from a snore localized to that side (or a tie)
   until SNORE_RELEASE_MS passes without another one on that side. */
bool SnoreMonitor_IsLeftSnoring(void);
bool SnoreMonitor_IsRightSnoring(void);

#endif /* SNORE_MONITOR_H */
