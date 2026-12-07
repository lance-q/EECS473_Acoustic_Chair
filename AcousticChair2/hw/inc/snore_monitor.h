#ifndef SNORE_MONITOR_H
#define SNORE_MONITOR_H

#include "main.h"
#include <stdbool.h>

#define SNORE_THRESHOLD 0.80f

/* Turning a side on: within the last SNORE_CONFIRM_WINDOW_S one-second decisions there
   must be at least SNORE_CONFIRM_SEGMENTS separate snore segments for that side
   (a segment = one or more consecutive snoring seconds; LR counts for both sides).
   A single noise is one segment, so it cannot turn a side on. */
#define SNORE_CONFIRM_WINDOW_S 10U
#define SNORE_CONFIRM_SEGMENTS 2U

/* Turning a side off: once on, a side stays on until SNORE_RELEASE_MS after its
   last snoring second (every snoring second refreshes it). */
#define SNORE_RELEASE_MS 5000U

#define SIDE_MARGIN 1.5f

#define MIC_LEFT_POWER_GAIN 1.0f
#define MIC_RIGHT_POWER_GAIN 1.0f

#define MIC_SELECT_MARGIN 2.0f

#define MIC_SWAP_SIDES 0

bool SnoreMonitor_Init(SAI_HandleTypeDef *hsai);

void SnoreMonitor_Update(void);

bool SnoreMonitor_IsSnoring(void);
bool SnoreMonitor_IsLeftSnoring(void);
bool SnoreMonitor_IsRightSnoring(void);

#endif /* SNORE_MONITOR_H */
