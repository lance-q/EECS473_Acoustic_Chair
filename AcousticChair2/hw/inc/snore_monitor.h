#ifndef SNORE_MONITOR_H
#define SNORE_MONITOR_H

#include "main.h"
#include <stdbool.h>

#define SNORE_THRESHOLD 0.80f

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
