#ifndef SNORE_MONITOR_H
#define SNORE_MONITOR_H

#include "main.h"
#include <stdbool.h>

#define SNORE_THRESHOLD 0.75f       // model score (0 to 1) needed to count as snoring

/* A side is marked as snoring when the last SNORE_CONFIRM_WINDOW_S seconds contain at least
   SNORE_CONFIRM_SEGMENTS snore segments (a segment = one or more snoring seconds in a row). */
#define SNORE_CONFIRM_WINDOW_S 10U
#define SNORE_CONFIRM_SEGMENTS 2U

#define SNORE_RELEASE_MS 5000U      // a side marked as snoring is cleared after 5 s with no snoring detected
                                    // FYI, side = the chair's left or right side (which air bladder to inflate), not the microphone slot

#define SIDE_MARGIN 1.5f            // one side must be this many times louder to count as that side; otherwise both
#define MIC_SELECT_MARGIN 2.0f      // the other microphone must be this many times louder before the model switches to it

#define MIC_LEFT_POWER_GAIN 1.0f    // calibration gain for the left microphone's loudness
#define MIC_RIGHT_POWER_GAIN 1.0f   // calibration gain for the right microphone's loudness

#define MIC_SWAP_SIDES 0            // 1 if the left microphone is mounted on the chair's right side


/*
 * ---- Lifecycle ----
 */
/* Start the snore detector and the microphones. Returns false on failure. */
bool SnoreMonitor_Init(SAI_HandleTypeDef *hsai);

/* Call every main loop. Feeds new audio to the model and updates the snore state once per second. */
void SnoreMonitor_Update(void);

/*
 * ---- Snore state ----
 */
/* Return true if either side is snoring. */
bool SnoreMonitor_IsSnoring(void);

/* Return true if the left side is snoring. */
bool SnoreMonitor_IsLeftSnoring(void);

/* Return true if the right side is snoring. */
bool SnoreMonitor_IsRightSnoring(void);


#endif
