#ifndef TASK5_INDICATORS_H
#define TASK5_INDICATORS_H

#include <stdint.h>

#include "auto_control.h"

#define TASK5_INDICATOR_LED0       0x01U
#define TASK5_INDICATOR_LED1       0x02U
#define TASK5_INDICATOR_BUZZER     0x04U

#define TASK5_BUSY_BLINK_HALF_MS   250UL
#define TASK5_LOCK_BLINK_PERIOD_MS 1200UL
#define TASK5_LOCK_BLINK_ON_MS     150UL
#define TASK5_LOCK_BLINK_GAP_MS    150UL
#define TASK5_LOCK_BEEP_ON_MS      120UL
#define TASK5_ERROR_BLINK_HALF_MS  250UL
#define TASK5_ERROR_BEEP_MS        600UL

static inline uint8_t Task5_IndicatorPattern(uint8_t pageActive,
                                              uint8_t state,
                                              uint32_t elapsedMs)
{
    uint8_t pattern = 0U;
    uint32_t phase;

    if (pageActive == 0U)
    {
        return 0U;
    }

    if (state == AUTO_STATE_WAIT_PI || state == AUTO_STATE_PROBE ||
        state == AUTO_STATE_DUAL || state == AUTO_STATE_TRACK)
    {
        if (((elapsedMs / TASK5_BUSY_BLINK_HALF_MS) & 1UL) == 0UL)
        {
            pattern |= TASK5_INDICATOR_LED0;
        }
        return pattern;
    }

    if (state == AUTO_STATE_LOCKED)
    {
        phase = elapsedMs % TASK5_LOCK_BLINK_PERIOD_MS;
        if (phase < TASK5_LOCK_BLINK_ON_MS ||
            (phase >= (TASK5_LOCK_BLINK_ON_MS + TASK5_LOCK_BLINK_GAP_MS) &&
             phase < (2UL * TASK5_LOCK_BLINK_ON_MS +
                      TASK5_LOCK_BLINK_GAP_MS)))
        {
            pattern |= TASK5_INDICATOR_LED1;
        }

        /* A double chirp is emitted only once when LOCKED is entered. */
        if (elapsedMs < TASK5_LOCK_BEEP_ON_MS ||
            (elapsedMs >= (TASK5_LOCK_BEEP_ON_MS +
                           TASK5_LOCK_BLINK_GAP_MS) &&
             elapsedMs < (2UL * TASK5_LOCK_BEEP_ON_MS +
                          TASK5_LOCK_BLINK_GAP_MS)))
        {
            pattern |= TASK5_INDICATOR_BUZZER;
        }
        return pattern;
    }

    if (state == AUTO_STATE_ERROR)
    {
        pattern |= (((elapsedMs / TASK5_ERROR_BLINK_HALF_MS) & 1UL) == 0UL) ?
                   TASK5_INDICATOR_LED0 : TASK5_INDICATOR_LED1;
        if (elapsedMs < TASK5_ERROR_BEEP_MS)
        {
            pattern |= TASK5_INDICATOR_BUZZER;
        }
    }
    return pattern;
}

#endif
