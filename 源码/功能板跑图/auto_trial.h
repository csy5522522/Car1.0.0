#ifndef AUTO_TRIAL_H
#define AUTO_TRIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct { int16_t x, y; } TrialPoint;

typedef struct {
    uint32_t (*now)(void);
    bool (*cancelled)(void);
    bool (*request)(uint8_t, const uint8_t *, uint8_t, uint16_t, bool);
    const uint8_t *reply;
} TrialControl;

bool auto_trial_run(const TrialControl *control, bool empty);

#endif
