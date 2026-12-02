#ifndef TRIAL_AUTO_RADAR_H
#define TRIAL_AUTO_RADAR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct { int16_t x_mm, y_mm; uint16_t radius_mm; } TrialObstacle;

bool trial_radar_scan(TrialObstacle *obstacles, size_t capacity, size_t *count,
                      uint32_t (*now_ms)(void), bool (*cancelled)(void));

#endif
