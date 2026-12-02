#ifndef KEY2_FIELD_H
#define KEY2_FIELD_H

#include "auto_radar.h"

/* Extended radar centre in the zone 1 diagram, origin at lower left. */
enum { KEY1_RADAR_U_MM = 70, KEY1_RADAR_V_MM = 370 };
/* The calibrated physical extension aligns the radar with the map axes. */
enum { KEY1_RADAR_TRIM_CDEG = 0 };

bool key2_field_scan(uint32_t (*millis)(void), bool (*cancel)(void));
/* KEY1 starts with the chassis disabled. Only publish a map after the scan,
 * STOP, retraction, final position readback and log commit all succeed. */
bool key1_field_scan(uint32_t (*millis)(void), bool (*cancel)(void),
                     TrialObstacle *obstacles, size_t capacity, size_t *count);

#endif
