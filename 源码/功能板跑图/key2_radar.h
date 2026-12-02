#ifndef KEY2_RADAR_H
#define KEY2_RADAR_H

#include <stdbool.h>
#include <stdint.h>

enum { KEY2_RADAR_MAX_OBSTACLES = 25, KEY2_RADAR_LAPS = 14 };

typedef enum {
    KEY2_RADAR_OK = 0, KEY2_RADAR_CANCELLED, KEY2_RADAR_BUSY,
    KEY2_RADAR_UART_ERROR, KEY2_RADAR_QUERY_TIMEOUT, KEY2_RADAR_VERSION,
    KEY2_RADAR_POSE, KEY2_RADAR_REJECTED, KEY2_RADAR_REMOTE_ERROR,
    KEY2_RADAR_STALLED, KEY2_RADAR_SCAN_TIMEOUT, KEY2_RADAR_BAD_RESULT,
    KEY2_RADAR_STOP_FAILED, KEY2_RADAR_INVALID_ARGUMENT
} Key2RadarError;

typedef enum {
    KEY2_RADAR_LINK = 1, /* Value is (major << 8) | minor. */
    KEY2_RADAR_ZONE, KEY2_RADAR_STARTED, KEY2_RADAR_LAP, KEY2_RADAR_STOPPED
} Key2RadarEvent;

typedef struct {
    int16_t x_mm, y_mm;
    uint8_t grid, frame_hits, confidence;
    uint16_t point_count;
} Key2RadarObstacle;

typedef struct {
    uint32_t (*millis)(void);
    bool (*cancel)(void);
    void (*event)(Key2RadarEvent event, uint32_t value);
    void (*obstacle)(uint8_t index, const Key2RadarObstacle *obstacle);
} Key2RadarHooks;

typedef struct {
    uint32_t scan_sequence;
    uint16_t detail, heading_q6;
    int16_t pose_x_mm, pose_y_mm;
    uint8_t zone, firmware_major, firmware_minor, laps, count, remote_code;
    bool stop_confirmed;
    Key2RadarObstacle obstacles[KEY2_RADAR_MAX_OBSTACLES];
} Key2RadarResult;

/* Confirm idle before servo motion. If acquisition is active, send STOP and
 * verify a fresh HELLO reports idle. This function never starts acquisition. */
Key2RadarError key2_radar_ensure_idle(const Key2RadarHooks *hooks, Key2RadarResult *result);

/* Optional event/obstacle hooks. Obstacle callbacks use zero-based indices
 * and run only after the locked result and STOP have both been confirmed. */
Key2RadarError key2_radar_scan(const Key2RadarHooks *hooks, Key2RadarResult *result);
const char *key2_radar_error_name(Key2RadarError error);

#endif
