#ifndef KEY2_LOG_H
#define KEY2_LOG_H

#include "key2_radar.h"

typedef enum {
    KEY2_LOG_SERVO_PREPARE = 1, KEY2_LOG_EXTENDING, KEY2_LOG_EXTENDED,
    KEY2_LOG_RADAR_START, KEY2_LOG_RADAR_DONE, KEY2_LOG_TORQUE_RESTORE, KEY2_LOG_TORQUE_RESTORED,
    KEY2_LOG_RETRACTING, KEY2_LOG_RETRACTED, KEY2_LOG_RETRACT_FAILED, KEY2_LOG_KEY1_START,
    KEY2_LOG_RADAR_IDLE_CHECK, KEY2_LOG_EXTENDED_STABLE, KEY2_LOG_SCAN_HOME_VERIFIED
} Key2LogStage;

typedef enum {
    KEY2_LOG_SUCCESS = 0, KEY2_LOG_CANCELLED, KEY2_LOG_SERVO_ERROR,
    KEY2_LOG_RADAR_ERROR, KEY2_LOG_RESTORE_ERROR, KEY2_LOG_LOG_ERROR, KEY2_LOG_RETRACT_ERROR
} Key2LogOutcome;

typedef struct {
    uint32_t end_ms;
    int32_t initial_position, extended_position, final_position; /* INT32_MIN if unknown */
    uint8_t outcome, servo_failure, restore_failure, failed_command, device_reason;
    uint8_t restore_command, restore_reason;
    int8_t initial_torque; /* -1 if unknown */
} Key2LogResult;

/* Both keys append to the journal while space remains. Only a physical KEY2
 * run can rotate it. This RAM slot holds the last KEY1 scan when append is
 * unavailable, in the identical record format, until reset or replacement. */
#define KEY1_RAM_SLOT_BYTES 512u
extern volatile uint8_t key1_ram_scan[KEY1_RAM_SLOT_BYTES];
bool key1_log_begin(uint32_t start_ms);
bool key2_log_begin(uint32_t start_ms);
bool key2_log_stage(Key2LogStage stage, uint32_t now_ms, int32_t value);
bool key2_log_scan(Key2RadarError error, const Key2RadarResult *radar);
bool key2_log_finish(const Key2LogResult *result);

#endif
