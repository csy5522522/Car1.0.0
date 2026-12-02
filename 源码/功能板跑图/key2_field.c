#include "key2_field.h"
#include "auto_config.h"
#include "key2_log.h"
#include "key2_servo.h"

typedef struct {
    TrialObstacle *obstacles;
    size_t capacity, count;
} FieldMap;

static Key2RadarError map_scan(const Key2RadarResult *scan, FieldMap *map)
{
    enum { FIELD_MM = 2400 };
    if (scan->zone != 1 || scan->pose_x_mm < 0 || scan->pose_x_mm >= FIELD_MM ||
        scan->pose_y_mm < 0 || scan->pose_y_mm >= FIELD_MM) return KEY2_RADAR_POSE;
    if (scan->count > map->capacity) return KEY2_RADAR_BAD_RESULT;
#if TRIAL_RADAR_EXPECT_COUNT >= 0
    if (scan->count != TRIAL_RADAR_EXPECT_COUNT) return KEY2_RADAR_BAD_RESULT;
#endif
#if TRIAL_RADAR_POSE_REQUIRED
    const int dx = scan->pose_x_mm - TRIAL_RADAR_POSE_X, dy = scan->pose_y_mm - TRIAL_RADAR_POSE_Y;
    const int dh = (int)scan->heading_q6 - TRIAL_RADAR_POSE_H;
    if (dx * dx + dy * dy > 100 || ((dh < -64 || dh > 64) && dh > -22976 && dh < 22976))
        return KEY2_RADAR_POSE;
#endif
    for (size_t i = 0; i < scan->count; ++i) {
        const int x = scan->obstacles[i].x_mm, y = scan->obstacles[i].y_mm;
        if (x < 0 || x >= FIELD_MM || y < 0 || y >= FIELD_MM)
            return KEY2_RADAR_BAD_RESULT;
        /* The node already applied its heading. Anchor its returned vector at
         * the extended sensor center using the configured planner axes. */
        const int dx = x - scan->pose_x_mm, dy = y - scan->pose_y_mm;
        const int field_x = FIELD_MM - KEY1_RADAR_U_MM + TRIAL_RADAR_A * dx + TRIAL_RADAR_B * dy;
        const int field_y = FIELD_MM - KEY1_RADAR_V_MM + TRIAL_RADAR_C * dx + TRIAL_RADAR_D * dy;
        /* A signed center outside the field may still overlap the edge. */
        map->obstacles[i] = (TrialObstacle){(int16_t)field_x, (int16_t)field_y, 25 + TRIAL_RADAR_PAD_MM};
    }
    map->count = scan->count;
    return KEY2_RADAR_OK;
}

static Key2LogOutcome scan_then_retract(Key2Servo *servo, const Key2RadarHooks *hooks,
                                        bool *logged, FieldMap *map)
{
    Key2LogOutcome outcome = KEY2_LOG_LOG_ERROR;
    *logged = key2_log_stage(KEY2_LOG_EXTENDED, hooks->millis(), servo->position);
    if (*logged && !key2_servo_wait_settled(servo, hooks->millis, hooks->cancel))
        return servo->failure == SERVO_CANCELLED ? KEY2_LOG_CANCELLED : KEY2_LOG_SERVO_ERROR;
    *logged = *logged && key2_log_stage(KEY2_LOG_EXTENDED_STABLE, hooks->millis(), servo->position)
                      && key2_log_stage(KEY2_LOG_RADAR_START, hooks->millis(), 1);
    if (*logged) {
        Key2RadarResult scan;
        Key2RadarError error = key2_radar_scan(hooks, &scan);
        if (error == KEY2_RADAR_OK && map) error = map_scan(&scan, map);
        /* Commit the obstacle list before any return motion can fail. */
        *logged = key2_log_scan(error, &scan);
        if (!key2_log_stage(KEY2_LOG_RADAR_DONE, hooks->millis(), error)) *logged = false;
        if (error == KEY2_RADAR_CANCELLED) return KEY2_LOG_CANCELLED;
        if (!scan.stop_confirmed) return KEY2_LOG_RADAR_ERROR;
        outcome = error == KEY2_RADAR_OK ? KEY2_LOG_SUCCESS : KEY2_LOG_RADAR_ERROR;
    }

    if (hooks->cancel()) return KEY2_LOG_CANCELLED;
    if (!key2_log_stage(KEY2_LOG_RETRACTING, hooks->millis(), KEY2_SERVO_HOME)) *logged = false;
    if (!key2_servo_retract(servo)) {
        if (!key2_log_stage(KEY2_LOG_RETRACT_FAILED, hooks->millis(), servo->failure)) *logged = false;
        return servo->failure == SERVO_CANCELLED ? KEY2_LOG_CANCELLED : KEY2_LOG_RETRACT_ERROR;
    }
    if (!key2_log_stage(KEY2_LOG_RETRACTED, hooks->millis(), servo->position)) *logged = false;
    return outcome;
}

static Key2LogOutcome extend_and_scan(Key2Servo *servo, const Key2RadarHooks *hooks,
                                      bool *logged, FieldMap *map, Key2LogResult *record)
{
    Key2RadarResult idle;
    Key2RadarError error = key2_radar_ensure_idle(hooks, &idle);
    *logged = key2_log_stage(KEY2_LOG_RADAR_IDLE_CHECK, hooks->millis(), error);
    if (error != KEY2_RADAR_OK) {
        if (!key2_log_scan(error, &idle)) *logged = false;
        return error == KEY2_RADAR_CANCELLED ? KEY2_LOG_CANCELLED : KEY2_LOG_RADAR_ERROR;
    }
    *logged = *logged && key2_log_stage(KEY2_LOG_EXTENDING, hooks->millis(), KEY2_SERVO_EXTENDED);
    if (!*logged) return KEY2_LOG_LOG_ERROR;
    const bool extended = key2_servo_extend(servo, map != NULL);
    if (map && servo->scan_home_position != INT32_MIN &&
        !key2_log_stage(KEY2_LOG_SCAN_HOME_VERIFIED, hooks->millis(), servo->scan_home_position)) *logged = false;
    if (!extended)
        return servo->failure == SERVO_CANCELLED ? KEY2_LOG_CANCELLED : KEY2_LOG_SERVO_ERROR;
    record->extended_position = servo->position;
    return scan_then_retract(servo, hooks, logged, map);
}

static bool field_scan(uint32_t (*millis)(void), bool (*cancel)(void), FieldMap *map)
{
    if (map ? !key1_log_begin(millis()) : !key2_log_begin(millis())) return false;
    Key2Servo servo = {.position = INT32_MIN, .initial_position = INT32_MIN,
                       .final_position = INT32_MIN, .scan_home_position = INT32_MIN};
    Key2LogResult record = {.extended_position = INT32_MIN, .final_position = INT32_MIN};
    const Key2RadarHooks hooks = {.millis = millis, .cancel = cancel};
    bool logged = !map || key2_log_stage(KEY2_LOG_KEY1_START, millis(), 1);
    record.outcome = logged ? extend_and_scan(&servo, &hooks, &logged, map, &record) : KEY2_LOG_LOG_ERROR;
    record.initial_position = servo.initial_position;
    record.initial_torque = servo.torque_known ? (int8_t)servo.initial_torque : -1;
    const bool restore = servo.torque_known && servo.write_attempted;
    servo.release_requested = record.outcome == KEY2_LOG_CANCELLED || cancel();
    if (restore && !key2_log_stage(KEY2_LOG_TORQUE_RESTORE, millis(), key2_servo_keep_torque(&servo))) logged = false;
    if (!key2_servo_finish(&servo)) {
        record.outcome = KEY2_LOG_RESTORE_ERROR;
    } else if (restore && !key2_log_stage(KEY2_LOG_TORQUE_RESTORED, millis(), key2_servo_keep_torque(&servo))) {
        logged = false;
    }
    if (servo.release_requested && record.outcome == KEY2_LOG_SUCCESS) record.outcome = KEY2_LOG_CANCELLED;
    if (map && record.outcome == KEY2_LOG_SUCCESS &&
        (!servo.retracted || servo.final_position < KEY2_SERVO_HOME - KEY2_SERVO_TOLERANCE ||
         servo.final_position > KEY2_SERVO_HOME + KEY2_SERVO_TOLERANCE)) {
        servo.failure = SERVO_POSITION_MISMATCH;
        servo.failed_command = 0x32;
        record.outcome = KEY2_LOG_RETRACT_ERROR;
    }
    record.servo_failure = servo.failure;
    record.failed_command = servo.failed_command;
    record.device_reason = servo.device_reason;
    record.restore_failure = servo.restore_failure;
    record.restore_command = servo.restore_command;
    record.restore_reason = servo.restore_reason;
    record.final_position = servo.final_position;
    record.end_ms = millis();
    if (!logged) record.outcome = KEY2_LOG_LOG_ERROR;
    return key2_log_finish(&record) && record.outcome == KEY2_LOG_SUCCESS;
}

bool key2_field_scan(uint32_t (*millis)(void), bool (*cancel)(void))
{
    return field_scan(millis, cancel, NULL);
}

bool key1_field_scan(uint32_t (*millis)(void), bool (*cancel)(void),
                     TrialObstacle *obstacles, size_t capacity, size_t *count)
{
    if (!count) return false;
    *count = 0;
    if (!millis || !cancel || !obstacles || cancel()) return false;
    FieldMap map = {.obstacles = obstacles, .capacity = capacity};
    if (!field_scan(millis, cancel, &map) || cancel()) return false;
    *count = map.count;
    return true;
}
