#include "../key2_field.h"
#include "../key2_log.h"
#include "../key2_servo.h"
#include <assert.h>

static int final_position, step;
static bool log_ok, cancelled, retract_ok;
static Key2RadarError radar_error, logged_error;
static Key2LogResult final;
static Key2RadarResult radar;
/* Raw scan from slot 29, before any planner calibration. */
static const Key2RadarResult slot29_radar = {
    .zone=1, .pose_x_mm=114, .pose_y_mm=2243, .heading_q6=12602,
    .firmware_major=1, .firmware_minor=37, .laps=14, .scan_sequence=13,
    .stop_confirmed=true, .count=9,
    .obstacles={{635,904,8,14,100,26}, {1523,795,18,14,100,18}, {2338,239,20,3,21,5},
                {2073,518,21,13,92,18}, {1910,722,18,12,85,19}, {772,1758,6,14,100,70},
                {1568,1698,16,6,42,6}, {1857,820,18,8,57,9}, {2208,329,20,3,21,3}}
};
static bool key1_marker;
static bool key1_window;
static bool idle_checked, settled, stability_logged, scan_logged, scan_payload_logged;
static Key2RadarError idle_error;
static uint8_t settle_failure;

static uint32_t now(void) { return 10; }
static bool cancel(void) { return cancelled; }
bool key2_log_begin(uint32_t tick)
{
    (void)tick;
    step = 0;
    key1_marker = key1_window = false;
    idle_checked = settled = stability_logged = scan_logged = scan_payload_logged = false;
    return true;
}
bool key1_log_begin(uint32_t tick) { key2_log_begin(tick); key1_window = true; return true; }
bool key2_log_stage(Key2LogStage stage, uint32_t tick, int32_t value)
{
    (void)tick;
    if (stage == KEY2_LOG_KEY1_START) { assert(key1_window); key1_marker = true; }
    if (stage == KEY2_LOG_EXTENDING) assert(idle_checked && idle_error == KEY2_RADAR_OK && value == 1797);
    if (stage == KEY2_LOG_RETRACTING) assert(value == 607);
    if (stage == KEY2_LOG_EXTENDED_STABLE) { assert(settled); stability_logged = true; }
    if (stage == KEY2_LOG_RADAR_START) { assert(stability_logged); scan_logged = true; }
    return true;
}
bool key2_log_scan(Key2RadarError error, const Key2RadarResult *scan)
{
    if (idle_error != KEY2_RADAR_OK) {
        assert(step == 0 && error == idle_error && scan->count == 0);
    } else {
        assert(step == 2 && scan->scan_sequence == radar.scan_sequence);
        assert(scan->pose_x_mm == radar.pose_x_mm && scan->pose_y_mm == radar.pose_y_mm &&
               scan->heading_q6 == radar.heading_q6 && scan->count == radar.count);
        assert(scan->zone == radar.zone && scan->laps == radar.laps && scan->remote_code == radar.remote_code &&
               scan->detail == radar.detail && scan->stop_confirmed == radar.stop_confirmed);
        assert(scan->firmware_major == radar.firmware_major && scan->firmware_minor == radar.firmware_minor);
        for (size_t i = 0; i < scan->count; ++i) {
            const Key2RadarObstacle actual = scan->obstacles[i], raw = radar.obstacles[i];
            assert(actual.x_mm == raw.x_mm && actual.y_mm == raw.y_mm && actual.grid == raw.grid);
            assert(actual.frame_hits == raw.frame_hits && actual.confidence == raw.confidence &&
                   actual.point_count == raw.point_count);
        }
        scan_payload_logged = true;
    }
    logged_error = error;
    return true;
}
bool key2_log_finish(const Key2LogResult *record) { final = *record; return log_ok; }
Key2RadarError key2_radar_ensure_idle(const Key2RadarHooks *hooks, Key2RadarResult *result)
{
    (void)hooks;
    assert(step == 0 && !idle_checked);
    idle_checked = true;
    *result = (Key2RadarResult){0};
    return idle_error;
}
bool key2_servo_extend(Key2Servo *servo, bool key1_scan)
{
    assert(key1_scan == key1_window && key1_scan == key1_marker);
    assert(step == 0 && idle_checked && idle_error == KEY2_RADAR_OK);
    ++step;
    servo->write_attempted = servo->torque_known = servo->extended = true;
    servo->position = KEY2_SERVO_EXTENDED;
    return true;
}
bool key2_servo_wait_settled(Key2Servo *servo, uint32_t (*millis)(void), bool (*is_cancelled)(void))
{
    assert(step == 1 && servo->extended && millis && is_cancelled && !is_cancelled());
    servo->failure = settle_failure;
    settled = !settle_failure;
    return settled;
}
Key2RadarError key2_radar_scan(const Key2RadarHooks *hooks, Key2RadarResult *result)
{
    assert(step == 1 && scan_logged && settled && !hooks->cancel());
    ++step;
    *result = radar;
    return radar_error;
}
bool key2_servo_retract(Key2Servo *servo)
{
    assert(step == 2);
    ++step;
    if (!retract_ok) {
        servo->failure = SERVO_EVENT_TIMEOUT;
        return false;
    }
    servo->retracted = true;
    servo->position = KEY2_SERVO_HOME;
    return true;
}
bool key2_servo_keep_torque(const Key2Servo *servo) { (void)servo; return false; }
bool key2_servo_finish(Key2Servo *servo)
{
    ++step;
    servo->final_position = final_position;
    return true;
}

int main(void)
{
    TrialObstacle obstacles[25];
    size_t count;
    log_ok = retract_ok = true;
    final_position = 620;
    radar = slot29_radar;
    /* Replay the raw slot with an aligned sensor and a (70,370) mm pivot. */
    const int uv[9][2] = {{591,1709},{1479,1818},{2294,2374},{2029,2095},{1866,1891},
                          {728,855},{1524,915},{1813,1793},{2164,2284}};
    assert(KEY1_RADAR_TRIM_CDEG == 0);
    assert(key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(count == 9 && key1_marker && scan_payload_logged && logged_error == KEY2_RADAR_OK);
    for (size_t i = 0; i < count; ++i) {
        assert(obstacles[i].x_mm == 2400 - uv[i][0] && obstacles[i].y_mm == 2400 - uv[i][1]);
        assert(obstacles[i].radius_mm == 37);
    }
    assert(key2_field_scan(now, cancel) && !key1_marker && !key1_window && scan_payload_logged &&
           logged_error == KEY2_RADAR_OK);
    /* Vectors on either map axis retain their direction and length. */
    radar.count = 3;
    radar.obstacles[0] = (Key2RadarObstacle){.x_mm=114,.y_mm=2243};
    radar.obstacles[1] = (Key2RadarObstacle){.x_mm=1114,.y_mm=2243};
    radar.obstacles[2] = (Key2RadarObstacle){.x_mm=114,.y_mm=1243};
    assert(key1_field_scan(now, cancel, obstacles, 25, &count) && count == 3);
    assert(obstacles[0].x_mm == 2330 && obstacles[0].y_mm == 2030);
    assert(obstacles[1].x_mm == 1330 && obstacles[1].y_mm == 2030);
    assert(obstacles[2].x_mm == 2330 && obstacles[2].y_mm == 1030);
    radar = (Key2RadarResult){.zone = 1, .pose_x_mm = 114, .pose_y_mm = 2243,
                              .stop_confirmed = true, .count = 1, .laps = 14,
                              .scan_sequence = 13, .obstacles = {{.x_mm = 616, .y_mm = 892}}};
    assert(key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(count == 1 && step == 4 && key1_marker && final.final_position == 620);
    assert(obstacles[0].x_mm == 1828 && obstacles[0].y_mm == 679 && obstacles[0].radius_mm == 37);
    /* A legitimate raw return can be outside the field once re-anchored. */
    radar.obstacles[0].y_mm = 180;
    assert(key1_field_scan(now, cancel, obstacles, 25, &count) && count == 1);
    assert(obstacles[0].x_mm == 1828 && obstacles[0].y_mm == -33);
    /* The same physical return after the node itself is calibrated. */
    radar.pose_x_mm = 70;
    radar.pose_y_mm = 2030;
    radar.obstacles[0].x_mm = 572;
    radar.obstacles[0].y_mm = 679;
    assert(key1_field_scan(now, cancel, obstacles, 25, &count) && count == 1);
    assert(obstacles[0].x_mm == 1828 && obstacles[0].y_mm == 679);
    radar.pose_x_mm = 114;
    radar.obstacles[0].x_mm = 44;
    radar.obstacles[0].y_mm = 2235;
    assert(key1_field_scan(now, cancel, obstacles, 25, &count) && count == 1);
    assert(obstacles[0].x_mm == 2400 && obstacles[0].y_mm == 2235);
    radar.obstacles[0].x_mm = 28;
    assert(key1_field_scan(now, cancel, obstacles, 25, &count) && count == 1);
    assert(obstacles[0].x_mm == 2416 && obstacles[0].y_mm == 2235 && obstacles[0].radius_mm == 37);
    radar.zone = 2;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count) && !count && logged_error == KEY2_RADAR_POSE);
    radar.zone = 1;
    radar.pose_x_mm = -1;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count) && !count && logged_error == KEY2_RADAR_POSE);
    radar.pose_x_mm = 70;
    radar.pose_y_mm = 2400;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count) && !count && logged_error == KEY2_RADAR_POSE);
    radar.pose_y_mm = 2030;

    final_position = INT32_MIN;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(count == 0 && final.outcome == KEY2_LOG_RETRACT_ERROR);
    final_position = 628;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(count == 0 && final.servo_failure == SERVO_POSITION_MISMATCH);
    final_position = 627;
    assert(key1_field_scan(now, cancel, obstacles, 25, &count));
    final_position = 586;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(count == 0 && final.servo_failure == SERVO_POSITION_MISMATCH);
    final_position = 587;
    assert(key1_field_scan(now, cancel, obstacles, 25, &count));

    radar.obstacles[0].x_mm = -1;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(step == 4 && count == 0 && logged_error == KEY2_RADAR_BAD_RESULT);
    radar.count = 0;
    assert(key1_field_scan(now, cancel, obstacles, 25, &count) && count == 0);
    radar_error = KEY2_RADAR_SCAN_TIMEOUT;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(count == 0 && step == 4 && final.outcome == KEY2_LOG_RADAR_ERROR);
    radar_error = KEY2_RADAR_OK;
    retract_ok = false;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(count == 0 && final.outcome == KEY2_LOG_RETRACT_ERROR && final.servo_failure == SERVO_EVENT_TIMEOUT);
    retract_ok = true;
    radar.stop_confirmed = false;
    radar_error = KEY2_RADAR_STOP_FAILED;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count));
    assert(step == 3 && count == 0 && final.outcome == KEY2_LOG_RADAR_ERROR);
    radar.stop_confirmed = true;
    radar_error = KEY2_RADAR_OK;
    log_ok = false;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count) && count == 0);
    log_ok = true;
    assert(key2_field_scan(now, cancel) && !key1_marker && !key1_window);
    idle_error = KEY2_RADAR_STOP_FAILED;
    assert(!key2_field_scan(now, cancel) && !scan_logged && step == 1);
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count) && count == 0);
    assert(!scan_logged && step == 1 && final.outcome == KEY2_LOG_RADAR_ERROR);
    idle_error = KEY2_RADAR_OK;
    settle_failure = SERVO_NOT_SETTLED;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count) && count == 0 && !scan_logged);
    assert(!key2_field_scan(now, cancel) && !scan_logged && final.outcome == KEY2_LOG_SERVO_ERROR);
    settle_failure = SERVO_CANCELLED;
    assert(!key2_field_scan(now, cancel) && !scan_logged && final.outcome == KEY2_LOG_CANCELLED);
    cancelled = true;
    assert(!key1_field_scan(now, cancel, obstacles, 25, &count) && count == 0);
    return 0;
}
