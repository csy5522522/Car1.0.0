/* Full KEY1 flow on a moving virtual chassis, with modeled UART registers,
 * real scanner/parser and field sequencer, and the servo/radar bus fixtures. */
#define main legacy_drive_tests
#define trial_log_event legacy_log_event
#include "test_to_center.c"
#undef trial_log_event
#undef main

#define main field_scan_tests
#define cancelled field_cancelled
#include "test_key1_field_scan.c"
#undef cancelled
#undef main

#define main qr_uart_tests
#define tick qr_test_tick
#include "test_qr_alignment.c"
#undef tick
#undef main
#include "../route_planner.h"

enum FieldCase { VALID, BAD_CODES, VALID_AT_SEARCH, FAILED_RETRACTION,
                 BAD_FINAL_POSITION, BLOCKED_CROSS, RADAR_STILL_RUNNING, EXTENSION_UNSTABLE,
                 IMU_STALE_AT_KEY, MOVING_AT_KEY, ZERO_REJECTED, IMU_STALE_AFTER_ZERO,
                 ZERO_YAW_WRONG, ZERO_XY_WRONG, CANCEL_AFTER_ZERO, BLOCKED_PEEL,
                 PEEL_OUTSIDE_EDGE, PEEL_ROTATED_AT_EDGE, PEEL_SENSOR_NOISE, SLOT10_SCAN,
                 PEEL_FORWARD_DRIFT, PEEL_BACKWARD_DRIFT, PEEL_CROSS_TRACK, PEEL_OVERSHOOT,
                 PEEL_MOVING_YAW, PEEL_LOST_FEEDBACK, PEEL_SHIFT_AFTER_STOP,
                 PEEL_STRONG_CLOCKWISE, PEEL_STRONG_COUNTERCLOCKWISE,
                 SLOT27_STOP, SLOT30_EVENING_STOP, PEEL_SHORT_LIMIT, PEEL_LONG_LIMIT, PEEL_TOO_SHORT,
                 PEEL_TOO_LONG, PEEL_ROW_OUTSIDE, PEEL_HEADING_OUTSIDE,
                 SLOT29_SCAN_NO_QR, SLOT29_SCAN_VALID_QR, OUTSIDE_SCAN_BLOCKS_PEEL,
                 SLOT31_SCAN, SLOT24_EVENING_SCAN };
static enum FieldCase mode;
/* Map u/v in mm, heading in degrees relative to KEY1 zero. The boundary
 * points vary one axis by exactly one odometer/heading count. */
static const struct ParkedSample {
    enum FieldCase test;
    double u, v, heading;
    bool accepted;
} parked_cases[] = {
    {SLOT27_STOP,          157.9, 159.8, -0.38, true},
    {SLOT30_EVENING_STOP,  158.3, 157.7,  0.13, true},
    {PEEL_SHORT_LIMIT,     156.0, 163.0,  0.50, true},
    {PEEL_LONG_LIMIT,      164.0, 157.0, -0.50, true},
    {PEEL_TOO_SHORT,       155.9, 160.0,  0.00, false},
    {PEEL_TOO_LONG,        164.1, 160.0,  0.00, false},
    {PEEL_ROW_OUTSIDE,     160.0, 163.1,  0.00, false},
    {PEEL_HEADING_OUTSIDE, 160.0, 160.0, -0.51, false},
};
static const struct ParkedSample *parked_sample;
static bool parked_pose_applied;
static TrialPoint requested[64];
/* Expected commands are independent of the planner's waypoint definitions. */
static const TrialPoint departure[] = {{2240,2240}, {2075,2240}, {2075,1200}};
static unsigned alignments, center_points, accepted_codes, searches, exhausted;
static unsigned imu_polls, stopped_before_zero, zero_requests, imu_polls_after_zero, zero_pose_samples;
static bool zero_applied;
static bool corrected_translation, corrected_heading;
static unsigned guard_contexts, guard_poses;
static unsigned radar_trim_events;
static uint16_t guard_reason, previous_event;
static int32_t sample_forward, sample_left, sample_heading, sample_vx, sample_vy, sample_w;
static int32_t cross_track_tenths;
static int32_t moving_yaw_cdeg;
static unsigned armed_speed_tenths, max_straight_speed_tenths;
/* Observed end-pose ratios supply stress levels, not a fitted wheel model. */
static double forward_per_right_mm, yaw_per_right_mm;
static bool same(TrialPoint a, TrialPoint b) { return a.x == b.x && a.y == b.y; }

/* Add the observed coupling to the actual motion. Feedback still comes back
 * through the base protocol, in the frame established by the KEY1 reset. */
static uint32_t field_tick(void)
{
    if (starts != 1 || !enabled || !yaw_per_right_mm || ticks + 1 >= lease_end) return tick();
    const double commanded_x = velocity_x, commanded_w = yaw_rate;
    const double old_x = position_x, old_y = position_y;
    const double right_speed = -velocity_y;
    velocity_x += forward_per_right_mm * right_speed;
    yaw_rate += yaw_per_right_mm * right_speed;
    const uint32_t now = tick();
    velocity_x = commanded_x;
    yaw_rate = commanded_w;
    const double h = initial_yaw * degrees_to_radians, turn = (yaw - initial_yaw) * degrees_to_radians;
    const double left = -sin(h) * (position_x - initial_x) + cos(h) * (position_y - initial_y);
    assert(-sin(h) * (position_x - old_x) + cos(h) * (position_y - old_y) <= 0.00012);
    const double projected_half_width = 130.0 * cos(turn) + 140.0 * fabs(sin(turn));
    assert(130.0 - left >= projected_half_width - 0.001);
    return now;
}

static bool field_stop(void)
{
    return (mode == CANCEL_AFTER_ZERO && zero_applied) || cancelled();
}

static bool field_request(uint8_t command, const uint8_t *data, uint8_t length,
                          uint16_t expected, bool interruptible)
{
    if (interruptible && field_stop()) return false;
    if (command == 0x49) {
        if (zero_applied) {
            ++imu_polls_after_zero;
            if (mode == IMU_STALE_AFTER_ZERO) scenario = STALE_IMU;
        } else {
            ++imu_polls;
        }
        return request(command, data, length, expected, interruptible);
    }
    if (command == 0x11) {
        assert(!data && !length && expected == 2 && interruptible);
        assert(!key1_marker && !enabled && !vm_enabled && !velocity_frames);
        assert(imu_polls >= 2 && stopped_before_zero);
        assert(++zero_requests == 1);
        if (mode == ZERO_REJECTED) return false;
        memset(response, 0, sizeof response);
        zero_applied = true;
        return true;
    }
    if (command == 0x3B) {
        if (!request(command, data, length, expected, interruptible)) return false;
        if (!zero_applied) {
            if (mode == MOVING_AT_KEY) put32(response + 14, 250);
            ++stopped_before_zero;
            return true;
        }
        /* Reset the reported odometry frame. The car's physical pose is unchanged. */
        const double h = initial_yaw * degrees_to_radians;
        const double dx = position_x - initial_x, dy = position_y - initial_y;
        put32(response + 26, (uint32_t)lround((cos(h)*dx + sin(h)*dy) * 10));
        put32(response + 30, (uint32_t)lround((-sin(h)*dx + cos(h)*dy) * 10));
        put32(response + 34, (uint32_t)lround((yaw - initial_yaw) * 100));
        if (enabled && starts == 1 && mode == PEEL_OUTSIDE_EDGE) put32(response + 30, 70);
        if (enabled && starts == 1 && mode == PEEL_ROTATED_AT_EDGE) put32(response + 34, 300);
        if (enabled && starts == 1 && mode == PEEL_SENSOR_NOISE && !velocity_frames) {
            put32(response + 30, 1); /* 0.1 mm toward the boundary, one heading count. */
            put32(response + 34, 1);
        }
        if (enabled && starts == 1 && velocity_frames >= 2) {
            if (mode == PEEL_LOST_FEEDBACK) {
                memset(response, 0x55, sizeof response);
                return false;
            }
            if ((mode == PEEL_CROSS_TRACK && velocity_frames == 2) || mode == PEEL_OVERSHOOT) {
                put32(response + 26, mode == PEEL_CROSS_TRACK ? cross_track_tenths : 13);
                put32(response + 30, (uint32_t)(mode == PEEL_OVERSHOOT ? -395 : -180));
                put32(response + 34, (uint32_t)-43);
            }
            if (mode == PEEL_MOVING_YAW && velocity_frames == 2) {
                put32(response + 26, 42); /* Field log slot 31: u=142.2, v=164.2 mm. */
                put32(response + 30, (uint32_t)-122);
                put32(response + 34, (uint32_t)moving_yaw_cdeg);
            }
        }
        if (enabled && starts == 1 && yaw_per_right_mm) {
            put32(response + 14, (uint32_t)lround((velocity_x - forward_per_right_mm * velocity_y) * 10));
            put32(response + 22, (uint32_t)lround((yaw_rate - yaw_per_right_mm * velocity_y) * 100));
        }
        if (!enabled && stops == 1 && mode == PEEL_SHIFT_AFTER_STOP) {
            put32(response + 26, 63);
            put32(response + 34, (uint32_t)-21);
        }
        sample_forward = (int32_t)get32(response + 26);
        sample_left = (int32_t)get32(response + 30);
        sample_heading = (int32_t)get32(response + 34);
        sample_vx = (int32_t)get32(response + 14);
        sample_vy = (int32_t)get32(response + 18);
        sample_w = (int32_t)get32(response + 22);
        if (mode == ZERO_YAW_WRONG) put32(response + 34, 9000);
        if (mode == ZERO_XY_WRONG) put32(response + 26, 1000);
        if (!key1_marker) ++zero_pose_samples;
        return true;
    }
    if (command == 0x0f) {
        assert(length == 9 && expected == 2 && data[0] == 1);
        assert(step == 4 && final.outcome == KEY2_LOG_SUCCESS && key1_marker);
        assert(!enabled && !vm_enabled && settled_count == starts);
        TrialPoint last = starts ? requested[starts - 1] : KEY1_START_POINT;
        unsigned speed = key1_boundary_leg(last, requested[starts]) ? TRIAL_DEPART_SPEED : TRIAL_SPEED;
        armed_speed_tenths = get32(data + 1);
        assert(armed_speed_tenths == speed * 10u);
        starts++;
        enabled = vm_enabled = true;
        return true;
    }
    if (command == 0x10) {
        assert(length == 16 && expected == 2 && enabled && vm_enabled);
        velocity_x = (int32_t)get32(data) * .1;
        velocity_y = (int32_t)get32(data + 4) * .1;
        yaw_rate = (int32_t)get32(data + 8) * .01;
        if (starts == 1) {
            double h = (yaw - initial_yaw) * degrees_to_radians;
            double left_speed = sin(h) * velocity_x + cos(h) * velocity_y;
            assert(left_speed <= 0.12); /* rounded command axes */
            assert(-left_speed <= 50.08);
            if (velocity_x == 0 && yaw_rate == 0 && velocity_y < 0) {
                unsigned right_tenths = -(int32_t)get32(data + 4);
                if (right_tenths > max_straight_speed_tenths) max_straight_speed_tenths = right_tenths;
            }
            if (!velocity_frames) {
                assert(velocity_x == 0 && velocity_y < 0);
                if (!sample_heading) assert(yaw_rate == 0);
            }
            /* A leased command alone can only reduce the sampled absolute
             * yaw, even when no further status or velocity frame arrives. */
            const int32_t w = (int32_t)get32(data + 8);
            if (w != 0) {
                assert((w < 0 && sample_heading > 0) || (w > 0 && sample_heading < 0));
                assert(abs(w) * (int32_t)get32(data + 12) <= abs(sample_heading) * 1000);
            }
            if (forward_per_right_mm * velocity_x < 0 && fabs(velocity_x) > 1.0) corrected_translation = true;
            if (yaw_per_right_mm * yaw_rate < 0 && fabs(yaw_rate) > 0.1) corrected_heading = true;
        }
        const double x_tenths = (int32_t)get32(data), y_tenths = (int32_t)get32(data + 4);
        assert(x_tenths*x_tenths + y_tenths*y_tenths <= (double)armed_speed_tenths * armed_speed_tenths);
        assert(get32(data + 12) == 150);
        lease_end = ticks + 150;
        velocity_frames++;
        return true;
    }
    if (command == 0x06 && (mode == PEEL_OUTSIDE_EDGE || mode == PEEL_ROTATED_AT_EDGE ||
                            (mode == PEEL_CROSS_TRACK && cross_track_tenths > 100) ||
                            mode == PEEL_OVERSHOOT ||
                            (mode == PEEL_MOVING_YAW && abs(moving_yaw_cdeg) > 150))) {
        /* The next status sample will be at the stopped physical pose,
         * distinct from the injected feedback that caused the stop. */
        assert(guard_contexts == 1 && guard_poses == 1 && previous_event == LOG_GUARD_POSE);
    }
    if (command == 0x06 && starts == 1 && parked_sample) {
        /* The physical chassis shifts while stopping. All subsequent legs
         * must run against this pose rather than the old simulated position. */
        const double h = initial_yaw * degrees_to_radians;
        const double forward = parked_sample->v - 160.0, left = 130.0 - parked_sample->u;
        position_x = initial_x + cos(h)*forward - sin(h)*left;
        position_y = initial_y + sin(h)*forward + cos(h)*left;
        yaw = initial_yaw + parked_sample->heading;
        parked_pose_applied = true;
    }
    return request(command, data, length, expected, interruptible);
}

void trial_log_event(uint16_t event, uint16_t detail, uint32_t a, uint32_t b)
{
    if (event == LOG_RADAR_MAP_TRIM) {
        assert(previous_event == LOG_RADAR_START && (int16_t)detail == 0 && a == 70 && b == 370);
        ++radar_trim_events;
    }
    if (event == LOG_RADAR_RESULT) assert(radar_trim_events == 1);
    if (event == LOG_GUARD_CONTEXT) {
        ++guard_contexts;
        guard_reason = detail & 255u;
        assert((detail >> 8) == starts);
        assert(guard_reason == GUARD_STOP_POSE ? !enabled && stops == 1 : enabled);
        assert((int16_t)a == sample_vx && (int16_t)(a >> 16) == sample_vy && (int32_t)b == sample_w);
    }
    if (event == LOG_GUARD_POSE) {
        ++guard_poses;
        assert(previous_event == LOG_GUARD_CONTEXT && guard_contexts == guard_poses);
        assert((int16_t)detail == sample_heading);
        assert((int32_t)a == 1300 - sample_left && (int32_t)b == 1600 + sample_forward);
    }
    previous_event = event;
    if (event == LOG_RADAR_START) assert(zero_applied && imu_polls_after_zero >= 2 && zero_pose_samples);
    if (event == LOG_STOP_CHECK && detail == STOP_SETTLED) ++settled_count;
    if (event == LOG_STOP_POSE_ERROR && starts == 1 && parked_sample) {
        assert(parked_pose_applied);
        assert((int16_t)detail == lround(parked_sample->heading * 100));
        assert((int32_t)a == lround((160.0 - parked_sample->u) * 10));
        assert((int32_t)b == lround((160.0 - parked_sample->v) * 10));
    }
    if (event == LOG_LEG_START) {
        assert(detail == starts + 1 && starts < sizeof requested / sizeof *requested);
        requested[starts] = (TrialPoint){(int16_t)a,(int16_t)b};
        if (starts < sizeof departure / sizeof *departure) {
            assert(same(requested[starts], departure[starts]));
        }
        if (same(requested[starts], KEY1_CENTER_POINT))
            assert(alignments == 1 && accepted_codes == 1);
    }
    if (event == LOG_SPEED_FRAME && detail) {
        int vx = (int16_t)a, vy = (int16_t)(a >> 16);
        if (starts == 1 && velocity_frames == 1) {
            assert(vy < 0 && vx == 0);
            if (!sample_heading) assert((int32_t)b == 0);
        }
        if (starts == 3) assert(vx > 0 && abs(vy) < vx / 10);
        if (starts == 2 || (mode == VALID && starts == 4)) assert(vy < 0 && abs(vx) < -vy / 10);
    }
    if (event == LOG_LEG_DONE) {
        assert(!enabled && !vm_enabled && settled_count == starts && starts == ++arrived);
        const TrialPoint target = requested[arrived - 1];
        assert(hypot((int)a - target.x, (int)b - target.y) <= 8.5);
        double h = initial_yaw * degrees_to_radians;
        double dx = position_x - initial_x, dy = position_y - initial_y;
        double forward = cos(h)*dx + sin(h)*dy, left = -sin(h)*dx + cos(h)*dy;
        assert(hypot(forward - (2240 - target.y), left - (target.x - 2270)) <= 8.1);
        if (arrived == 1) {
            double right_tolerance = parked_sample ? 4.001 : 2.06;
            double row_tolerance = parked_sample ? 3.001 : 2.06;
            assert(fabs(-left - 30.0) <= right_tolerance && fabs(forward) <= row_tolerance);
            assert(fabs(yaw - initial_yaw) <= 0.505);
            if (yaw_per_right_mm) {
                assert(corrected_translation && corrected_heading);
                printf("Modeled peel (%+.3f deg/mm): right %.2f mm, forward %.2f mm, yaw %.2f deg\n",
                       yaw_per_right_mm, -left, forward, yaw - initial_yaw);
            }
        }
        if (arrived >= 3 && !accepted_codes) {
            bool valid = mode == VALID || mode == BLOCKED_CROSS || mode == SLOT10_SCAN || mode == SLOT29_SCAN_VALID_QR ||
                         mode == SLOT31_SCAN || mode == SLOT24_EVENING_SCAN ||
                         mode == PEEL_SENSOR_NOISE || mode == PEEL_CROSS_TRACK || mode == PEEL_MOVING_YAW ||
                         parked_sample || yaw_per_right_mm ||
                         (mode == VALID_AT_SEARCH && target.y == 1100);
            send_bytes(valid ? "156+123+516+231\r" : "156+122+516+231\r");
        }
    }
    if (event == LOG_QR) {
        assert(!enabled && !vm_enabled);
        if (detail == 0) {
            assert(a == (156u | 123u << 16) && b == (516u | 231u << 16));
            ++accepted_codes;
        } else if (detail == 1) {
            assert(a == 2075 && b == (searches == 0 ? 1100u : 1300u));
            ++searches;
        } else if (detail == 2) ++exhausted;
        else assert(0);
    }
    if (event == LOG_CENTERLINE) {
        assert(accepted_codes == 1 && !enabled && abs((int)b - 1200) <= TRIAL_POINT_TOLERANCE);
        ++alignments;
    }
    if (event == LOG_CENTER_PLAN) {
        /* In slot 31 the goal footprint contains an actual recorded return. */
        assert(detail == (mode != SLOT31_SCAN) && alignments == 1 && b == radar.count);
        center_points = a;
    }
    if (event == LOG_LEG_BLOCKED) failure = a;
}

static bool field_run(enum FieldCase test)
{
    mode = test;
    parked_sample = NULL;
    for (size_t i = 0; i < sizeof parked_cases / sizeof *parked_cases; ++i) {
        if (test == parked_cases[i].test) parked_sample = &parked_cases[i];
    }
    parked_pose_applied = false;
    armed_speed_tenths = max_straight_speed_tenths = 0;
    forward_per_right_mm = yaw_per_right_mm = 0;
    if (test == PEEL_FORWARD_DRIFT || test == PEEL_BACKWARD_DRIFT) {
        const int sign = test == PEEL_FORWARD_DRIFT ? 1 : -1;
        forward_per_right_mm = sign * (8.4 / 20.7);
        yaw_per_right_mm = -sign * (1.19 / 20.7);
    } else if (test == PEEL_STRONG_CLOCKWISE || test == PEEL_STRONG_COUNTERCLOCKWISE) {
        const int sign = test == PEEL_STRONG_CLOCKWISE ? 1 : -1;
        forward_per_right_mm = sign * (1.9 / 6.1);
        yaw_per_right_mm = -sign * (1.48 / 6.1);
    }
    qr_close_window();
    scenario = test == IMU_STALE_AT_KEY ? STALE_IMU : NOMINAL;
    imu_polls = stopped_before_zero = zero_requests = imu_polls_after_zero = zero_pose_samples = 0;
    zero_applied = key1_marker = scan_logged = false;
    corrected_translation = corrected_heading = false;
    guard_contexts = guard_poses = guard_reason = previous_event = 0;
    radar_trim_events = 0;
    failure = LEG_OK;
    starts = stops = ticks = lease_end = arrived = velocity_frames = settled_count = 0;
    stop_tick = parked_samples = 0;
    position_x = initial_x;
    position_y = initial_y;
    yaw = initial_yaw;
    velocity_x = velocity_y = yaw_rate = 0;
    enabled = vm_enabled = false;
    alignments = center_points = accepted_codes = searches = exhausted = 0;
    log_ok = true;
    retract_ok = test != FAILED_RETRACTION;
    final_position = test == BAD_FINAL_POSITION ? 628 : 620;
    radar_error = KEY2_RADAR_OK;
    idle_error = test == RADAR_STILL_RUNNING ? KEY2_RADAR_STOP_FAILED : KEY2_RADAR_OK;
    settle_failure = test == EXTENSION_UNSTABLE ? SERVO_NOT_SETTLED : SERVO_OK;
    radar = (Key2RadarResult){.stop_confirmed=true,.laps=14,.count=1,.scan_sequence=13,
                             .zone=1,.pose_x_mm=70,.pose_y_mm=2030,.heading_q6=12602,
                             .obstacles={{.x_mm=76,.y_mm=1650}}};
    if (test == BLOCKED_CROSS) {
        radar.obstacles[0].x_mm = 700; /* corrected planner position (1700,1200) */
        radar.obstacles[0].y_mm = 1200;
    }
    if (test == BLOCKED_PEEL) {
        /* Clear of the starting footprint, within the swept rightward edge. */
        radar.obstacles[0].x_mm = 328; /* corrected planner position (2072,2240) */
        radar.obstacles[0].y_mm = 2240;
    }
    if (test == SLOT29_SCAN_VALID_QR || test == SLOT29_SCAN_NO_QR) radar = slot29_radar;
    if (test == OUTSIDE_SCAN_BLOCKS_PEEL) {
        /* The return is 16 mm outside the wall; its 37 mm disk still
         * intersects the chassis at the start and must block departure. */
        radar.pose_x_mm = 114;
        radar.obstacles[0].x_mm = 28;
        radar.obstacles[0].y_mm = 2235;
    }
    if (test == SLOT10_SCAN || test == SLOT31_SCAN || test == SLOT24_EVENING_SCAN) {
        /* Each saved raw scan used the original on-node pose. */
        const TrialPoint slot10[] = {{616,892},{1508,788},{753,1749},{2011,927},
                                     {1859,1076},{1830,1192},{1768,1362},{1635,1558}};
        const TrialPoint slot31[] = {{1133,1262},{1851,730},{1708,1012},{1781,887},
                                     {1669,1116},{1605,1218},{1998,534}};
        /* key1-readback-20261129-181332.json, slot 24 in the new batch. */
        const TrialPoint slot24[] = {{1234,594},{1306,310}};
        const TrialPoint *raw = slot10;
        radar.count = sizeof slot10 / sizeof slot10[0];
        if (test == SLOT31_SCAN) {
            raw = slot31;
            radar.count = sizeof slot31 / sizeof slot31[0];
        } else if (test == SLOT24_EVENING_SCAN) {
            raw = slot24;
            radar.count = sizeof slot24 / sizeof slot24[0];
        }
        radar.pose_x_mm = 114;
        radar.pose_y_mm = 2243;
        for (size_t i = 0; i < radar.count; ++i) {
            radar.obstacles[i].x_mm = raw[i].x;
            radar.obstacles[i].y_mm = raw[i].y;
        }
    }
    TrialControl ctrl = {field_tick, field_stop, field_request, response};
    bool result = auto_trial_run(&ctrl, false);
    assert(starts == stops && !enabled && !vm_enabled);
    qr_close_window();
    return result;
}

int main(void)
{
    assert(TRIAL_KEY1_FIELD);
    assert(same(KEY1_START_POINT, (TrialPoint){2270,2240}));
    assert(field_run(VALID) && starts == 4 && center_points == 1 && !searches);
    assert(max_straight_speed_tenths == 500);
    for (size_t i = 0; i < sizeof parked_cases / sizeof *parked_cases; ++i) {
        const bool ok = field_run(parked_cases[i].test);
        assert(parked_pose_applied && ok == parked_cases[i].accepted);
        if (ok) {
            assert(!guard_poses && arrived == 4 && starts == 4 && accepted_codes == 1 && center_points == 1);
        } else {
            assert(guard_poses == 1 && guard_reason == GUARD_STOP_POSE && failure == LEG_END_POSE);
            assert(!arrived && starts == 1 && stops == 1 && !accepted_codes);
        }
    }
    assert(field_run(SLOT10_SCAN) && starts == 4 && center_points == 1 && !searches);
    assert(field_run(SLOT24_EVENING_SCAN) && starts == 4 && center_points == 1 && !searches);
    assert(!field_run(SLOT31_SCAN) && arrived == 3 && accepted_codes == 1 && !center_points && !searches);
    assert(!field_run(SLOT29_SCAN_NO_QR) && arrived == 5 && searches == 2 && exhausted == 1);
    assert(!accepted_codes && !center_points && requested[3].y == 1100 && requested[4].y == 1300);
    assert(field_run(SLOT29_SCAN_VALID_QR) && arrived == 4 && accepted_codes == 1 && center_points == 1);
    assert(field_run(PEEL_FORWARD_DRIFT) && starts == 4 && center_points == 1 && !guard_poses);
    assert(field_run(PEEL_BACKWARD_DRIFT) && starts == 4 && center_points == 1 && !guard_poses);
    assert(field_run(PEEL_STRONG_CLOCKWISE) && starts == 4 && center_points == 1 && !guard_poses);
    assert(field_run(PEEL_STRONG_COUNTERCLOCKWISE) && starts == 4 && center_points == 1 && !guard_poses);
    assert(!field_run(BLOCKED_PEEL) && key1_marker && final.outcome == KEY2_LOG_SUCCESS && !starts && !velocity_frames);
    assert(!field_run(OUTSIDE_SCAN_BLOCKS_PEEL) && scan_payload_logged && final.outcome == KEY2_LOG_SUCCESS &&
           logged_error == KEY2_RADAR_OK && !starts && !velocity_frames);
    assert(!field_run(PEEL_OUTSIDE_EDGE) && starts == 1 && !arrived && !velocity_frames);
    assert(guard_reason == GUARD_PEEL_WALL);
    assert(!field_run(PEEL_ROTATED_AT_EDGE) && starts == 1 && !arrived && !velocity_frames);
    assert(guard_reason == GUARD_PEEL_WALL);
    assert(field_run(PEEL_SENSOR_NOISE) && starts == 4 && center_points == 1 && !searches);
    cross_track_tenths = 82; /* Field log: +8.2 mm used to trip the guard. */
    assert(field_run(PEEL_CROSS_TRACK) && !guard_poses && arrived == 4);
    cross_track_tenths = 100;
    assert(field_run(PEEL_CROSS_TRACK) && !guard_poses && arrived == 4);
    cross_track_tenths = 101;
    assert(!field_run(PEEL_CROSS_TRACK) && guard_reason == GUARD_PEEL_CROSS && stops == 1 && !arrived);
    assert(!field_run(PEEL_OVERSHOOT) && guard_reason == GUARD_PEEL_OVERSHOOT && stops == 1 && !arrived);
    moving_yaw_cdeg = -105;
    assert(field_run(PEEL_MOVING_YAW) && !guard_poses && arrived == 4);
    moving_yaw_cdeg = 150;
    assert(field_run(PEEL_MOVING_YAW) && !guard_poses && arrived == 4);
    moving_yaw_cdeg = -151;
    assert(!field_run(PEEL_MOVING_YAW) && guard_reason == GUARD_YAW && stops == 1 && !arrived);
    assert(!field_run(PEEL_LOST_FEEDBACK) && !guard_poses && !guard_contexts && stops == 1 && !arrived);
    assert(failure == LEG_FEEDBACK);
    assert(!field_run(PEEL_SHIFT_AFTER_STOP) && guard_reason == GUARD_STOP_POSE && stops == 1 && !arrived);
    assert(!field_run(IMU_STALE_AT_KEY) && !zero_requests && !key1_marker && !starts);
    assert(!field_run(MOVING_AT_KEY) && !zero_requests && !key1_marker && !starts);
    assert(!field_run(ZERO_REJECTED) && zero_requests == 1 && !key1_marker && !starts);
    assert(!field_run(IMU_STALE_AFTER_ZERO) && zero_requests == 1 && !key1_marker && !starts);
    assert(!field_run(ZERO_YAW_WRONG) && zero_requests == 1 && !key1_marker && !starts);
    assert(!field_run(ZERO_XY_WRONG) && zero_requests == 1 && !key1_marker && !starts);
    assert(!field_run(CANCEL_AFTER_ZERO) && zero_requests == 1 && !key1_marker && !starts);
    assert(field_run(VALID_AT_SEARCH) && starts == 6 && searches == 1 && center_points == 1);
    assert(requested[3].y == 1100 && same(requested[4], KEY1_QR_POINT));
    assert(!field_run(BAD_CODES) && starts == 5 && searches == 2 && exhausted == 1);
    assert(!accepted_codes && !alignments && !center_points);
    assert(!field_run(FAILED_RETRACTION) && !starts && !velocity_frames);
    assert(!field_run(BAD_FINAL_POSITION) && !starts && !velocity_frames);
    assert(!field_run(RADAR_STILL_RUNNING) && !scan_logged && !starts && !velocity_frames);
    assert(!field_run(EXTENSION_UNSTABLE) && !scan_logged && !starts && !velocity_frames);
    assert(field_run(BLOCKED_CROSS) && center_points >= 3 && starts == 3 + center_points);
    puts("PASS: KEY1 reset, right-first departure and forward QR approach, guard snapshots, QR search and obstacle reroute");
    return 0;
}
