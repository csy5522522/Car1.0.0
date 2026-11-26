#include "auto_config.h"
#include "auto_log.h"
#include "auto_trial.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum Scenario { NOMINAL, STOP_KEY, REJECT_SPEED, STALE_IMU, PARKING_JITTER, DRIVE_STILL_ENABLED, STOP_DURING_SETTLE };
static enum Scenario scenario;
static uint8_t response[95];
static uint32_t ticks, lease_end, starts, stops, arrived, velocity_frames;
static uint32_t failure, imu_failure;
static uint32_t stop_tick, parked_samples, settled_count, last_stop_check;
static bool enabled;
static double position_x, position_y, yaw, velocity_x, velocity_y, yaw_rate;

static const double initial_x = 32.7;
static const double initial_y = -18.9;
static const double initial_yaw = 94.1;
static const double degrees_to_radians = 0.017453292519943295;

static uint32_t get32(const uint8_t *bytes)
{
    return bytes[0] | ((uint32_t)bytes[1] << 8) | ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

static void put32(uint8_t *bytes, uint32_t value)
{
    for (size_t i = 0; i < 4; ++i) bytes[i] = (uint8_t)(value >> (8 * i));
}

static uint32_t tick(void)
{
    ++ticks;
    if (enabled && ticks < lease_end) {
        const double heading = yaw * degrees_to_radians;
        position_x += (cos(heading) * velocity_x - sin(heading) * velocity_y) * .001;
        position_y += (sin(heading) * velocity_x + cos(heading) * velocity_y) * .001;
        yaw += yaw_rate * .001;
    }
    return ticks;
}

static bool cancelled(void)
{
    return (scenario == STOP_KEY && velocity_frames >= 6) ||
           (scenario == STOP_DURING_SETTLE && stops && ticks - stop_tick >= 20 && ticks - stop_tick < 25);
}

static bool request(uint8_t command, const uint8_t *data, uint8_t length, uint16_t expected, bool interruptible)
{
    if (interruptible && cancelled()) return false;
    memset(response, 0, sizeof response);
    switch (command) {
    case 0x01:
        assert(expected == 28);
        response[2] = 3;
        return true;
    case 0x0E:
        assert(expected == 95);
        response[18] = 1;
        put32(response + 2, 480);
        put32(response + 43, 300);
        put32(response + 59, 9925);
        put32(response + 63, 1979);
        return true;
    case 0x3C:
        assert(expected == 59);
        response[2] = 1;
        put32(response + 3, 12000);
        put32(response + 15, 12000);
        put32(response + 43, 30000);
        return true;
    case 0x49:
        assert(expected == 17);
        response[6] = 3;
        put32(response + 8, scenario == STALE_IMU ? 251 : 1);
        return true;
    case 0x3B:
        assert(expected == 54);
        response[6] = enabled ? 1 : 0;
        if (enabled && lease_end != 0 && ticks >= lease_end) response[6] |= 1u << 7;
        put32(response + 14, (uint32_t)lround(velocity_x * 10));
        put32(response + 18, (uint32_t)lround(velocity_y * 10));
        put32(response + 22, (uint32_t)lround(yaw_rate * 100));
        if (scenario == PARKING_JITTER && !enabled && stops) {
            ++parked_samples;
            put32(response + 14, parked_samples == 2 ? 13 : 6);
            put32(response + 18, (uint32_t)-4);
            put32(response + 22, (uint32_t)-18);
        }
        put32(response + 26, (uint32_t)lround(position_x * 10));
        put32(response + 30, (uint32_t)lround(position_y * 10));
        put32(response + 34, (uint32_t)lround(yaw * 100));
        return true;
    case 0x0F:
        assert(expected == 2 && length == 9 && data[0] == 1 && !enabled && starts < 3);
        assert(get32(data + 1) == (starts == 0 ? 460u : 600u));
        assert(settled_count == starts);
        ++starts;
        enabled = true;
        return true;
    case 0x10:
        assert(expected == 2 && length == 16 && enabled);
        if (scenario == REJECT_SPEED) return false;
        velocity_x = (int32_t)get32(data) * .1;
        velocity_y = (int32_t)get32(data + 4) * .1;
        yaw_rate = (int32_t)get32(data + 8) * .01;
        assert(get32(data + 12) == 150);
        lease_end = ticks + 150;
        ++velocity_frames;
        return true;
    case 0x06:
        assert(expected == 2 && !interruptible);
        ++stops;
        stop_tick = ticks;
        parked_samples = 0;
        if (scenario == PARKING_JITTER && stops == 2) {
            /* Simulate odometry shifting away from P2 just after the stop command. */
            const double heading = yaw * degrees_to_radians;
            position_x -= cos(heading) * 1.8;
            position_y -= sin(heading) * 1.8;
        }
        enabled = scenario == DRIVE_STILL_ENABLED;
        lease_end = 0;
        velocity_x = velocity_y = yaw_rate = 0;
        return true;
    default:
        assert(!"unexpected V3 command");
        return false;
    }
}

void trial_log_event(uint16_t event, uint16_t detail, uint32_t a, uint32_t b)
{
    static const TrialPoint field_targets[] = {{2075, 2075}, {2075, 1200}, {1200, 1200}};
    static const TrialPoint relative_targets[] = {{175, -155}, {1050, -155}, {1050, -1030}};
    if (event == LOG_SPEED_FRAME && detail) {
        const int16_t vx = (int16_t)a, vy = (int16_t)(a >> 16);
        if (starts == 1) assert(abs(vx - 337) <= 1 && abs(vy + 298) <= 1);
        if (starts == 2) assert(vx > 580 && abs(vy) < 10);
        if (starts == 3) assert(abs(vx) < 10 && vy < -580);
    } else if (event == LOG_LEG_START) {
        assert(detail == starts + 1 && starts < 3);
        assert((int32_t)a == field_targets[starts].x && (int32_t)b == field_targets[starts].y);
    } else if (event == LOG_LEG_DONE) {
        assert(detail == arrived + 1 && arrived < 3);
        assert(hypot((int32_t)a - field_targets[arrived].x, (int32_t)b - field_targets[arrived].y) <= 8.5);
        const double heading = initial_yaw * degrees_to_radians;
        const double dx = position_x - initial_x, dy = position_y - initial_y;
        const double forward = cos(heading) * dx + sin(heading) * dy;
        const double left = -sin(heading) * dx + cos(heading) * dy;
        assert(hypot(forward - relative_targets[arrived].x, left - relative_targets[arrived].y) <= 8.1);
        ++arrived;
    } else if (event == LOG_LEG_BLOCKED) {
        failure = a;
    } else if (event == LOG_IMU_BLOCKED) {
        imu_failure = detail;
    } else if (event == LOG_STOP_STATE && scenario == PARKING_JITTER) {
        assert(!(detail & 1) && (int32_t)a == 6 && (int32_t)b == -4);
    } else if (event == LOG_STOP_CHECK) {
        last_stop_check = detail;
        if (detail == STOP_SETTLED) ++settled_count;
        if (scenario == PARKING_JITTER && detail == STOP_SETTLED) {
            assert((int32_t)a == -18 && b >= 160 && parked_samples == 5);
        }
    }
}

static bool run(enum Scenario next)
{
    scenario = next;
    ticks = lease_end = starts = stops = arrived = velocity_frames = failure = imu_failure = 0;
    stop_tick = parked_samples = settled_count = last_stop_check = 0;
    enabled = false;
    position_x = initial_x;
    position_y = initial_y;
    yaw = initial_yaw;
    velocity_x = velocity_y = yaw_rate = 0;
    const TrialControl control = {tick, cancelled, request, response};
    return auto_trial_run(&control, true);
}

int main(void)
{
    assert(TRIAL_TO_CENTER);
    assert(run(NOMINAL) && starts == 3 && stops == 3 && arrived == 3 && !enabled);
    assert(!run(STOP_KEY) && starts == 1 && stops == 1 && arrived == 0 && failure == LEG_SW5 && !enabled);
    assert(!run(REJECT_SPEED) && starts == 1 && stops == 1 && failure == LEG_SPEED_ACK && !enabled);
    assert(!run(STALE_IMU) && starts == 0 && stops == 0 && imu_failure == IMU_WAIT_TIMEOUT && !enabled);
    assert(run(PARKING_JITTER) && starts == 3 && stops == 3 && arrived == 3 && settled_count == 3);
    assert(!run(DRIVE_STILL_ENABLED) && starts == 1 && arrived == 0 && settled_count == 0 &&
           last_stop_check == STOP_TIMEOUT && failure == LEG_STOP_UNCONFIRMED);
    assert(!run(STOP_DURING_SETTLE) && starts == 1 && arrived == 0 && settled_count == 1 && failure == LEG_SW5);
    puts("PASS: left-line start, relative waypoints, center stop, cancellation, parking checks and fault handling");
    return 0;
}
