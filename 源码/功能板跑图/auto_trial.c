#include "auto_trial.h"
#include "auto_config.h"
#include "auto_log.h"
#include "auto_radar.h"

#include <math.h>

#define MAX_ROUTE 128u
#define MAX_OBSTACLES 27u
#define MAX_GRID_AXIS 56u
#define MAX_GRID_NODES (MAX_GRID_AXIS * MAX_GRID_AXIS)
#define NO_NODE UINT16_MAX
#define FIELD_MM 2400
#define ENABLED (1u << 0)
#define LEASE_EXPIRED (1u << 7)
#define SAFETY_FAULT (1u << 8)
#define ARRAY_COUNT(array) (sizeof(array) / sizeof((array)[0]))
#define IMU_POLL_MS 100u
#define IMU_WAIT_MS 12000u
#define SPEED_LEASE_MS 150u
#define DEGREES_TO_RADIANS .01745329252f
#define CENTER_STOP_TIMEOUT_MS 1000u
#define CENTER_STOP_POLL_MS 40u
#define CENTER_STOP_SAMPLES 3u
#define CENTER_STOP_LINEAR_LIMIT 10  /* 1.0 mm/s in V3 units */
#define CENTER_STOP_YAW_LIMIT 40    /* 0.4 degrees/s in V3 units */
#define CENTER_STOP_MARGIN_MM 2.0f
#define CENTER_APPROACH_MIN_MM_S 14.0f

_Static_assert(TRIAL_SPEED * 10 <= INT16_MAX, "Trial velocity log stores signed 16-bit linear components");

typedef struct { int16_t left, bottom, right, top; } Rectangle;
typedef struct { float x, y, yaw; } Pose;
typedef struct { uint16_t flags; Pose pose; int32_t vx, vy, w; } Status;
typedef struct {
    float lateral_scale, turn_mm_per_degree, rim_speed_limit;
} WheelLimits;

static const TrialPoint waypoints[] = TRIAL_POINTS;
static const Rectangle blocked[] = TRIAL_BLOCKED;
static TrialObstacle obstacles[MAX_OBSTACLES];
static size_t obstacle_count;
static TrialPoint fitted_route[MAX_ROUTE];
static size_t route_count;

static uint16_t xs[MAX_GRID_AXIS], ys[MAX_GRID_AXIS];
static uint16_t nx, ny, goal_node;
static uint16_t heap[MAX_GRID_NODES], rank[MAX_GRID_NODES];
static uint16_t parent[MAX_GRID_NODES];
static uint32_t distance[MAX_GRID_NODES];
static uint16_t heap_size;

static int minimum(int a, int b) { return a < b ? a : b; }
static int maximum(int a, int b) { return a > b ? a : b; }
static int abs_int(int value) { return value < 0 ? -value : value; }

static bool clear_segment_with_edge(TrialPoint a, TrialPoint b, bool departing)
{
    const int edge_x = departing ? TRIAL_START_EDGE_X : TRIAL_BODY_EXTENT_X;
    const int edge_y = departing ? TRIAL_START_EDGE_Y : TRIAL_BODY_EXTENT_Y;
    if (minimum(a.x, b.x) < edge_x || minimum(a.y, b.y) < edge_y ||
        maximum(a.x, b.x) > FIELD_MM - edge_x || maximum(a.y, b.y) > FIELD_MM - edge_y) {
        return false;
    }
    const int left = minimum(a.x, b.x) - TRIAL_BODY_EXTENT_X;
    const int bottom = minimum(a.y, b.y) - TRIAL_BODY_EXTENT_Y;
    const int right = maximum(a.x, b.x) + TRIAL_BODY_EXTENT_X;
    const int top = maximum(a.y, b.y) + TRIAL_BODY_EXTENT_Y;
    for (size_t i = 0; i < ARRAY_COUNT(blocked); ++i) {
        const Rectangle r = blocked[i];
        if (right >= r.left && left <= r.right && top >= r.bottom && bottom <= r.top) {
            return false;
        }
    }
    for (size_t i = 0; i < obstacle_count; ++i) {
        const TrialObstacle item = obstacles[i];
        const int dx = maximum(0, maximum(left - item.x_mm, item.x_mm - right));
        const int dy = maximum(0, maximum(bottom - item.y_mm, item.y_mm - top));
        if (dx * dx + dy * dy <= item.radius_mm * item.radius_mm) {
            return false;
        }
    }
    return true;
}

static bool clear_segment(TrialPoint a, TrialPoint b)
{
    return clear_segment_with_edge(a, b, false);
}

static TrialPoint grid_point(uint16_t node)
{
    return (TrialPoint){(int16_t)xs[node % nx], (int16_t)ys[node / nx]};
}

static unsigned manhattan(TrialPoint a, TrialPoint b)
{
    return (unsigned)(abs_int(a.x - b.x) + abs_int(a.y - b.y));
}

static unsigned priority(uint16_t node)
{
    return distance[node] + manhattan(grid_point(node), grid_point(goal_node));
}

static void exchange(uint16_t a, uint16_t b)
{
    const uint16_t value = heap[a];
    heap[a] = heap[b];
    heap[b] = value;
    rank[heap[a]] = a;
    rank[heap[b]] = b;
}

static void enqueue(uint16_t node)
{
    if (rank[node] == NO_NODE) {
        rank[node] = heap_size;
        heap[heap_size++] = node;
    }
    uint16_t i = rank[node];
    while (i > 0) {
        const uint16_t p = (uint16_t)((i - 1u) / 2u);
        if (priority(heap[p]) <= priority(heap[i])) {
            break;
        }
        exchange(p, i);
        i = p;
    }
}

static uint16_t dequeue(void)
{
    const uint16_t result = heap[0];
    exchange(0, --heap_size);
    rank[result] = NO_NODE;
    uint16_t i = 0;
    while (2u * i + 1u < heap_size) {
        uint16_t child = (uint16_t)(2u * i + 1u);
        if (child + 1u < heap_size && priority(heap[child + 1u]) < priority(heap[child])) {
            ++child;
        }
        if (priority(heap[i]) <= priority(heap[child])) {
            break;
        }
        exchange(i, child);
        i = child;
    }
    return result;
}

static void insert_axis(uint16_t *axis, uint16_t *count, uint16_t value)
{
    uint16_t i = 0;
    while (i < *count && axis[i] < value) {
        ++i;
    }
    if (i < *count && axis[i] == value) {
        return;
    }
    for (uint16_t j = (*count)++; j > i; --j) {
        axis[j] = axis[j - 1u];
    }
    axis[i] = value;
}

static void make_grid(void)
{
    nx = ny = 0;
    for (uint16_t i = 150; i < FIELD_MM; i += 50) {
        xs[nx++] = i;
        ys[ny++] = i;
    }
    for (size_t i = 0; i < ARRAY_COUNT(waypoints); ++i) {
        insert_axis(xs, &nx, (uint16_t)waypoints[i].x);
        insert_axis(ys, &ny, (uint16_t)waypoints[i].y);
    }
}

static uint16_t node_at(TrialPoint point)
{
    uint16_t x = 0, y = 0;
    while (xs[x] != point.x) { ++x; }
    while (ys[y] != point.y) { ++y; }
    return (uint16_t)(y * nx + x);
}

static void relax(uint16_t current, uint16_t next)
{
    const TrialPoint a = grid_point(current), b = grid_point(next);
    const unsigned proposed = distance[current] + manhattan(a, b);
    if (proposed < distance[next] && clear_segment(a, b)) {
        parent[next] = current;
        distance[next] = proposed;
        enqueue(next);
    }
}

static bool add_point(TrialPoint point)
{
    if (route_count == MAX_ROUTE) {
        return false;
    }
    fitted_route[route_count++] = point;
    return true;
}

static bool detour(TrialPoint start, TrialPoint finish, const TrialControl *control)
{
    const uint16_t source = node_at(start);
    goal_node = node_at(finish);
    heap_size = 0;
    for (uint16_t i = 0; i < nx * ny; ++i) {
        distance[i] = UINT32_MAX;
        parent[i] = rank[i] = NO_NODE;
    }
    distance[source] = 0;
    enqueue(source);
    const uint32_t started = control->now();
    while (heap_size && !control->cancelled() && control->now() - started < 2500u) {
        const uint16_t node = dequeue();
        if (node == goal_node) {
            break;
        }
        if (node % nx > 0) { relax(node, node - 1u); }
        if (node % nx + 1u < nx) { relax(node, node + 1u); }
        if (node / nx > 0) { relax(node, node - nx); }
        if (node / nx + 1u < ny) { relax(node, node + nx); }
    }
    if (parent[goal_node] == NO_NODE || control->cancelled()) {
        return false;
    }

    TrialPoint reversed[MAX_ROUTE];
    size_t count = 1;
    reversed[0] = finish;
    for (uint16_t node = parent[goal_node]; node != source; node = parent[node]) {
        const TrialPoint pivot = grid_point(node);
        const TrialPoint previous = grid_point(parent[node]);
        if ((pivot.x == reversed[count - 1].x && pivot.x == previous.x) ||
            (pivot.y == reversed[count - 1].y && pivot.y == previous.y)) {
            continue;
        }
        if (count == MAX_ROUTE) {
            return false;
        }
        reversed[count++] = pivot;
    }
    while (count > 0) {
        if (!add_point(reversed[--count])) {
            return false;
        }
    }
    return true;
}

static bool plan(const TrialControl *control)
{
    route_count = 0;
    if (TRIAL_TO_CENTER) {
        for (size_t i = 1; i < ARRAY_COUNT(waypoints); ++i) {
            if (control->cancelled() || !clear_segment_with_edge(waypoints[i - 1], waypoints[i], i == 1) ||
                !add_point(waypoints[i])) {
                return false;
            }
        }
        return true;
    }
    if (TRIAL_FIRST_LEG_TEST) {
        const TrialPoint start = waypoints[0], goal = waypoints[1];
        return !control->cancelled() && clear_segment(start, goal) && add_point(goal);
    }
    const uint32_t began = control->now();
    for (size_t i = 0; i < ARRAY_COUNT(waypoints); ++i) {
        if (!clear_segment(waypoints[i], waypoints[i])) {
            return false;
        }
    }
    make_grid();
    for (size_t i = 1; i < ARRAY_COUNT(waypoints); ++i) {
        const TrialPoint a = waypoints[i - 1], b = waypoints[i];
        if (control->cancelled() || control->now() - began >= 8000u) {
            return false;
        }
        if ((a.x == b.x || a.y == b.y) && clear_segment(a, b)) {
            if (!add_point(b)) { return false; }
        } else if (!detour(a, b, control)) {
            return false;
        }
    }
    return route_count > 0;
}

static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_u32(const uint8_t *p)
{
    return read_u16(p) | ((uint32_t)read_u16(p + 2) << 16);
}

static void write_u32(uint8_t *p, uint32_t value)
{
    for (unsigned n = 0; n < 4; ++n) {
        p[n] = (uint8_t)(value >> (8u * n));
    }
}

static bool read_status(const TrialControl *control, Status *status, bool interruptible)
{
    if (!control->request(0x3B, 0, 0, 54, interruptible)) {
        return false;
    }
    const uint8_t *reply = control->reply;
    status->flags = read_u16(reply + 6);
    status->vx = (int32_t)read_u32(reply + 14);
    status->vy = (int32_t)read_u32(reply + 18);
    status->w = (int32_t)read_u32(reply + 22);
    status->pose.x = (int32_t)read_u32(reply + 26) * .1f;
    status->pose.y = (int32_t)read_u32(reply + 30) * .1f;
    status->pose.yaw = (int32_t)read_u32(reply + 34) * .01f;
    return true;
}

static bool sample(const TrialControl *control, Status *status, bool interruptible)
{
    if (!read_status(control, status, interruptible)) return false;
    if (status->flags & SAFETY_FAULT) {
        trial_log_event(LOG_BASE_STATUS, status->flags, (uint32_t)status->vx, (uint32_t)status->vy);
        return false;
    }
    return true;
}

static bool stationary(Status status)
{
    return !(status.flags & ENABLED) && status.vx == 0 && status.vy == 0 && status.w == 0;
}

static bool halt(const TrialControl *control)
{
    if (!control->request(0x06, 0, 0, 2, false)) {
        return false;
    }
    const uint32_t began = control->now();
    do {
        Status state;
        if (!sample(control, &state, false)) { return false; }
        if (stationary(state)) { return true; }
    } while (control->now() - began < 700u);
    return false;
}

static void log_stop_state(const Status *state, enum TrialStopCheck check, uint32_t elapsed)
{
    trial_log_event(LOG_STOP_STATE, state->flags, (uint32_t)state->vx, (uint32_t)state->vy);
    trial_log_event(LOG_STOP_CHECK, check, (uint32_t)state->w, elapsed);
}

static bool halt_center(const TrialControl *control, Status *state, bool *cancelled)
{
    if (!control->request(0x06, 0, 0, 2, false)) return false;
    const uint32_t began = control->now();
    unsigned consecutive = 0;
    bool have_feedback = false;
    do {
        const uint32_t cycle = control->now();
        *cancelled |= control->cancelled();
        if (!read_status(control, state, false)) {
            if (have_feedback) log_stop_state(state, STOP_QUERY_FAILED, control->now() - began);
            return false;
        }
        const uint32_t elapsed = control->now() - began;
        if (state->flags & SAFETY_FAULT) {
            log_stop_state(state, STOP_FAULT, elapsed);
            return false;
        }
        if (!have_feedback) log_stop_state(state, STOP_FIRST, elapsed);
        have_feedback = true;
        const bool settled = !(state->flags & ENABLED) &&
                             state->vx >= -CENTER_STOP_LINEAR_LIMIT && state->vx <= CENTER_STOP_LINEAR_LIMIT &&
                             state->vy >= -CENTER_STOP_LINEAR_LIMIT && state->vy <= CENTER_STOP_LINEAR_LIMIT &&
                             state->w >= -CENTER_STOP_YAW_LIMIT && state->w <= CENTER_STOP_YAW_LIMIT;
        consecutive = settled ? consecutive + 1 : 0;
        if (consecutive == CENTER_STOP_SAMPLES) {
            log_stop_state(state, STOP_SETTLED, elapsed);
            return true;
        }
        while (control->now() - cycle < CENTER_STOP_POLL_MS) {
            *cancelled |= control->cancelled();
        }
    } while (control->now() - began < CENTER_STOP_TIMEOUT_MS);
    log_stop_state(state, STOP_TIMEOUT, control->now() - began);
    return false;
}

static bool wait_for_imu(const TrialControl *control)
{
    const uint8_t *reply = control->reply;
    const uint32_t started = control->now();
    uint16_t last_phase_and_gate = UINT16_MAX, last_status = UINT16_MAX;
    unsigned consecutive_ready = 0;
    while (!control->cancelled() && control->now() - started < IMU_WAIT_MS) {
        const uint32_t polled_at = control->now();
        if (!control->request(0x49, 0, 0, 17, true)) {
            trial_log_event(LOG_IMU_BLOCKED, control->cancelled() ? IMU_STOP_KEY : IMU_QUERY_FAILED,
                            control->now() - started, 0);
            return false;
        }
        const uint8_t phase = reply[2], blocked = reply[5];
        const uint16_t status = read_u16(reply + 6);
        const uint32_t age = read_u32(reply + 8);
        const uint16_t phase_and_gate = (uint16_t)(phase | ((uint16_t)blocked << 8));
        if (phase_and_gate != last_phase_and_gate || status != last_status) {
            trial_log_event(LOG_IMU_STATUS, phase_and_gate, status, age);
            last_phase_and_gate = phase_and_gate;
            last_status = status;
        }
        const bool ready = (phase == 0 || phase == 5 || phase == 10) && blocked == 0 &&
                           (status & 3u) == 3u && !(status & 0x0180u) && age <= 250u;
        if (ready) {
            if (++consecutive_ready == 2u) {
                trial_log_event(LOG_IMU_READY, phase, status, age);
                return true;
            }
        } else {
            consecutive_ready = 0;
        }
        while (!control->cancelled() && control->now() - polled_at < IMU_POLL_MS) { }
    }
    trial_log_event(LOG_IMU_BLOCKED, control->cancelled() ? IMU_STOP_KEY : IMU_WAIT_TIMEOUT,
                    control->now() - started, 0);
    return false;
}

static bool prepare_base(const TrialControl *control, Pose *origin, WheelLimits *wheels)
{
    const uint8_t *reply = control->reply;
    Status status = {0};
    enum TrialBaseFailure reason;
    uint32_t detail = 0;
    if (!control->request(0x01, 0, 0, 28, true)) {
        reason = BASE_DEVICE_QUERY;
    } else if (reply[2] != 3) {
        reason = BASE_PROTO;
        detail = reply[2];
    } else if (!control->request(0x0E, 0, 0, 95, true)) {
        reason = BASE_LAYOUT_QUERY;
    } else if (reply[18] != 1) {
        reason = BASE_LAYOUT;
        detail = reply[18];
    } else {
        trial_log_event(LOG_WHEEL_MAP, 0, read_u32(reply + 19), read_u32(reply + 23));
        trial_log_event(LOG_WHEEL_MAP, 1, read_u32(reply + 27), read_u32(reply + 31));
        const float radius = read_u32(reply + 2) * .1f;
        wheels->lateral_scale = read_u32(reply + 59) * .0001f;
        wheels->turn_mm_per_degree = read_u32(reply + 63) * .1f * DEGREES_TO_RADIANS;
        const uint32_t lease_limit = read_u32(reply + 43);
        if (!control->request(0x3C, 0, 0, 59, true)) {
            trial_log_event(LOG_BASE_BLOCKED, BASE_LIMITS_QUERY, 0, 0);
            return false;
        }
        const uint32_t linear = read_u32(reply + 3), angular = read_u32(reply + 15);
        const uint32_t wheel_rpm = read_u32(reply + 43);
        trial_log_event(LOG_BASE_LIMITS, reply[2], linear, angular);
        trial_log_event(LOG_WHEEL_LIMITS, 0, wheel_rpm, lease_limit);
        if (reply[2] != 1) {
            reason = BASE_RAM_UNCONFIRMED;
        } else if (linear < TRIAL_SPEED * 10u || angular < TRIAL_YAW_SPEED * 100u) {
            reason = BASE_SPEED_LIMIT;
        } else if (radius <= 0 || wheels->lateral_scale <= 0 || wheels->turn_mm_per_degree <= 0 ||
                   !wheel_rpm || (lease_limit && lease_limit < SPEED_LEASE_MS)) {
            reason = BASE_WHEEL_LIMIT;
        } else if (!wait_for_imu(control)) {
            return false;
        } else if (!sample(control, &status, true)) {
            reason = BASE_STATUS_QUERY;
            detail = status.flags;
        } else {
            trial_log_event(LOG_BASE_STATUS, status.flags, (uint32_t)status.vx, (uint32_t)status.vy);
            if (stationary(status)) {
                /* Keep the rounded wire values within the wheel limit as well. */
                const float rounding = .05f * (1.0f + 1.0f / wheels->lateral_scale) +
                                       .005f * wheels->turn_mm_per_degree;
                const float max_rim_speed = (wheel_rpm / 6000.0f) * (6.283185307f * radius);
                wheels->rim_speed_limit = max_rim_speed * .99f - rounding;
                if (wheels->rim_speed_limit <= 0) {
                    trial_log_event(LOG_BASE_BLOCKED, BASE_WHEEL_LIMIT, 0, 0);
                    return false;
                }
                *origin = status.pose;
                return true;
            }
            reason = BASE_NOT_STOPPED;
            detail = status.flags;
        }
    }
    trial_log_event(LOG_BASE_BLOCKED, reason, detail, 0);
    return false;
}

static float normalize(float angle)
{
    const float wrapped = fmodf(angle + 180.0f, 360.0f);
    return wrapped < 0 ? wrapped + 180.0f : wrapped - 180.0f;
}

static void rotate(float x, float y, float degrees, float *rx, float *ry)
{
    const float angle = degrees * DEGREES_TO_RADIANS;
    const float c = cosf(angle), s = sinf(angle);
    *rx = c * x - s * y;
    *ry = s * x + c * y;
}

static Pose field_pose(Pose position, Pose origin)
{
    Pose result;
    rotate(position.x - origin.x, position.y - origin.y, 270.0f - origin.yaw, &result.x, &result.y);
    result.x += waypoints[0].x;
    result.y += waypoints[0].y;
    result.yaw = normalize(270.0f + position.yaw - origin.yaw);
    return result;
}

static enum TrialLegFailure advance(size_t index, Pose origin, const WheelLimits *wheels,
                                    const TrialControl *control)
{
    const TrialPoint point = fitted_route[index];
    const bool departure = TRIAL_TO_CENTER && index == 0;
    const uint32_t speed = departure ? TRIAL_DEPART_SPEED : TRIAL_SPEED;
    const float approach_mm = TRIAL_POINT_TOLERANCE - (TRIAL_TO_CENTER ? CENTER_STOP_MARGIN_MM : 0.0f);
    uint8_t arm[9] = {1};
    write_u32(arm + 1, speed * 10u);
    write_u32(arm + 5, TRIAL_YAW_SPEED * 100u);
    if (!control->request(0x0F, arm, sizeof arm, 2, true)) {
        return LEG_ENABLE;
    }
    const uint32_t began = control->now();
    uint32_t last_motion = began;
    bool speed_confirmed = false;
    uint32_t timeout_distance = 4800u;
    if (TRIAL_TO_CENTER || TRIAL_FIRST_LEG_TEST) {
        const TrialPoint start = index == 0 ? waypoints[0] : fitted_route[index - 1];
        const float dx = point.x - start.x, dy = point.y - start.y;
        timeout_distance = (uint32_t)ceilf(sqrtf(dx * dx + dy * dy));
    }
    const uint32_t timeout = 3000u + timeout_distance * 2000u / speed;
    while (!control->cancelled() && control->now() - began < timeout) {
        const uint32_t cycle = control->now();
        Status status;
        if (!sample(control, &status, true)) return LEG_FEEDBACK;
        if (!(status.flags & ENABLED)) return LEG_DISABLED;
        if (status.flags & LEASE_EXPIRED) return LEG_LEASE_EXPIRED;
        if (status.vx >= 40 || status.vx <= -40 || status.vy >= 40 || status.vy <= -40 ||
            status.w >= 200 || status.w <= -200) {
            last_motion = cycle;
        }
        if (cycle - last_motion >= 4000u) return LEG_NO_MOTION;
        const Pose pose = field_pose(status.pose, origin);
        if (pose.x < 0 || pose.x > FIELD_MM || pose.y < 0 || pose.y > FIELD_MM) return LEG_OUT_OF_FIELD;
        if (!TRIAL_FIRST_LEG_TEST) {
            const TrialPoint measured = {(int16_t)lroundf(pose.x), (int16_t)lroundf(pose.y)};
            if (!clear_segment_with_edge(measured, point, departure)) return LEG_CLEARANCE;
        }
        const float dx = point.x - pose.x, dy = point.y - pose.y;
        const float left_to_go = sqrtf(dx * dx + dy * dy);
        const float angle = normalize(270.0f - pose.yaw);
        if (fabsf(angle) > TRIAL_YAW_TOLERANCE) return LEG_YAW;
        if (left_to_go <= approach_mm && fabsf(angle) <= 1.0f) return LEG_OK;
        float forward, left;
        rotate(dx, dy, -pose.yaw, &forward, &left);
        /* Leave room for rounding both axes before the base checks their vector magnitude. */
        const float target_speed = speed - 1.0f;
        float gain = 0;
        if (left_to_go > approach_mm) {
            const float approach_speed = fmaxf(TRIAL_TO_CENTER ? CENTER_APPROACH_MIN_MM_S : 0.0f, 2.0f * left_to_go);
            gain = fminf(target_speed, approach_speed) / left_to_go;
        }
        const float yaw_speed = fmaxf(-TRIAL_YAW_SPEED, fminf(TRIAL_YAW_SPEED, angle * 2.5f));
        const float vx_mm_s = forward * gain, vy_mm_s = left * gain;
        /* The fastest X-layout wheel reaches the sum of these absolute contributions. */
        const float rim_speed = fabsf(vx_mm_s) + fabsf(vy_mm_s) / wheels->lateral_scale +
                                fabsf(yaw_speed) * wheels->turn_mm_per_degree;
        const float scale = rim_speed > wheels->rim_speed_limit ? wheels->rim_speed_limit / rim_speed : 1.0f;
        const int32_t vx = (int32_t)lroundf(vx_mm_s * scale * 10);
        const int32_t vy = (int32_t)lroundf(vy_mm_s * scale * 10);
        const int32_t w = (int32_t)lroundf(yaw_speed * scale * 100);
        uint8_t velocity[16];
        write_u32(velocity, (uint32_t)vx);
        write_u32(velocity + 4, (uint32_t)vy);
        write_u32(velocity + 8, (uint32_t)w);
        write_u32(velocity + 12, SPEED_LEASE_MS);
        const bool accepted = control->request(0x10, velocity, sizeof velocity, 2, true);
        if (!accepted || !speed_confirmed) {
            const uint32_t linear = (uint16_t)vx | ((uint32_t)(uint16_t)vy << 16);
            trial_log_event(LOG_SPEED_FRAME, accepted, linear, (uint32_t)w);
        }
        if (!accepted) return LEG_SPEED_ACK;
        speed_confirmed = true;
        while (control->now() - cycle < 50u && !control->cancelled()) { }
    }
    return control->cancelled() ? LEG_SW5 : LEG_TIMEOUT;
}

bool auto_trial_run(const TrialControl *control, bool empty)
{
    Pose origin;
    WheelLimits wheels;
    obstacle_count = 0;
    if (!prepare_base(control, &origin, &wheels)) return false;
#if TRIAL_EMPTY_DEFAULT
    (void)empty;
#else
    if (!empty) {
        trial_log_event(LOG_RADAR_START, 0, 0, 0);
        const bool ready = trial_radar_scan(obstacles, MAX_OBSTACLES, &obstacle_count, control->now, control->cancelled);
        trial_log_event(LOG_RADAR_RESULT, ready, obstacle_count, 0);
        if (!ready) return false;
    }
#endif
    const bool planned = plan(control);
    trial_log_event(LOG_PLAN, planned, route_count, obstacle_count);
    if (!planned) return false;
    Status state;
    if (!sample(control, &state, true) || !stationary(state) || fabsf(state.pose.x - origin.x) > 1.0f ||
        fabsf(state.pose.y - origin.y) > 1.0f || fabsf(normalize(state.pose.yaw - origin.yaw)) > 1.0f) {
        trial_log_event(LOG_BASE_BLOCKED, BASE_ORIGIN_CHANGED, 0, 0);
        return false;
    }
    for (size_t i = 0; i < route_count; ++i) {
        const TrialPoint target = fitted_route[i];
        const uint16_t leg = (uint16_t)(1u + i);
        trial_log_event(LOG_LEG_START, leg, (uint32_t)target.x, (uint32_t)target.y);
        const enum TrialLegFailure result = advance(i, origin, &wheels, control);
        bool stop_cancelled = false;
        const bool stopped = TRIAL_TO_CENTER ? halt_center(control, &state, &stop_cancelled) : halt(control);
        if (result != LEG_OK) trial_log_event(LOG_LEG_BLOCKED, leg, result, 0);
        if (!stopped || (!TRIAL_TO_CENTER && result == LEG_OK && (!sample(control, &state, true) || !stationary(state)))) {
            trial_log_event(LOG_LEG_BLOCKED, leg, LEG_STOP_UNCONFIRMED, 0);
            return false;
        }
        if (result != LEG_OK) return false;
        if (TRIAL_TO_CENTER && (stop_cancelled || control->cancelled())) {
            trial_log_event(LOG_LEG_BLOCKED, leg, LEG_SW5, 0);
            return false;
        }
        const Pose pose = field_pose(state.pose, origin);
        const float dx = target.x - pose.x, dy = target.y - pose.y;
        const float yaw_error = normalize(270.0f - pose.yaw);
        if (TRIAL_FIRST_LEG_TEST || TRIAL_TO_CENTER) {
            trial_log_event(LOG_STOP_POSE_ERROR, (uint16_t)(int16_t)lroundf(-yaw_error * 100.0f),
                            (uint32_t)(int32_t)lroundf(-dx * 10.0f), (uint32_t)(int32_t)lroundf(-dy * 10.0f));
        }
        if (dx * dx + dy * dy > TRIAL_POINT_TOLERANCE * TRIAL_POINT_TOLERANCE || fabsf(yaw_error) > 1.0f) {
            trial_log_event(LOG_LEG_BLOCKED, leg, LEG_END_POSE, 0);
            return false;
        }
        if (!TRIAL_FIRST_LEG_TEST && !TRIAL_TO_CENTER && i + 1 == route_count &&
            (fabsf(dx) + TRIAL_BODY_EXTENT_X > 150.0f || fabsf(dy) + TRIAL_BODY_EXTENT_Y > 150.0f)) {
            trial_log_event(LOG_LEG_BLOCKED, leg, LEG_FINISH_OUTSIDE, 0);
            return false;
        }
        trial_log_event(LOG_LEG_DONE, leg, (uint32_t)lroundf(pose.x), (uint32_t)lroundf(pose.y));
    }
    return true;
}
