#ifndef AUTO_LOG_H
#define AUTO_LOG_H

#include <stdint.h>

enum TrialLogEvent {
    LOG_BOOT = 1,          /* detail: keys; a: RCC reset flags; b: DHCSR */
    LOG_MODE = 2,          /* detail: 0 radar, 1 empty; a: baud; b: boot delay ms */
    LOG_BOOT_READY = 3,
    LOG_BOOT_BLOCKED = 4,  /* detail: TrialBootFailure */
    LOG_V3_OK = 5,         /* detail: command; a: payload length */
    LOG_V3_REJECT = 6,     /* detail: command; a: V3 reason code; b: payload length */
    LOG_V3_TIMEOUT = 7,    /* detail: command; a: elapsed ms; b: USART_SR */
    LOG_V3_BAD_REPLY = 8,  /* detail: command; a: payload length; b: expected length */
    LOG_V3_STOP_KEY = 9,   /* detail: command; a: keys */
    LOG_BASE_LIMITS = 10,  /* detail: RAM confirmed; a: 0.1 mm/s; b: 0.01 degrees/s */
    LOG_BASE_STATUS = 11,  /* detail: status flags; a: vx; b: vy in V3 signed units */
    LOG_BASE_BLOCKED = 12, /* detail: TrialBaseFailure; a: response value or flags */
    LOG_RADAR_START = 13,  /* detail 1: KEY1 planner radar center, a/b: map u/v in mm */
    LOG_RADAR_RESULT = 14, /* detail: success; a: detected obstacles */
    LOG_PLAN = 15,         /* detail: success; a: route length; b: detected obstacles */
    LOG_LEG_START = 16,    /* detail: 1-based waypoint; a/b: requested XY mm */
    LOG_LEG_DONE = 17,     /* detail: 1-based waypoint; a/b: measured XY mm, signed */
    LOG_LEG_BLOCKED = 18,  /* detail: 1-based waypoint; a: TrialLegFailure */
    LOG_END = 19,          /* detail: success */
    LOG_CORE_FAULT = 20,   /* a: CFSR; b: HFSR */
    LOG_IMU_STATUS = 21,   /* detail: phase + blocked * 256; a: sensor status; b: sample age ms */
    LOG_IMU_READY = 22,    /* detail: phase; a: sensor status; b: sample age ms */
    LOG_IMU_BLOCKED = 23,  /* detail: TrialImuFailure; a: elapsed wait ms */
    LOG_SPEED_FRAME = 24,  /* detail: ack; a: signed vx/vy in low/high halfwords; b: signed yaw rate */
    LOG_WHEEL_MAP = 25,    /* detail: 0 motor, 1 encoder; a: four indices; b: four signed directions */
    LOG_WHEEL_LIMITS = 26, /* a: wheel speed in 0.01 RPM; b: advertised velocity lease limit in ms */
    LOG_KEY1_RESTART = 27, /* detail: key number */
    LOG_STOP_POSE_ERROR = 28, /* detail: signed yaw error in 0.01 degrees; a/b: signed XY error in 0.1 mm */
    LOG_STOP_STATE = 29, /* detail: status flags; a/b: signed vx/vy in 0.1 mm/s */
    LOG_STOP_CHECK = 30, /* detail: TrialStopCheck; a: signed angular rate in 0.01 degrees/s; b: elapsed ms */
    LOG_V3_EVENT = 31,   /* detail: 0x91 event code; a: logical wheel; b: outstanding command or 0 */
    LOG_QR = 32,         /* 0: four task groups in halfwords; 1: search position; 2: exhausted */
    LOG_CENTERLINE = 33, /* a/b: stationary odometry XY, yaw checked before crossing */
    LOG_CENTER_PLAN = 34,/* a: waypoint count; b: obstacles in this scan */
    LOG_REPLAN = 35,     /* replan from confirmed stationary odometry XY after a clearance rejection */
    LOG_KEY1_ZERO_POSE = 36, /* detail: signed yaw in 0.01 degrees, a/b: signed XY in 0.1 mm */
    LOG_GUARD_CONTEXT = 37, /* detail: leg in high byte, TrialGuardReason in low byte; measured velocity as for LOG_SPEED_FRAME */
    LOG_GUARD_POSE = 38,    /* same sample: signed yaw relative to zero in 0.01 degrees; a/b: map u/v in 0.1 mm */
    LOG_RADAR_MAP_TRIM = 39, /* signed map rotation in 0.01 degrees, a/b: pivot u/v in mm */
};

enum TrialGuardReason {
    GUARD_CLEAR, GUARD_FIELD_EDGE, GUARD_FIXED_OBSTACLE, GUARD_RADAR_OBSTACLE,
    GUARD_PEEL_WALL, GUARD_PEEL_CROSS, GUARD_PEEL_OVERSHOOT, GUARD_YAW,
    GUARD_STOP_ENVELOPE, GUARD_STOP_POSE, GUARD_DRIVE_DISABLED, GUARD_LEASE_EXPIRED,
    GUARD_NO_MOTION, GUARD_BASE_FAULT
};

enum TrialStopCheck { STOP_FIRST = 1, STOP_SETTLED, STOP_TIMEOUT, STOP_FAULT, STOP_QUERY_FAILED };
enum TrialBootFailure { BOOT_NOT_COLD = 1, BOOT_DEBUGGER = 2, BOOT_SW5 = 3 };
enum TrialImuFailure { IMU_QUERY_FAILED = 1, IMU_WAIT_TIMEOUT, IMU_STOP_KEY,
                       IMU_ZERO_COMMAND, IMU_ZERO_FEEDBACK, IMU_ZERO_MISMATCH };
enum TrialBaseFailure {
    BASE_DEVICE_QUERY = 1, BASE_PROTO = 2, BASE_LAYOUT_QUERY = 3, BASE_LAYOUT = 4,
    BASE_LIMITS_QUERY = 5, BASE_RAM_UNCONFIRMED = 6, BASE_SPEED_LIMIT = 7,
    BASE_STATUS_QUERY = 8, BASE_NOT_STOPPED = 9, BASE_ORIGIN_CHANGED = 10, BASE_WHEEL_LIMIT = 11,
    BASE_FLASH_INVALID = 12, BASE_WHEEL_MAP = 13
};
enum TrialLegFailure {
    LEG_OK = 0, LEG_ENABLE = 1, LEG_FEEDBACK = 2, LEG_DISABLED = 3,
    LEG_LEASE_EXPIRED = 4, LEG_NO_MOTION = 5, LEG_OUT_OF_FIELD = 6,
    LEG_CLEARANCE = 7, LEG_YAW = 8, LEG_SPEED_ACK = 9, LEG_SW5 = 10,
    LEG_TIMEOUT = 11, LEG_STOP_UNCONFIRMED = 12, LEG_END_POSE = 13, LEG_FINISH_OUTSIDE = 14
};

#define TRIAL_LOG_MAGIC 0x544c4f47u
#define TRIAL_LOG_VERSION 1u
#define TRIAL_LOG_CAPACITY 128u
#define TRIAL_LOG_BUSY (1u << 31)

typedef struct {
    uint32_t timestamp_ms;
    uint16_t event, detail;
    uint32_t a, b;
} TrialLogEntry;

typedef struct {
    uint32_t magic, version, capacity, count;
    TrialLogEntry records[TRIAL_LOG_CAPACITY];
} TrialLog;

void trial_log_event(uint16_t event, uint16_t detail, uint32_t a, uint32_t b);

#endif
