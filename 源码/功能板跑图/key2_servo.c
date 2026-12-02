#include "key2_servo.h"

enum {
    RADAR_SERVO_ID = 1,
    KEY1_START_MIN = 581,
    HOLD_SPEED = 150, TRAVEL_SPEED = 400, ACCELERATION = 10,
    SETTLE_POLL_MS = 80, SETTLE_MAX_GAP_MS = 160, SETTLE_WINDOW_MS = 500,
    SETTLE_TIMEOUT_MS = 2500, SETTLE_MAX_SPAN = 6
};

typedef struct {
    const uint8_t *reply;
    uint8_t command, reason;
} Exchange;

static uint32_t read32(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8 * i));
}

static uint8_t query(Exchange *op, uint8_t command, const uint8_t *data, uint8_t size,
                     bool interruptible)
{
    op->command = command;
    uint8_t error = key2_servo_exchange(command, data, size, interruptible, &op->reply, &op->reason);
    if (error || command == 0x01 || command == 0x3B) return error;
    const uint8_t *p = op->reply;
    const uint8_t result = command == 0x32 ? 5 : command == 0x36 ? 12 : 7;
    if (p[1] != result) return SERVO_DEVICE_ERROR;
    const uint8_t operation = command == 0x36 ? 5 : command - 0x30;
    const uint8_t required_flags = command == 0x32 || command == 0x36 ? 3 : 5;
    if (p[0] != command || p[2] != operation || p[4] != RADAR_SERVO_ID ||
        p[5] != RADAR_SERVO_ID || (p[6] & required_flags) != required_flags) return SERVO_BAD_REPLY;
    return SERVO_OK;
}

static uint8_t read_position(Exchange *op, bool interruptible, int32_t *position)
{
    const uint8_t id = RADAR_SERVO_ID;
    const uint8_t error = query(op, 0x32, &id, 1, interruptible);
    if (!error) *position = (int32_t)read32(op->reply + 8);
    return error;
}

static uint8_t torque(Exchange *op, uint8_t command, bool wanted, bool interruptible, bool *actual)
{
    const uint8_t data[] = {RADAR_SERVO_ID, wanted};
    const uint8_t error = query(op, command, data, command == 0x34 ? 2u : 1u, interruptible);
    if (error) return error;
    *actual = (op->reply[6] & 8u) != 0;
    if (command == 0x34 && *actual != wanted) return SERVO_TORQUE_MISMATCH;
    return SERVO_OK;
}

static bool near_position(int32_t measured, int32_t goal)
{
    return measured >= goal - KEY2_SERVO_TOLERANCE && measured <= goal + KEY2_SERVO_TOLERANCE;
}

static uint8_t move_and_verify(Key2Servo *servo, Exchange *op, int32_t goal, uint32_t speed)
{
    uint8_t data[13] = {RADAR_SERVO_ID};
    put32(data + 1, (uint32_t)goal);
    put32(data + 5, speed);
    put32(data + 9, ACCELERATION);
    servo->write_attempted = true; /* 0x36 can turn on torque even if its reply is lost. */
    uint8_t error = query(op, 0x36, data, sizeof data, true);
    if (error) return error;
    const uint8_t *p = op->reply;
    if (read32(p + 12) != (uint32_t)goal || read32(p + 16) != speed ||
        read32(p + 20) != ACCELERATION) return SERVO_BAD_REPLY;
    servo->position = (int32_t)read32(p + 8);
    if (!near_position(servo->position, goal)) return SERVO_POSITION_MISMATCH;
    error = read_position(op, true, &servo->position);
    if (error) return error;
    return near_position(servo->position, goal) ? SERVO_OK : SERVO_POSITION_MISMATCH;
}

static uint8_t check_stationary_base(Exchange *op)
{
    uint8_t error = query(op, 0x01, 0, 0, true);
    if (error) return error;
    if (op->reply[2] != 3) return SERVO_PROTOCOL_VERSION;
    error = query(op, 0x3B, 0, 0, true);
    if (error) return error;
    const uint8_t *base = op->reply;
    /* Reject enabled wheels, VM, safety fault or any nonzero measured chassis velocity. */
    if ((base[6] & 3u) || (base[7] & 1u) || read32(base + 14) || read32(base + 18) ||
        read32(base + 22)) return SERVO_BASE_ACTIVE;
    return SERVO_OK;
}

static bool within_travel(int32_t position, bool key1_start)
{
    int32_t minimum = key1_start ? KEY1_START_MIN : KEY2_SERVO_HOME - KEY2_SERVO_TOLERANCE;
    return position >= minimum && position <= KEY2_SERVO_EXTENDED + KEY2_SERVO_TOLERANCE;
}

static uint8_t extend(Key2Servo *servo, Exchange *op, bool key1_scan)
{
    uint8_t error = check_stationary_base(op);
    if (error) return error;
    error = read_position(op, true, &servo->position);
    if (error) return error;
    servo->initial_position = servo->position;
    servo->position_known = true;
    if (!within_travel(servo->initial_position, key1_scan)) return SERVO_OUT_OF_RANGE;
    error = torque(op, 0x33, false, true, &servo->initial_torque);
    if (error) return error;
    servo->torque_known = true;
    bool engaged = servo->initial_torque;
    if (key1_scan && servo->initial_position > KEY2_SERVO_HOME + KEY2_SERVO_TOLERANCE) {
        error = move_and_verify(servo, op, KEY2_SERVO_HOME, TRAVEL_SPEED);
        if (error) return error;
        servo->scan_home_position = servo->position;
        error = torque(op, 0x33, false, true, &engaged);
        if (error) return error;
        if (!engaged) return SERVO_TORQUE_MISMATCH;
    } else if (!engaged) {
        /* Overwrite the old setpoint before enabling torque. Clamp near-endpoint noise. */
        int32_t hold = servo->initial_position;
        if (hold < KEY2_SERVO_HOME) hold = KEY2_SERVO_HOME;
        if (hold > KEY2_SERVO_EXTENDED) hold = KEY2_SERVO_EXTENDED;
        error = move_and_verify(servo, op, hold, HOLD_SPEED);
        if (error) return error;
        error = torque(op, 0x33, false, true, &engaged);
        if (error) return error;
        if (!engaged) {
            error = torque(op, 0x34, true, true, &engaged);
            if (error) return error;
        }
    }
    error = move_and_verify(servo, op, KEY2_SERVO_EXTENDED, TRAVEL_SPEED);
    if (error) return error;
    error = torque(op, 0x33, false, true, &engaged);
    if (error) return error;
    if (!engaged) return SERVO_TORQUE_MISMATCH;
    servo->extended = true;
    return SERVO_OK;
}

static bool motion_result(Key2Servo *servo, const Exchange *op, uint8_t error)
{
    servo->failure = error;
    servo->failed_command = error ? op->command : 0;
    servo->device_reason = error ? op->reason : 0;
    if (error == SERVO_CANCELLED) servo->release_requested = true;
    return error == SERVO_OK;
}

bool key2_servo_extend(Key2Servo *servo, bool key1_scan)
{
    Exchange op = {0};
    servo->initial_position = INT32_MIN;
    servo->position = INT32_MIN;
    servo->final_position = INT32_MIN;
    servo->scan_home_position = INT32_MIN;
    const uint8_t error = extend(servo, &op, key1_scan);
    return motion_result(servo, &op, error);
}

bool key2_servo_wait_settled(Key2Servo *servo, uint32_t (*millis)(void), bool (*cancel)(void))
{
    Exchange op = {0};
    if (servo->failure) return false;
    if (!servo->extended || servo->retracted) return motion_result(servo, &op, SERVO_NOT_EXTENDED);
    const uint32_t start = millis();
    uint32_t previous = start - SETTLE_POLL_MS, stable_since = 0;
    int32_t low = 0, high = 0;
    bool tracking = false;
    for (;;) {
        if (cancel()) return motion_result(servo, &op, SERVO_CANCELLED);
        const uint32_t now = millis();
        if (now - start >= SETTLE_TIMEOUT_MS) break;
        if (now - previous < SETTLE_POLL_MS) continue;

        const uint8_t error = read_position(&op, true, &servo->position);
        if (error) return motion_result(servo, &op, error);
        if (cancel()) return motion_result(servo, &op, SERVO_CANCELLED);
        const uint32_t sample = millis();
        if (sample - start >= SETTLE_TIMEOUT_MS) break;
        const bool gap = sample - previous > SETTLE_MAX_GAP_MS;
        previous = sample;
        if (!near_position(servo->position, KEY2_SERVO_EXTENDED)) {
            tracking = false;
            continue;
        }
        /* Use the extrema across the whole window so slow travel through the
         * target band cannot pass by moving a little at each individual read. */
        if (!tracking || gap || servo->position - low > SETTLE_MAX_SPAN ||
            high - servo->position > SETTLE_MAX_SPAN) {
            low = high = servo->position;
            stable_since = sample;
            tracking = true;
        } else {
            if (servo->position < low) low = servo->position;
            if (servo->position > high) high = servo->position;
            if (sample - stable_since >= SETTLE_WINDOW_MS) return motion_result(servo, &op, SERVO_OK);
        }
    }
    op.reason = 0; /* An unstable window is a local failure, not a device rejection. */
    return motion_result(servo, &op, SERVO_NOT_SETTLED);
}

bool key2_servo_retract(Key2Servo *servo)
{
    Exchange op = {0};
    if (servo->failure) return false;
    if (servo->release_requested) return motion_result(servo, &op, SERVO_CANCELLED);
    if (servo->retracted) return true;
    if (!servo->extended || !servo->write_attempted) return motion_result(servo, &op, SERVO_NOT_EXTENDED);

    uint8_t error = check_stationary_base(&op);
    if (!error) error = read_position(&op, true, &servo->position);
    if (!error && !within_travel(servo->position, false)) error = SERVO_OUT_OF_RANGE;
    if (!error) error = move_and_verify(servo, &op, KEY2_SERVO_HOME, TRAVEL_SPEED);
    servo->retracted = error == SERVO_OK;
    return motion_result(servo, &op, error);
}

bool key2_servo_keep_torque(const Key2Servo *servo)
{
    return servo->initial_torque && servo->retracted && !servo->failure && !servo->release_requested;
}

bool key2_servo_finish(Key2Servo *servo)
{
    if (!servo->torque_known || !servo->write_attempted) return true;
    Exchange op = {0};
    bool engaged = false;
    bool keep_torque = key2_servo_keep_torque(servo);
    uint8_t error = SERVO_OK;
    if (keep_torque) {
        error = torque(&op, 0x33, false, true, &engaged);
        if (!error && engaged) {
            const uint8_t sample = read_position(&op, true, &servo->final_position);
            if (sample == SERVO_CANCELLED) error = sample;
        }
        if (error == SERVO_CANCELLED) {
            /* A new SW5 press after homing also releases a normally held axis. */
            servo->release_requested = true;
            keep_torque = false;
        }
    }
    if (!keep_torque) {
        /* Release even while SW5 is held. An interrupted 0x36 may still own the
         * base service. Retry only an explicitly busy/rejected torque-OFF. */
        for (unsigned attempt = 0; attempt < 42; ++attempt) {
            error = torque(&op, 0x34, false, false, &engaged);
            if (error != SERVO_REJECTED || (op.reason != 0x47 && op.reason != 0x0E)) break;
            key2_servo_cleanup_delay();
        }
        /* A lost write ACK leaves the result unknown. Confirm with an independent read. */
        if (!error || error == SERVO_ACK_TIMEOUT || error == SERVO_EVENT_TIMEOUT) {
            error = torque(&op, 0x33, false, false, &engaged);
        }
    }
    if (!error && engaged != keep_torque) error = SERVO_TORQUE_MISMATCH;
    servo->restore_failure = error;
    servo->restore_command = error ? op.command : 0;
    servo->restore_reason = error ? op.reason : 0;
    if (!error) {
        servo->write_attempted = false;
        if (servo->extended && !keep_torque) {
            /* Capture the position after torque restoration, without moving or
             * treating a missing sample as an unsuccessful torque restoration. */
            (void)read_position(&op, false, &servo->final_position);
        }
    }
    return error == SERVO_OK;
}
