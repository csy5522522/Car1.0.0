#include "../key2_servo.h"
#include <assert.h>
#include <stddef.h>
#include <string.h>

static uint32_t clock_start, elapsed, cancel_at;
static const int32_t *positions;
static size_t position_count, replies;
static size_t delayed_reply, failed_reply;
static uint32_t delay_ms;
static uint32_t read_at[40];
static bool torque_on;
static unsigned moves;
static uint32_t goals[2], speeds[2];

static uint32_t millis(void) { return clock_start + elapsed++; }
static bool cancel(void) { return elapsed >= cancel_at; }

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

uint8_t key2_servo_exchange(uint8_t command, const uint8_t *data, uint8_t size,
                            bool interruptible, const uint8_t **reply, uint8_t *reason)
{
    static uint8_t frame[54];
    memset(frame, 0, sizeof frame);
    *reply = frame;
    *reason = 0;
    if (command == 0x01 || command == 0x3B) {
        assert(interruptible && !data && !size);
        frame[2] = command == 0x01 ? 3 : 0;
        return SERVO_OK;
    }
    frame[0] = command;
    frame[4] = frame[5] = 1;
    if (command == 0x33) {
        assert(interruptible && data[0] == 1 && size == 1);
        frame[1] = 7;
        frame[2] = 3;
        frame[6] = 5u | (torque_on ? 8u : 0u);
        return SERVO_OK;
    }
    if (command == 0x36) {
        assert(interruptible && data[0] == 1 && size == 13 && moves < 2);
        goals[moves] = get32(data + 1);
        speeds[moves++] = get32(data + 5);
        assert(get32(data + 9) == 10);
        torque_on = true;
        frame[1] = 12;
        frame[2] = 5;
        frame[6] = 3;
        memcpy(frame + 8, data + 1, 4);
        memcpy(frame + 12, data + 1, 12);
        return SERVO_OK;
    }
    assert(command == 0x32 && size == 1 && data[0] == 1 && interruptible);
    frame[1] = 5;
    frame[2] = 2;
    frame[6] = 3;
    assert(replies < sizeof read_at / sizeof read_at[0]);
    if (replies == delayed_reply) elapsed += delay_ms;
    read_at[replies] = elapsed;
    size_t index = replies++ % position_count;
    if (replies - 1 == failed_reply) return SERVO_EVENT_TIMEOUT;
    uint32_t position = (uint32_t)positions[index];
    for (size_t i = 0; i < 4; ++i) frame[8 + i] = (uint8_t)(position >> (8 * i));
    *reason = 5;
    return SERVO_OK;
}

void key2_servo_cleanup_delay(void) { assert(0); }

static Key2Servo setup(const int32_t *sequence, size_t count)
{
    positions = sequence;
    position_count = count;
    elapsed = clock_start = replies = 0;
    moves = 0;
    torque_on = false;
    delayed_reply = failed_reply = SIZE_MAX;
    delay_ms = 0;
    cancel_at = UINT32_MAX;
    return (Key2Servo){.extended = true, .position = 1797};
}

static void check_extension(int32_t start, bool key1, bool held, bool expected)
{
    const bool rehome = key1 && start > 627;
    const int32_t first = rehome || start < 607 ? 607 : start > 1797 ? 1797 : start;
    const bool prepare = rehome || !held;
    const int32_t sequence[] = {start, prepare ? first : 1797, 1797};
    setup(sequence, sizeof sequence / sizeof *sequence);
    torque_on = held;
    Key2Servo servo = {0};
    assert(key2_servo_extend(&servo, key1) == expected);
    assert(servo.position_known && servo.initial_position == start && servo.extended == expected);
    if (expected) {
        assert(moves == 1u + prepare && replies == 2u + prepare);
        assert(servo.position == 1797 && servo.failure == SERVO_OK);
        assert(servo.scan_home_position == (rehome ? 607 : INT32_MIN));
        if (prepare) assert(goals[0] == (uint32_t)first && speeds[0] == (rehome ? 400u : 150u));
        assert(goals[prepare] == 1797 && speeds[prepare] == 400);
    } else {
        assert(!moves && !servo.write_attempted && !servo.torque_known && replies == 1);
        assert(servo.failure == SERVO_OUT_OF_RANGE && servo.failed_command == 0x32);
    }
}

static void check_failed_startup_home(void)
{
    const int32_t sequence[] = {1797, 628};
    setup(sequence, 2);
    Key2Servo servo = {0};
    assert(!key2_servo_extend(&servo, true));
    assert(moves == 1 && goals[0] == 607 && servo.failure == SERVO_POSITION_MISMATCH);
    assert(!servo.extended && servo.scan_home_position == INT32_MIN);
}

static void check_retraction(int32_t start, int32_t home_readback)
{
    const int32_t sequence[] = {start, home_readback};
    Key2Servo servo = setup(sequence, 2);
    servo.write_attempted = true;
    const bool can_move = start >= 587 && start <= 1817;
    const bool expected = can_move && home_readback >= 587 && home_readback <= 627;
    assert(key2_servo_retract(&servo) == expected);
    assert(servo.retracted == expected && moves == (unsigned)can_move);
    if (!can_move) assert(servo.failure == SERVO_OUT_OF_RANGE);
    else {
        assert(goals[0] == 607 && speeds[0] == 400);
        assert(servo.failure == (expected ? SERVO_OK : SERVO_POSITION_MISMATCH));
    }
}

int main(void)
{
    const int32_t initial[] = {571,572,573,580,581,586,587,607,627,628,1700,1747,1797,1816,1817,1818};
    for (size_t i = 0; i < sizeof initial / sizeof *initial; ++i) {
        const int32_t start = initial[i];
        const bool accepted = start >= 572 && start <= 1817;
        check_extension(start, true, false, accepted);
        check_extension(start, true, true, accepted);
        check_extension(start, false, false, accepted);
        check_extension(start, false, true, accepted);
        check_retraction(start, 607);
    }
    check_failed_startup_home();
    check_retraction(1797, 572);
    check_retraction(1797, 586);
    check_retraction(1797, 587);
    check_retraction(1797, 627);
    check_retraction(1797, 628);
    const int32_t scan_band[] = {1700,1747,1776,1777,1797,1817,1818};
    for (size_t i = 0; i < sizeof scan_band / sizeof *scan_band; ++i) {
        Key2Servo at_position = setup(&scan_band[i], 1);
        bool in_band = scan_band[i] >= 1777 && scan_band[i] <= 1817;
        assert(key2_servo_wait_settled(&at_position, millis, cancel) == in_band);
        assert(in_band ? elapsed >= 500 : at_position.failure == SERVO_NOT_SETTLED);
    }
    const int32_t stable[] = {1791, 1794, 1797};
    Key2Servo servo = setup(stable, 3);
    clock_start = UINT32_MAX - 120u;
    assert(key2_servo_wait_settled(&servo, millis, cancel));
    assert(elapsed >= 500 && elapsed < 650 && replies >= 7);
    assert(servo.position == stable[(replies - 1) % 3] && servo.failure == SERVO_OK);

    const int32_t overshoot[] = {1797, 1797, 1819, 1797, 1797, 1797, 1797, 1797, 1797, 1797, 1797};
    servo = setup(overshoot, sizeof overshoot / sizeof overshoot[0]);
    assert(key2_servo_wait_settled(&servo, millis, cancel));
    assert(elapsed - read_at[3] >= 500 && elapsed < 900);

    /* Each adjacent step can be small although the whole window is moving. */
    const int32_t drift[] = {1778, 1781, 1784, 1787, 1790, 1793, 1796, 1799};
    servo = setup(drift, sizeof drift / sizeof drift[0]);
    assert(!key2_servo_wait_settled(&servo, millis, cancel));
    assert(servo.failure == SERVO_NOT_SETTLED && servo.failed_command == 0x32 && elapsed >= 2500);

    servo = setup(stable, 3);
    delayed_reply = 3;
    delay_ms = 600;
    assert(key2_servo_wait_settled(&servo, millis, cancel));
    assert(elapsed - read_at[3] >= 500);

    servo = setup(stable, 3);
    delayed_reply = 7;
    delay_ms = 2100;
    assert(!key2_servo_wait_settled(&servo, millis, cancel));
    assert(servo.failure == SERVO_NOT_SETTLED);

    servo = setup(stable, 3);
    failed_reply = 1;
    assert(!key2_servo_wait_settled(&servo, millis, cancel));
    assert(servo.failure == SERVO_EVENT_TIMEOUT && servo.failed_command == 0x32 && replies == 2);

    servo = setup(stable, 3);
    cancel_at = 50;
    assert(!key2_servo_wait_settled(&servo, millis, cancel));
    assert(servo.failure == SERVO_CANCELLED && servo.release_requested && replies == 1);
    return 0;
}
