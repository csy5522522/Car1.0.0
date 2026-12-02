#ifndef KEY2_SERVO_H
#define KEY2_SERVO_H

#include <stdbool.h>
#include <stdint.h>

enum { KEY2_SERVO_HOME = 607, KEY2_SERVO_EXTENDED = 1797, KEY2_SERVO_TOLERANCE = 20 };

enum Key2ServoFailure {
    SERVO_OK, SERVO_CANCELLED, SERVO_ACK_TIMEOUT, SERVO_REJECTED, SERVO_BAD_REPLY,
    SERVO_EVENT_TIMEOUT, SERVO_DEVICE_ERROR, SERVO_OUT_OF_RANGE, SERVO_POSITION_MISMATCH,
    SERVO_TORQUE_MISMATCH, SERVO_PROTOCOL_VERSION, SERVO_BASE_ACTIVE, SERVO_NOT_EXTENDED,
    SERVO_NOT_SETTLED
};

typedef struct {
    int32_t initial_position, position, final_position, scan_home_position;
    bool position_known, torque_known, initial_torque, extended, retracted;
    bool write_attempted, release_requested;
    uint8_t failed_command, failure, device_reason;
    uint8_t restore_command, restore_failure, restore_reason;
} Key2Servo;

/* One zero-initialized instance per scan. KEY1 verifies home before extending
 * from a deployed position. Always finish, including after errors. */
bool key2_servo_extend(Key2Servo *servo, bool key1_scan);
bool key2_servo_wait_settled(Key2Servo *servo, uint32_t (*millis)(void), bool (*cancel)(void));
bool key2_servo_retract(Key2Servo *servo);
bool key2_servo_keep_torque(const Key2Servo *servo);
bool key2_servo_finish(Key2Servo *servo);

/* V3 transport in main.c; reply remains valid only until the next bus poll. */
uint8_t key2_servo_exchange(uint8_t command, const uint8_t *data, uint8_t size,
                            bool interruptible, const uint8_t **reply, uint8_t *reason);
void key2_servo_cleanup_delay(void);

#endif
