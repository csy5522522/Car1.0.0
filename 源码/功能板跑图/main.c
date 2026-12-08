#include <stdbool.h>
#include <stdint.h>

#define REG(address) (*(volatile uint32_t *)(address))
#define RCC_AHB1ENR REG(0x40023830u)
#define RCC_APB1ENR REG(0x40023840u)
#define GPIOC 0x40020800u
#define GPIOD 0x40020C00u
#define GPIOE 0x40021000u
#define GPIO_MODER(port) REG((port) + 0x00u)
#define GPIO_IDR(port) REG((port) + 0x10u)
#define GPIO_BSRR(port) REG((port) + 0x18u)
#define GPIO_AFRH(port) REG((port) + 0x24u)
#define USART_SR REG(0x40004800u)
#define USART_DR REG(0x40004804u)
#define USART_BRR REG(0x40004808u)
#define USART_CR1 REG(0x4000480Cu)
#define SYST_CSR REG(0xE000E010u)
#define SYST_RVR REG(0xE000E014u)
#define SYST_CVR REG(0xE000E018u)

#define RED (1u << 9)
#define GREEN (1u << 11)
#define BLUE (1u << 13)
#define KEY_RESTART (1u << 0)
#define KEY_STOP (1u << 3)
#define TASK_ID 0x4359u
#define RX_LIMIT 256u

#ifdef AUTO_TRIAL
#include "auto_config.h"
#ifndef TRIAL_KEY1_FIELD
#define TRIAL_KEY1_FIELD 0
#endif
#include "auto_log.h"
#include "auto_trial.h"
#if TRIAL_KEY1_FIELD
#include "qr_alignment.h"
#endif
#if TRIAL_KEY2_SCAN
#include "key2_field.h"
#include "key2_servo.h"
#define KEY_SCAN (1u << 1)
#endif
#ifndef TRIAL_FULL_ROUTE
#define TRIAL_FULL_ROUTE 0
#endif
#define RCC_CSR REG(0x40023874u)
#define CORE_DHCSR REG(0xE000EDF0u)
#define RESPONSE_TIMEOUT_MS 70u
#define CHASSIS_BAUD TRIAL_CHASSIS_BAUD
#define TRACE(...) trial_log_event(__VA_ARGS__)
#else
#define RESPONSE_TIMEOUT_MS 200u
#define CHASSIS_BAUD 500000u
#define TRACE(...) ((void)0)
typedef struct { int16_t forward_mm, left_mm; } Point;
typedef struct { const Point *points; uint16_t count; uint32_t timeout_ms; } Route;
#include "routes.h"
#endif

static volatile uint32_t ticks;
static uint8_t rx[RX_LIMIT];
static uint8_t frame_payload[RX_LIMIT];
static uint16_t frame_position, frame_length, frame_crc;
static uint8_t frame_command, frame_crc_low;
static uint32_t last_byte_at;

#ifdef AUTO_TRIAL
volatile TrialLog trial_log;
static void poll_unsolicited(void);

void trial_log_event(uint16_t event, uint16_t detail, uint32_t a, uint32_t b)
{
    uint32_t index = trial_log.count;
    if (trial_log.magic != TRIAL_LOG_MAGIC || (index & TRIAL_LOG_BUSY)) return;
    trial_log.count = index | TRIAL_LOG_BUSY;
    volatile TrialLogEntry *record = &trial_log.records[index & (TRIAL_LOG_CAPACITY - 1u)];
    record->timestamp_ms = ticks;
    record->event = event;
    record->detail = detail;
    record->a = a;
    record->b = b;
    trial_log.count = index + 1u;
}
#endif

static void led(uint32_t color)
{
    GPIO_BSRR(GPIOE) = ((RED | GREEN | BLUE) & ~color) << 16 | color;
}

static uint32_t keys(void)
{
    return GPIO_IDR(GPIOC) & 0x0Fu;
}

static bool stop_pressed(void)
{
    return (keys() & KEY_STOP) != 0;
}

static void hardware_init(void)
{
    /* STM32F407 resets to 16 MHz HSI, with AHB and APB1 both undivided. */
    RCC_AHB1ENR |= (1u << 2) | (1u << 3) | (1u << 4);
    RCC_APB1ENR |= 1u << 18;
    (void)RCC_APB1ENR;
    GPIO_MODER(GPIOC) &= ~0xFFu;
    GPIO_MODER(GPIOD) = (GPIO_MODER(GPIOD) & ~(15u << 16)) | (10u << 16);
    GPIO_AFRH(GPIOD) = (GPIO_AFRH(GPIOD) & ~0xFFu) | 0x77u; /* PD8/PD9 AF7 */
    const uint32_t rgb_outputs = (1u << 18) | (1u << 22) | (1u << 26);
    GPIO_MODER(GPIOE) = (GPIO_MODER(GPIOE) & ~(3u * rgb_outputs)) | rgb_outputs;
    USART_BRR = (16000000u + CHASSIS_BAUD / 2u) / CHASSIS_BAUD; /* APB1 16 MHz, OVER16. */
    USART_CR1 = (1u << 13) | (1u << 3) | (1u << 2);
    SYST_RVR = 15999u;
    SYST_CVR = 0;
    SYST_CSR = 7u;
}

static bool wait_ms(uint32_t duration)
{
    const uint32_t start = ticks;
    while ((uint32_t)(ticks - start) < duration) {
#ifdef AUTO_TRIAL
        poll_unsolicited();
#endif
        if (stop_pressed()) {
            return false;
        }
    }
    return true;
}

static uint16_t crc_byte(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)byte << 8;
    for (unsigned bit = 0; bit < 8; ++bit) {
        crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0));
    }
    return crc;
}

#ifndef AUTO_TRIAL
static void put16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
}

static void put32(uint8_t *out, uint32_t value)
{
    put16(out, (uint16_t)value);
    put16(out + 2, (uint16_t)(value >> 16));
}
#endif

#ifndef AUTO_TRIAL
static uint16_t get16(const uint8_t *in)
{
    return (uint16_t)(in[0] | ((uint16_t)in[1] << 8));
}

static uint32_t get32(const uint8_t *in)
{
    return get16(in) | ((uint32_t)get16(in + 2) << 16);
}
#endif

static void transmit(uint8_t byte)
{
    while (!(USART_SR & (1u << 7))) {
#ifdef AUTO_TRIAL
        poll_unsolicited();
#endif
    }
    USART_DR = byte;
}

static void send_frame(uint8_t command, const uint8_t *data, uint8_t size)
{
    uint16_t crc = crc_byte(crc_byte(crc_byte(0xFFFFu, command), size), 0);
    transmit(0xA5);
    transmit(0x5A);
    transmit(command);
    transmit(size);
    transmit(0);
    for (uint8_t i = 0; i < size; ++i) {
        crc = crc_byte(crc, data[i]);
        transmit(data[i]);
    }
    transmit((uint8_t)crc);
    transmit((uint8_t)(crc >> 8));
}

/* Keep incomplete frames across polling calls. Only matching replies update rx. */
static bool receive_frame_byte(uint8_t byte)
{
    const uint32_t now = ticks;
    if (now - last_byte_at >= RESPONSE_TIMEOUT_MS) frame_position = 0;
    last_byte_at = now;
    switch (frame_position) {
    case 0:
        frame_position = byte == 0xA5;
        return false;
    case 1:
        frame_position = byte == 0x5A ? 2u : (byte == 0xA5);
        return false;
    case 2:
        frame_command = byte;
        frame_crc = crc_byte(0xFFFFu, byte);
        break;
    case 3:
        frame_length = byte;
        frame_crc = crc_byte(frame_crc, byte);
        break;
    case 4:
        frame_length |= (uint16_t)byte << 8;
        if (frame_length > RX_LIMIT) {
            frame_position = 0;
            return false;
        }
        frame_crc = crc_byte(frame_crc, byte);
        break;
    default: {
        const unsigned offset = frame_position - 5u;
        if (offset < frame_length) {
            frame_payload[offset] = byte;
            frame_crc = crc_byte(frame_crc, byte);
        } else if (offset == frame_length) {
            frame_crc_low = byte;
        } else {
            frame_position = 0;
            return frame_crc == (uint16_t)(frame_crc_low | ((uint16_t)byte << 8));
        }
        break;
    }
    }
    ++frame_position;
    return false;
}

static bool poll_frame(void)
{
    for (unsigned i = 0; i < RX_LIMIT + 7u; ++i) {
        const uint32_t status = USART_SR;
        if (status & 0x0Fu) {
            (void)USART_DR;
            frame_position = 0;
        } else if (!(status & (1u << 5))) {
            break;
        } else if (receive_frame_byte((uint8_t)USART_DR)) {
            return true;
        }
    }
    return false;
}

static void log_unsolicited(uint8_t waiting_for)
{
    (void)waiting_for;
    if (frame_command == 0x91 && frame_length == 2) {
        TRACE(LOG_V3_EVENT, frame_payload[0], frame_payload[1], waiting_for);
    }
}

#ifdef AUTO_TRIAL
static void poll_unsolicited(void)
{
    if (poll_frame()) log_unsolicited(0);
}
#endif

#if defined(AUTO_TRIAL) && TRIAL_KEY2_SCAN
/* KEY2 uses the same USART3 parser as KEY1. Keep the bus until both the command
 * ACK and its asynchronous ID-1 terminal event have arrived. */
uint8_t key2_servo_exchange(uint8_t command, const uint8_t *data, uint8_t size,
                            bool interruptible, const uint8_t **reply, uint8_t *reason)
{
    const bool servo_command = command >= 0x32 && command <= 0x36;
    const uint16_t ack_length = command == 0x01 ? 28u : command == 0x3B ? 54u : 2u;
    const uint32_t event_timeout = command == 0x36 ? 6500u : 1000u;
    bool acknowledged = false;
    *reason = 0;
    while (poll_frame()) log_unsolicited(0);
    if (interruptible && stop_pressed()) return SERVO_CANCELLED;
    send_frame(command, data, size);
    uint32_t began = ticks;
    while (ticks - began < (acknowledged ? event_timeout : RESPONSE_TIMEOUT_MS)) {
        if (interruptible && stop_pressed()) return SERVO_CANCELLED;
        if (!poll_frame()) continue;
        if (frame_command == command && !acknowledged) {
            if (frame_length == 2 && frame_payload[0] == 1) {
                *reason = frame_payload[1];
                return SERVO_REJECTED;
            }
            if (frame_length != ack_length || frame_payload[0] || frame_payload[1]) return SERVO_BAD_REPLY;
            if (!servo_command) {
                *reply = frame_payload;
                return SERVO_OK;
            }
            acknowledged = true;
            began = ticks;
        } else if (acknowledged && frame_command == 0x93 && frame_length == 25 &&
                   frame_payload[0] == command && frame_payload[4] == data[0]) {
            /* The board emits 8 as soon as it accepts a move, then 12 at its endpoint. */
            if (frame_payload[1] == 1 || (command == 0x36 && frame_payload[1] == 8)) continue;
            *reply = frame_payload;
            *reason = frame_payload[1];
            return SERVO_OK;
        } else {
            log_unsolicited(command);
        }
    }
    return acknowledged ? SERVO_EVENT_TIMEOUT : SERVO_ACK_TIMEOUT;
}

/* A cancelled position command may still occupy the base servo service. */
void key2_servo_cleanup_delay(void)
{
    const uint32_t began = ticks;
    while (ticks - began < 150u) poll_unsolicited();
}
#endif

static bool request(uint8_t command, const uint8_t *data, uint8_t size,
                    uint16_t expected, bool interruptible)
{
    if (interruptible && stop_pressed()) {
        TRACE(LOG_V3_STOP_KEY, command, keys(), 0);
        return false;
    }
    send_frame(command, data, size);
    const uint32_t start = ticks;
    while (ticks - start < RESPONSE_TIMEOUT_MS && (!interruptible || !stop_pressed())) {
        if (!poll_frame()) continue;
        if (frame_command != command) {
            log_unsolicited(command);
            continue;
        }
        if (frame_length >= 2 && frame_payload[0] == 1) {
            TRACE(LOG_V3_REJECT, command, frame_payload[1], frame_length);
            return false;
        }
        if (frame_length != expected || frame_length < 2 || frame_payload[0] != 0 || frame_payload[1] != 0) {
            TRACE(LOG_V3_BAD_REPLY, command, frame_length, expected);
            return false;
        }
        for (uint16_t i = 0; i < frame_length; ++i) rx[i] = frame_payload[i];
        if (command != 0x10 && command != 0x3B && command != 0x49) {
            TRACE(LOG_V3_OK, command, frame_length, 0);
        }
        return true;
    }
    if (interruptible && stop_pressed()) {
        TRACE(LOG_V3_STOP_KEY, command, keys(), 0);
    } else {
        TRACE(LOG_V3_TIMEOUT, command, ticks - start, USART_SR);
    }
    return false;
}

#ifndef AUTO_TRIAL
static bool stopped(bool interruptible)
{
    return request(0x3B, 0, 0, 54, interruptible) &&
           !(get16(rx + 6) & 1u) && get32(rx + 14) == 0 &&
           get32(rx + 18) == 0 && get32(rx + 22) == 0;
}

static bool check_chassis(void)
{
    return request(0x01, 0, 0, 28, true) && rx[2] == 3 &&
           request(0x37, 0, 0, 22, true) && (get32(rx + 18) & (1u << 8)) &&
           request(0x0E, 0, 0, 95, true) && rx[18] == 1 &&
           request(0x3C, 0, 0, 59, true) && rx[2] == 1 &&
           get32(rx + 3) >= COURSE_SPEED_MM_S * 10u &&
           request(0x06, 0, 0, 2, true) && stopped(true) &&
           !(get16(rx + 6) & (1u << 8));
}

static bool upload(const Route *route)
{
    uint8_t begin[5];
    put16(begin, TASK_ID);
    put16(begin + 2, route->count);
    begin[4] = 2; /* All points relative to the same initial chassis pose. */
    if (!request(0x50, begin, sizeof begin, 2, true)) {
        return false;
    }
    uint8_t move[36] = {0};
    put16(move, TASK_ID);
    move[18] = 1; /* Straight, fixed heading, stop at the end of each segment. */
    put32(move + 19, COURSE_SPEED_MM_S * 10u);
    put32(move + 23, COURSE_SPEED_MM_S * 10u);
    for (uint16_t i = 0; i < route->count; ++i) {
        put16(move + 2, i);
        put32(move + 4, (uint32_t)(route->points[i].forward_mm * 10));
        put32(move + 8, (uint32_t)(route->points[i].left_mm * 10));
        if (!request(0x51, move, sizeof move, 2, true)) {
            return false;
        }
    }
    return request(0x53, begin, 2, 2, true);
}

static bool wait_task(const Route *route, bool running)
{
    uint8_t id[2];
    put16(id, TASK_ID);
    const uint32_t start = ticks;
    const uint32_t timeout = running ? route->timeout_ms : 8000u;
    while ((uint32_t)(ticks - start) < timeout) {
        if (!request(0x55, id, sizeof id, 32, true) || get16(rx + 2) != TASK_ID ||
            get16(rx + 8) != route->count || get16(rx + 10) != route->count) {
            return false;
        }
        const uint8_t state = rx[4];
        if (!running && state == 3) {
            return true;
        }
        if (running && state == 5) {
            return get16(rx + 12) == route->count;
        }
        if (running) {
            if (state != 4 || !request(0x09, 0, 0, 2, true)) {
                return false;
            }
        } else if (state != 1 && state != 2) {
            return false;
        }
        if (!wait_ms(80)) {
            return false;
        }
    }
    return false;
}

static void run(const Route *route)
{
    led(BLUE | GREEN);
    if (!check_chassis() || !upload(route) || !wait_task(route, false)) {
        led(RED);
        return;
    }
    uint8_t start[3];
    put16(start, TASK_ID);
    start[2] = 1;
    const bool finished = request(0x54, start, sizeof start, 2, true) && wait_task(route, true);
    bool stationary = false;
    if (request(0x06, 0, 0, 2, false)) {
        const uint32_t stop_time = ticks;
        do {
            stationary = stopped(false);
        } while (!stationary && (uint32_t)(ticks - stop_time) < 1000u);
    }
    led(finished && stationary ? GREEN : RED);
}

static void app(void)
{
    hardware_init();
    bool armed = false;
    bool full = false;
    led(BLUE);
    while (true) {
        const uint32_t pressed = keys();
        if (pressed == 0) {
            armed = true;
            continue;
        }
        if (!armed || !wait_ms(35) || keys() != pressed) {
            continue;
        }
        armed = false;
        if (pressed == (1u << 2)) {
            full = !full;
            led(full ? RED | BLUE : BLUE);
        } else if (pressed == 1u || pressed == 2u) {
            run(&ROUTES[(full ? 2u : 0u) + (pressed == 2u)]);
            for (;;) { } /* One launch per reset, including a failed launch. */
        }
    }
}
#else
static uint32_t clock_ms(void)
{
    poll_unsolicited();
    return ticks;
}

#if TRIAL_FIRST_LEG_TEST || TRIAL_TO_CENTER || TRIAL_FULL_ROUTE || TRIAL_KEY1_FIELD
static void wait_for_key1_restart(void)
{
    const uint32_t debounce_ms = 30u;
    uint32_t changed_at = ticks;
#if TRIAL_KEY2_SCAN
    uint32_t last = keys();
    bool armed = false;
    for (;;) {
        poll_unsolicited();
        const uint32_t pressed = keys(), now = ticks;
        if ((CORE_DHCSR & 1u) || (pressed && pressed != KEY_RESTART && pressed != KEY_SCAN)) {
            armed = false;
            changed_at = now;
        } else if (pressed != last) {
            changed_at = now;
        } else if (now - changed_at >= debounce_ms) {
            if (!pressed) armed = true;
            if (armed && pressed == KEY_RESTART) return;
            if (armed && pressed == KEY_SCAN) {
                armed = false;
                led(BLUE | GREEN);
                const bool success = key2_field_scan(clock_ms, stop_pressed);
                led(success ? GREEN : RED);
                last = keys();
                changed_at = ticks;
                continue;
            }
        }
        last = pressed;
    }
#else
    bool was_down = (keys() & KEY_RESTART) != 0;
    bool released = false;
    for (;;) {
        poll_unsolicited();
        const uint32_t pressed = keys(), now = ticks;
        const bool down = (pressed & KEY_RESTART) != 0;
        if ((pressed & KEY_STOP) || (CORE_DHCSR & 1u)) {
            released = false;
            changed_at = now;
        } else if (down != was_down) {
            changed_at = now;
        } else if (now - changed_at >= debounce_ms) {
            if (down && released) return;
            if (!down) released = true;
        }
        was_down = down;
    }
#endif
}
#endif

static void app(void)
{
    const uint32_t reset = RCC_CSR;
    RCC_CSR |= 1u << 24; /* Clear sticky flags so a later warm reset does not arm the vehicle. */
    hardware_init();
    trial_log.version = TRIAL_LOG_VERSION;
    trial_log.capacity = TRIAL_LOG_CAPACITY;
    trial_log.magic = TRIAL_LOG_MAGIC;
    const uint32_t initial_keys = keys(), debug = CORE_DHCSR;
    const bool empty = !TRIAL_KEY1_FIELD && (TRIAL_EMPTY_DEFAULT || (initial_keys & 1u) != 0);
    TRACE(LOG_BOOT, (uint16_t)initial_keys, reset, debug);
    TRACE(LOG_MODE, empty, CHASSIS_BAUD, TRIAL_BOOT_MS);
    led(empty ? RED | BLUE : BLUE);
    const bool power_on = (reset & (1u << 27)) && !(reset & ((1u << 28) | (1u << 29) | (1u << 30)));
    if (!power_on) {
        TRACE(LOG_BOOT_BLOCKED, BOOT_NOT_COLD, 0, 0);
        led(RED);
    } else if ((debug & 1u) || (CORE_DHCSR & 1u)) {
        TRACE(LOG_BOOT_BLOCKED, BOOT_DEBUGGER, 0, 0);
        led(RED);
    } else if (!wait_ms(TRIAL_BOOT_MS)) {
        TRACE(LOG_BOOT_BLOCKED, BOOT_SW5, 0, 0);
        led(RED);
    } else if (CORE_DHCSR & 1u) {
        TRACE(LOG_BOOT_BLOCKED, BOOT_DEBUGGER, 0, 0);
        led(RED);
    } else {
        const TrialControl control = {clock_ms, stop_pressed, request, rx};
        TRACE(LOG_BOOT_READY, 0, 0, 0);
#if TRIAL_TO_CENTER || TRIAL_FULL_ROUTE || TRIAL_KEY1_FIELD
        led(BLUE);
        wait_for_key1_restart();
        TRACE(LOG_KEY1_RESTART, 1, 0, 0);
#endif
        do {
            led(BLUE | GREEN);
            const bool success = auto_trial_run(&control, empty);
#if TRIAL_KEY1_FIELD
            qr_close_window();
#endif
            TRACE(LOG_END, success, 0, 0);
            led(success ? GREEN : RED);
#if TRIAL_FIRST_LEG_TEST || TRIAL_TO_CENTER || TRIAL_FULL_ROUTE || TRIAL_KEY1_FIELD
            wait_for_key1_restart();
            TRACE(LOG_KEY1_RESTART, 1, 0, 0);
#endif
        } while (TRIAL_FIRST_LEG_TEST || TRIAL_TO_CENTER || TRIAL_FULL_ROUTE || TRIAL_KEY1_FIELD);
    }
    for (;;) { }
}
#endif

extern uint32_t _stack_top, _data_start, _data_end, _data_load, _bss_start, _bss_end;

void Reset_Handler(void)
{
    const uint32_t *source = &_data_load;
    for (uint32_t *out = &_data_start; out < &_data_end; ++out) {
        *out = *source++;
    }
    for (uint32_t *out = &_bss_start; out < &_bss_end; ++out) {
        *out = 0;
    }
    app();
    for (;;) { }
}

static void SysTick_Handler(void)
{
    ++ticks;
}

static void Fault_Handler(void)
{
#ifdef AUTO_TRIAL
    TRACE(LOG_CORE_FAULT, 0, REG(0xE000ED28u), REG(0xE000ED2Cu));
    led(RED);
#endif
    for (;;) { }
}

__attribute__((used, section(".vectors")))
const uintptr_t vector_table[] = {
    [0] = (uintptr_t)&_stack_top,
    [1] = (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)Fault_Handler, [3] = (uintptr_t)Fault_Handler,
    [4] = (uintptr_t)Fault_Handler, [5] = (uintptr_t)Fault_Handler,
    [6] = (uintptr_t)Fault_Handler, [11] = (uintptr_t)Fault_Handler,
    [12] = (uintptr_t)Fault_Handler, [14] = (uintptr_t)Fault_Handler,
    [15] = (uintptr_t)SysTick_Handler,
#if TRIAL_KEY1_FIELD
    [16 + QR_UART_IRQ] = (uintptr_t)qr_rx_irq,
#endif
};
