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
#include "auto_log.h"
#include "auto_trial.h"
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

#ifdef AUTO_TRIAL
volatile TrialLog trial_log;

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

static uint16_t get16(const uint8_t *in)
{
    return (uint16_t)(in[0] | ((uint16_t)in[1] << 8));
}

#ifndef AUTO_TRIAL
static uint32_t get32(const uint8_t *in)
{
    return get16(in) | ((uint32_t)get16(in + 2) << 16);
}
#endif

static void transmit(uint8_t byte)
{
    while (!(USART_SR & (1u << 7))) { }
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

static bool receive_byte(uint8_t *byte, uint32_t start, bool interruptible)
{
    while ((uint32_t)(ticks - start) < RESPONSE_TIMEOUT_MS && (!interruptible || !stop_pressed())) {
        const uint32_t status = USART_SR;
        if (status & 0x0Fu) {
            (void)USART_DR;
        } else if (status & (1u << 5)) {
            *byte = (uint8_t)USART_DR;
            return true;
        }
    }
    return false;
}

static bool request(uint8_t command, const uint8_t *data, uint8_t size,
                    uint16_t expected, bool interruptible)
{
    if (interruptible && stop_pressed()) {
        TRACE(LOG_V3_STOP_KEY, command, keys(), 0);
        return false;
    }
    send_frame(command, data, size);
    const uint32_t start = ticks;
    bool saw_a5 = false;
    uint8_t byte;
    while (receive_byte(&byte, start, interruptible)) {
        if (!saw_a5 || byte != 0x5A) {
            saw_a5 = byte == 0xA5;
            continue;
        }
        saw_a5 = false;
        uint8_t header[3];
        for (unsigned i = 0; i < sizeof header; ++i) {
            if (!receive_byte(&header[i], start, interruptible)) {
                goto no_reply;
            }
        }
        const uint16_t length = get16(header + 1);
        if (length > RX_LIMIT) {
            continue;
        }
        uint16_t crc = crc_byte(crc_byte(crc_byte(0xFFFFu, header[0]), header[1]), header[2]);
        for (uint16_t i = 0; i < length; ++i) {
            if (!receive_byte(&rx[i], start, interruptible)) {
                goto no_reply;
            }
            crc = crc_byte(crc, rx[i]);
        }
        uint8_t trailer[2];
        if (!receive_byte(&trailer[0], start, interruptible) ||
            !receive_byte(&trailer[1], start, interruptible)) {
            goto no_reply;
        }
        if (header[0] == command && get16(trailer) == crc) {
            if (length >= 2 && rx[0] == 1) {
                TRACE(LOG_V3_REJECT, command, rx[1], length);
                return false;
            }
            if (length != expected || length < 2 || rx[0] != 0 || rx[1] != 0) {
                TRACE(LOG_V3_BAD_REPLY, command, length, expected);
                return false;
            }
            if (command != 0x10 && command != 0x3B && command != 0x49) {
                TRACE(LOG_V3_OK, command, length, 0);
            }
            return true;
        }
    }
no_reply:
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
    return ticks;
}

#if TRIAL_FIRST_LEG_TEST || TRIAL_TO_CENTER
static void wait_for_key1_restart(void)
{
    const uint32_t debounce_ms = 30u;
    uint32_t changed_at = ticks;
    bool was_down = (keys() & KEY_RESTART) != 0;
    bool released = false;
    for (;;) {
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
    const bool empty = TRIAL_EMPTY_DEFAULT || (initial_keys & 1u) != 0;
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
#if TRIAL_TO_CENTER
        led(BLUE);
        wait_for_key1_restart();
        TRACE(LOG_KEY1_RESTART, 1, 0, 0);
#endif
        do {
            led(BLUE | GREEN);
            const bool success = auto_trial_run(&control, empty);
            TRACE(LOG_END, success, 0, 0);
            led(success ? GREEN : RED);
#if TRIAL_FIRST_LEG_TEST || TRIAL_TO_CENTER
            wait_for_key1_restart();
            TRACE(LOG_KEY1_RESTART, 1, 0, 0);
#endif
        } while (TRIAL_FIRST_LEG_TEST || TRIAL_TO_CENTER);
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
const uintptr_t vector_table[16] = {
    [0] = (uintptr_t)&_stack_top,
    [1] = (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)Fault_Handler, [3] = (uintptr_t)Fault_Handler,
    [4] = (uintptr_t)Fault_Handler, [5] = (uintptr_t)Fault_Handler,
    [6] = (uintptr_t)Fault_Handler, [11] = (uintptr_t)Fault_Handler,
    [12] = (uintptr_t)Fault_Handler, [14] = (uintptr_t)Fault_Handler,
    [15] = (uintptr_t)SysTick_Handler,
};
