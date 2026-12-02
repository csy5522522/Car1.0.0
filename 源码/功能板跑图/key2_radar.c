#include "key2_radar.h"

#include <stddef.h>

/* Function board PC12 (TX) and PD2 (RX) reach the radar on baseboard U24.
 * Use DMA1 stream 0 channel 4 so transmitting heartbeats cannot lose replies. */
#define REG(a) (*(volatile uint32_t *)(a))
#define RCC_AHB1ENR REG(0x40023830u)
#define RCC_APB1ENR REG(0x40023840u)
#define GPIOC 0x40020800u
#define GPIOD 0x40020c00u
#define UART_SR  REG(0x40005000u)
#define UART_DR  REG(0x40005004u)
#define UART_BRR REG(0x40005008u)
#define UART_CR1 REG(0x4000500cu)
#define UART_CR2 REG(0x40005010u)
#define UART_CR3 REG(0x40005014u)
#define DMA_LISR REG(0x40026000u)
#define DMA_LIFCR REG(0x40026008u)
#define DMA_CR REG(0x40026010u)
#define DMA_NDTR REG(0x40026014u)
#define DMA_PAR REG(0x40026018u)
#define DMA_M0AR REG(0x4002601cu)
#define DMA_FCR REG(0x40026024u)

enum { RX_CAPACITY = 1024, MAX_PAYLOAD = 224, RAW_CAPACITY = 235, ENCODED_CAPACITY = 236,
       AHB_CLOCKS = (1u << 21) | (1u << 3) | (1u << 2), UART_CLOCK = (1u << 20),
       DMA_ERRORS = 0x0du, DMA_WRAPPED = (1u << 5) };
enum { HELLO = 0x01, HEARTBEAT = 0x02, STOP = 0x04, SELECT_ZONE = 0x05,
       SCAN_ONCE = 0x07, READ_SAVED = 0x13, EVT_HELLO = 0x81, EVT_ACK = 0x82,
       EVT_STATE = 0x83, EVT_RESULT = 0x87, EVT_ERROR = 0x8A, EVT_GRID = 0x8D,
       EVT_SAVED = 0x8E, NODE = 1, ZONE = 1, HELLO_BYTES = 13 };

typedef struct { uint32_t mode, pull, alternate, type; } Pin;
typedef struct {
    uint32_t old_ahb, old_apb, brr, cr1, cr2, cr3;
    uint32_t dma_cr, dma_ndtr, dma_par, dma_m0ar, dma_fcr;
    Pin tx, rx;
} Hardware;

typedef struct {
    const Key2RadarHooks *hooks;
    Key2RadarResult *result;
    uint32_t last_heartbeat, dma_base, consumed;
    uint16_t tx_sequence;
    size_t encoded_size;
    bool discard, cancelled;
    uint8_t encoded[ENCODED_CAPACITY];
} Link;

typedef struct { uint8_t type; size_t size; uint8_t raw[RAW_CAPACITY]; } Event;
static volatile uint8_t dma_rx[RX_CAPACITY];

static uint32_t millis(const Link *link) { return link->hooks->millis(); }

static bool cancelled(Link *link)
{
    if (link->hooks->cancel()) link->cancelled = true;
    return link->cancelled;
}

static void report(Link *link, Key2RadarEvent event, uint32_t value)
{
    if (link->hooks->event) link->hooks->event(event, value);
}

static void replace_bits(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    *reg = (*reg & ~mask) | (value & mask);
}

static void configure_pin(uintptr_t gpio, unsigned pin, bool receive, Pin *old)
{
    unsigned pair = pin * 2u, nibble = (pin % 8u) * 4u;
    volatile uint32_t *af = &REG(gpio + 0x20u + 4u * (pin / 8u));
    old->mode = REG(gpio);
    old->pull = REG(gpio + 12u);
    old->alternate = *af;
    old->type = REG(gpio + 4u);
    replace_bits(af, 15u << nibble, 8u << nibble);
    replace_bits(&REG(gpio + 4u), 1u << pin, 0);
    replace_bits(&REG(gpio + 12u), 3u << pair, (uint32_t)receive << pair);
    replace_bits(&REG(gpio), 3u << pair, 2u << pair);
}

static void restore_pin(uintptr_t gpio, unsigned pin, const Pin *old)
{
    const unsigned pair = pin * 2u, nibble = (pin % 8u) * 4u;
    replace_bits(&REG(gpio), 3u << pair, old->mode);
    replace_bits(&REG(gpio + 12u), 3u << pair, old->pull);
    replace_bits(&REG(gpio + 4u), 1u << pin, old->type);
    replace_bits(&REG(gpio + 0x20u + 4u * (pin / 8u)), 15u << nibble, old->alternate);
}

static void restore_clocks(const Hardware *old)
{
    replace_bits(&RCC_APB1ENR, UART_CLOCK, old->old_apb);
    replace_bits(&RCC_AHB1ENR, AHB_CLOCKS, old->old_ahb);
}

static bool uart_open(Hardware *old)
{
    old->old_ahb = RCC_AHB1ENR;
    old->old_apb = RCC_APB1ENR;
    RCC_AHB1ENR |= AHB_CLOCKS;
    RCC_APB1ENR |= UART_CLOCK;
    (void)RCC_AHB1ENR;
    (void)RCC_APB1ENR;
    if ((DMA_CR & 1u) || (UART_CR1 & (1u << 13))) {
        restore_clocks(old);
        return false;
    }
    old->brr = UART_BRR;
    old->cr1 = UART_CR1;
    old->cr2 = UART_CR2;
    old->cr3 = UART_CR3;
    old->dma_cr = DMA_CR;
    old->dma_ndtr = DMA_NDTR;
    old->dma_par = DMA_PAR;
    old->dma_m0ar = DMA_M0AR;
    old->dma_fcr = DMA_FCR;
    configure_pin(GPIOC, 12, false, &old->tx);
    configure_pin(GPIOD, 2, true, &old->rx);
    UART_BRR = 139u; /* 16 MHz APB1, oversampling by 16. */
    UART_CR2 = 0;
    UART_CR3 = 0;
    (void)UART_SR;
    (void)UART_DR;
    DMA_LIFCR = 0x3du;
    DMA_FCR = 0;
    DMA_PAR = 0x40005004u;
    DMA_M0AR = (uint32_t)(uintptr_t)dma_rx;
    DMA_NDTR = RX_CAPACITY;
    DMA_CR = (4u << 25) | (1u << 10) | (1u << 8) | 1u;
    UART_CR3 = 1u << 6;
    UART_CR1 = (1u << 13) | (1u << 3) | (1u << 2);
    return true;
}

static bool uart_close(Link *link, const Hardware *old)
{
    UART_CR1 = 0;
    UART_CR3 = 0;
    DMA_CR &= ~1u;
    const uint32_t started = millis(link);
    while (DMA_CR & 1u) {
        if ((uint32_t)(millis(link) - started) >= 10u) return false;
    }
    DMA_LIFCR = 0x3du;
    DMA_CR = old->dma_cr;
    DMA_FCR = old->dma_fcr;
    DMA_NDTR = old->dma_ndtr;
    DMA_PAR = old->dma_par;
    DMA_M0AR = old->dma_m0ar;
    UART_BRR = old->brr;
    UART_CR2 = old->cr2;
    UART_CR3 = old->cr3;
    UART_CR1 = old->cr1;
    restore_pin(GPIOC, 12, &old->tx);
    restore_pin(GPIOD, 2, &old->rx);
    restore_clocks(old);
    return true;
}

static uint16_t read16(const uint8_t *data)
{
    return (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t read32(const uint8_t *data)
{
    return read16(data) | ((uint32_t)read16(data + 2) << 16);
}

static uint16_t crc16(const uint8_t *data, size_t size)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0));
        }
    }
    return crc;
}

static size_t command_frame(uint8_t *encoded, uint16_t sequence, uint8_t command,
                            uint8_t size, uint8_t argument)
{
    uint8_t raw[12] = {0x4C, 0x52, 6, NODE, command,
                       (uint8_t)sequence, (uint8_t)(sequence >> 8), size, 0, argument};
    uint16_t crc = crc16(raw, 9u + size);
    raw[9u + size] = (uint8_t)crc;
    raw[10u + size] = (uint8_t)(crc >> 8);
    size_t code_index = 0, output = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < 11u + size; ++i) {
        if (raw[i]) {
            encoded[output++] = raw[i];
            ++code;
        } else {
            encoded[code_index] = code;
            code_index = output++;
            code = 1;
        }
    }
    encoded[code_index] = code;
    encoded[output++] = 0;
    return output;
}

static bool decode_frame(Link *link, Event *event)
{
    size_t in = 0, out = 0;
    while (in < link->encoded_size) {
        uint8_t code = link->encoded[in++];
        size_t copy = (size_t)(code - 1u);
        if (!code || copy > link->encoded_size - in || copy > sizeof event->raw - out) return false;
        while (copy--) event->raw[out++] = link->encoded[in++];
        if (code < 255u && in < link->encoded_size) {
            if (out == sizeof event->raw) return false;
            event->raw[out++] = 0;
        }
    }
    if (out < 11 || event->raw[0] != 0x4C || event->raw[1] != 0x52 || event->raw[2] != 6 ||
        event->raw[3] != NODE) return false;
    event->type = event->raw[4];
    event->size = read16(event->raw + 7);
    return event->size <= MAX_PAYLOAD && event->size + 11u == out &&
           crc16(event->raw, out - 2u) == read16(event->raw + out - 2u);
}


static Key2RadarError send(Link *link, uint8_t command)
{
    uint8_t encoded[14];
    const bool zone = command == SELECT_ZONE;
    const size_t length = command_frame(encoded, link->tx_sequence++, command, zone, zone ? ZONE : 0);
    const uint32_t start = millis(link);
    for (size_t i = 0; i < length; ++i) {
        while (!(UART_SR & (1u << 7))) {
            if ((uint32_t)(millis(link) - start) >= 8u) return KEY2_RADAR_UART_ERROR;
        }
        UART_DR = encoded[i];
    }
    return KEY2_RADAR_OK;
}

static Key2RadarError next_event(Link *link, Event *event)
{
    event->type = 0;
    uint32_t flags, remaining;
    do {
        flags = DMA_LISR;
        remaining = DMA_NDTR;
    } while ((flags ^ DMA_LISR) & DMA_WRAPPED);
    if (flags & DMA_WRAPPED) {
        DMA_LIFCR = DMA_WRAPPED;
        link->dma_base += RX_CAPACITY;
    }
    uint32_t head = link->dma_base + ((RX_CAPACITY - remaining) % RX_CAPACITY);
    if ((UART_SR & 15u) || (flags & DMA_ERRORS) || head - link->consumed > RX_CAPACITY) {
        (void)UART_DR;
        DMA_LIFCR = DMA_ERRORS;
        link->consumed = head;
        link->encoded_size = 0;
        link->discard = true; /* Discard the damaged frame through its terminator. */
        return KEY2_RADAR_UART_ERROR;
    }
    while (link->consumed != head) {
        uint8_t byte = dma_rx[(link->consumed++) % RX_CAPACITY];
        if (byte == 0) {
            bool decoded = !link->discard && decode_frame(link, event);
            link->encoded_size = 0;
            link->discard = false;
            if (decoded) return KEY2_RADAR_OK;
            event->type = 0;
        } else if (link->encoded_size == sizeof link->encoded) {
            link->discard = true;
        } else if (!link->discard) {
            link->encoded[link->encoded_size++] = byte;
        }
    }
    return KEY2_RADAR_OK;
}

static Key2RadarError receive(Link *link, Event *event)
{
    if (cancelled(link)) return KEY2_RADAR_CANCELLED;
    const uint32_t now = millis(link);
    if ((uint32_t)(now - link->last_heartbeat) >= 500u) {
        link->last_heartbeat = now;
        if (send(link, HEARTBEAT) != KEY2_RADAR_OK) return KEY2_RADAR_UART_ERROR;
    }
    Key2RadarError error = next_event(link, event);
    if (error != KEY2_RADAR_OK) return error;
    const uint8_t *data = event->raw + 9;
    if (event->type == EVT_ERROR) {
        if (event->size != 3u) return KEY2_RADAR_BAD_RESULT;
        link->result->remote_code = data[0];
        link->result->detail = read16(data + 1);
        return KEY2_RADAR_REMOTE_ERROR;
    }
    if (event->type == EVT_ACK) {
        if (event->size != 2u) return KEY2_RADAR_BAD_RESULT;
        if (data[1]) {
            link->result->detail = ((uint16_t)data[0] << 8) | data[1];
            return KEY2_RADAR_REJECTED;
        }
    }
    return KEY2_RADAR_OK;
}

static Key2RadarError query(Link *link, uint8_t command, uint8_t expected,
                            uint8_t *out, size_t capacity, size_t *length)
{
    Event event;
    bool acknowledged = false, received = false;
    const uint32_t start = millis(link);
    uint32_t last_send = start;
    Key2RadarError error = send(link, command);
    while (error == KEY2_RADAR_OK && (uint32_t)(millis(link) - start) < 1500u) {
        const uint32_t now = millis(link);
        if (command == HELLO && !acknowledged && !received && (uint32_t)(now - last_send) >= 200u) {
            error = send(link, command);
            if (error != KEY2_RADAR_OK) return error;
            last_send = now;
        }
        error = receive(link, &event);
        if (error != KEY2_RADAR_OK) return error;
        const uint8_t *data = event.raw + 9;
        if (event.type == EVT_ACK && data[0] == command) acknowledged = true;
        if (event.type == expected) {
            if (event.size > capacity) return KEY2_RADAR_BAD_RESULT;
            for (size_t i = 0; i < event.size; ++i) out[i] = data[i];
            *length = event.size;
            received = true;
        }
        if (acknowledged && received) return KEY2_RADAR_OK;
    }
    link->result->detail = command;
    return error ? error : KEY2_RADAR_QUERY_TIMEOUT;
}

static bool stop_radar(Link *link)
{
    /* STOP is bounded and must be attempted even after cancellation. Retry once
     * so a damaged frame can re-synchronize before the second acknowledgement. */
    Event event;
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        if (send(link, STOP) != KEY2_RADAR_OK) continue;
        const uint32_t start = millis(link);
        while ((uint32_t)(millis(link) - start) < 250u) {
            (void)cancelled(link); /* Complete STOP, but inhibit the subsequent servo move. */
            if (next_event(link, &event) != KEY2_RADAR_OK) continue;
            const uint8_t *data = event.raw + 9;
            if (event.type == EVT_ACK && event.size == 2u && data[0] == STOP) return data[1] == 0;
            if (event.type == EVT_STATE && event.size == 5u && data[0] == 3u && !data[2]) return true;
        }
    }
    return false;
}

static bool version_valid(const uint8_t *info, size_t size)
{
    return size == HELLO_BYTES && info[0] == 1u && info[1] == 37u && info[2] == 6u &&
           info[3] <= 2u && info[10] <= 1u;
}

static bool pose_agrees(const Key2RadarResult *result, const uint8_t *pose)
{
    int x = (int16_t)read16(pose), y = (int16_t)read16(pose + 2);
    int heading = read16(pose + 4);
    if (x < 0 || x >= 2400 || y < 0 || y >= 2400 || heading >= 23040 ||
        result->pose_x_mm < 0 || result->pose_x_mm >= 2400 ||
        result->pose_y_mm < 0 || result->pose_y_mm >= 2400 || result->heading_q6 >= 23040u) return false;
    int dx = result->pose_x_mm - x, dy = result->pose_y_mm - y;
    int dh = (int)result->heading_q6 - heading;
    if (dh < 0) dh = -dh;
    return dx * dx + dy * dy <= 100 && (dh <= 64 || dh >= 23040 - 64);
}

static Key2RadarError query_hello(Link *link, uint8_t command, uint8_t info[HELLO_BYTES])
{
    size_t size = 0;
    Key2RadarError error = query(link, command, EVT_HELLO, info, HELLO_BYTES, &size);
    if (error != KEY2_RADAR_OK) return error;
    return version_valid(info, size) ? KEY2_RADAR_OK : KEY2_RADAR_VERSION;
}

static Key2RadarError confirm_idle(Link *link, uint8_t info[HELLO_BYTES])
{
    Key2RadarError error = query_hello(link, HELLO, info);
    if (error != KEY2_RADAR_OK) return error;
    Key2RadarResult *result = link->result;
    result->firmware_major = info[0];
    result->firmware_minor = info[1];
    report(link, KEY2_RADAR_LINK, ((uint32_t)info[0] << 8) | info[1]);

    if (info[10]) {
        if (!stop_radar(link)) return KEY2_RADAR_STOP_FAILED;
        error = query_hello(link, HELLO, info);
        if (error != KEY2_RADAR_OK) return error;
        if (info[10]) return KEY2_RADAR_STOP_FAILED;
    }
    return KEY2_RADAR_OK;
}

static Key2RadarError prepare_scan(Link *link, uint8_t info[HELLO_BYTES])
{
    if (info[3] != ZONE) {
        Key2RadarError error = query_hello(link, SELECT_ZONE, info);
        if (error != KEY2_RADAR_OK) return error;
    }
    if (info[3] != ZONE || info[10]) return KEY2_RADAR_POSE;
    Key2RadarResult *result = link->result;
    result->zone = info[3];
    result->pose_x_mm = (int16_t)read16(info + 4);
    result->pose_y_mm = (int16_t)read16(info + 6);
    result->heading_q6 = read16(info + 8);

    uint8_t saved[58];
    size_t size = 0;
    Key2RadarError error = query(link, READ_SAVED, EVT_SAVED, saved, sizeof saved, &size);
    if (error != KEY2_RADAR_OK) return error;
    if (size < 33u || size != 33u + saved[10] || saved[17] != 1u ||
        !pose_agrees(result, saved + 11)) return KEY2_RADAR_POSE;
    report(link, KEY2_RADAR_ZONE, result->zone);
    return KEY2_RADAR_OK;
}

typedef struct {
    bool ack, grid, result, locked, hello_pending, hello_ack, hello_data;
    bool progress_seen;
    uint8_t grid_count;
    uint32_t grid_sequence, result_sequence, progress_time, hello_time;
} Scan;

static Key2RadarError grid_event(Key2RadarResult *result, Scan *scan, const uint8_t *data, size_t n)
{
    if (scan->grid || n < 5u || data[4] > KEY2_RADAR_MAX_OBSTACLES ||
        n != 5u + data[4]) return KEY2_RADAR_BAD_RESULT;
    scan->grid_sequence = read32(data);
    scan->grid_count = data[4];
    for (unsigned i = 0; i < scan->grid_count; ++i) {
        uint8_t grid = data[5u + i];
        if (grid > 24u && grid != 255u) return KEY2_RADAR_BAD_RESULT;
        result->obstacles[i].grid = grid;
    }
    scan->grid = true;
    return KEY2_RADAR_OK;
}

static Key2RadarError result_event(Key2RadarResult *result, Scan *scan, const uint8_t *data, size_t n)
{
    if (scan->result || n < 8u || data[4] != KEY2_RADAR_LAPS || data[5] != 1u ||
        data[6] != 0u || data[7] > KEY2_RADAR_MAX_OBSTACLES ||
        n != 8u + 8u * data[7]) return KEY2_RADAR_BAD_RESULT;
    scan->result_sequence = read32(data);
    result->count = data[7];
    for (unsigned i = 0; i < result->count; ++i) {
        const uint8_t *point = data + 8u + 8u * i;
        Key2RadarObstacle *obstacle = &result->obstacles[i];
        obstacle->x_mm = (int16_t)read16(point);
        obstacle->y_mm = (int16_t)read16(point + 2);
        obstacle->frame_hits = point[4];
        obstacle->confidence = point[5];
        obstacle->point_count = read16(point + 6);
        if (obstacle->frame_hits > KEY2_RADAR_LAPS || obstacle->confidence > 100u)
            return KEY2_RADAR_BAD_RESULT;
    }
    scan->result = true;
    return KEY2_RADAR_OK;
}

static Key2RadarError scan_event(Link *link, Scan *scan, const Event *event, uint32_t now)
{
    const uint8_t *data = event->raw + 9;
    Key2RadarResult *result = link->result;
    if (event->type == EVT_ACK) {
        if (data[0] == HELLO && scan->hello_pending) scan->hello_ack = true;
        if (data[0] == SCAN_ONCE && !scan->ack) {
            scan->ack = true;
            report(link, KEY2_RADAR_STARTED, 1);
        }
    } else if (!scan->ack) {
        /* The v6 node acknowledges SCAN_ONCE before publishing its first lap. */
        return KEY2_RADAR_OK;
    } else if (event->type == EVT_HELLO && scan->hello_pending) {
        if (!version_valid(data, event->size) || data[3] != ZONE || !pose_agrees(result, data + 4))
            return KEY2_RADAR_POSE;
        scan->hello_data = true;
    } else if (event->type == EVT_STATE) {
        if (event->size != 5u || data[2] > 1u || data[3] > KEY2_RADAR_LAPS ||
            data[4] || data[0] == 3u) return KEY2_RADAR_BAD_RESULT;
        if ((data[0] == 1u || data[0] == 2u) && data[1] == 1u) {
            if (scan->progress_seen && data[3] < result->laps) return KEY2_RADAR_BAD_RESULT;
            if (!scan->progress_seen || data[3] > result->laps) {
                scan->progress_seen = true;
                result->laps = data[3];
                scan->progress_time = now;
                report(link, KEY2_RADAR_LAP, result->laps);
            }
        } else if (data[0] == 4u && (data[1] == 1u || data[1] == 4u)) {
            if (data[3] != KEY2_RADAR_LAPS || result->laps != KEY2_RADAR_LAPS)
                return KEY2_RADAR_BAD_RESULT;
            scan->locked = true;
        }
    } else if (result->laps == KEY2_RADAR_LAPS && event->type == EVT_GRID) {
        return grid_event(result, scan, data, event->size);
    } else if (result->laps == KEY2_RADAR_LAPS && event->type == EVT_RESULT) {
        return result_event(result, scan, data, event->size);
    }
    if (scan->hello_ack && scan->hello_data) scan->hello_pending = false;
    return KEY2_RADAR_OK;
}

static Key2RadarError collect(Link *link)
{
    uint32_t start = millis(link);
    Scan scan = {.progress_time = start, .hello_time = start};
    Key2RadarError error = send(link, SCAN_ONCE);
    Event event;
    while (error == KEY2_RADAR_OK) {
        uint32_t now = millis(link);
        if ((uint32_t)(now - start) >= 8000u) return KEY2_RADAR_SCAN_TIMEOUT;
        if ((uint32_t)(now - scan.progress_time) >= 3500u) return KEY2_RADAR_STALLED;
        if (!scan.ack && (uint32_t)(now - start) >= 1500u) {
            link->result->detail = SCAN_ONCE;
            return KEY2_RADAR_QUERY_TIMEOUT;
        }
        if ((uint32_t)(now - scan.hello_time) >= 2000u) {
            if (scan.hello_pending) {
                link->result->detail = HELLO;
                return KEY2_RADAR_QUERY_TIMEOUT;
            }
            error = send(link, HELLO);
            if (error != KEY2_RADAR_OK) break;
            scan.hello_time = now;
            scan.hello_pending = true;
            scan.hello_ack = scan.hello_data = false;
        }
        error = receive(link, &event);
        if (error != KEY2_RADAR_OK) break;
        error = scan_event(link, &scan, &event, now);
        if (error != KEY2_RADAR_OK) break;
        if (scan.result && scan.grid && (scan.result_sequence != scan.grid_sequence ||
                                        link->result->count != scan.grid_count))
            return KEY2_RADAR_BAD_RESULT;
        if (scan.ack && scan.result && scan.grid && scan.locked) {
            link->result->scan_sequence = scan.result_sequence;
            return KEY2_RADAR_OK;
        }
    }
    return error;
}

static Key2RadarError radar_session(const Key2RadarHooks *hooks, Key2RadarResult *result,
                                    bool scan_requested)
{
    if (!result) return KEY2_RADAR_INVALID_ARGUMENT;
    *result = (Key2RadarResult){0};
    if (!hooks || !hooks->millis || !hooks->cancel) return KEY2_RADAR_INVALID_ARGUMENT;
    if (hooks->cancel()) return KEY2_RADAR_CANCELLED;
    Hardware hardware;
    if (!uart_open(&hardware)) return KEY2_RADAR_BUSY;
    Link link = {.hooks = hooks, .result = result, .last_heartbeat = hooks->millis()};
    uint8_t info[HELLO_BYTES];
    Key2RadarError error = confirm_idle(&link, info);
    if (scan_requested) {
        if (error == KEY2_RADAR_OK) error = prepare_scan(&link, info);
        if (error == KEY2_RADAR_OK)
            error = cancelled(&link) ? KEY2_RADAR_CANCELLED : collect(&link);
        result->stop_confirmed = stop_radar(&link);
    } else {
        result->stop_confirmed = error == KEY2_RADAR_OK;
    }
    if (!uart_close(&link, &hardware) && error == KEY2_RADAR_OK) error = KEY2_RADAR_UART_ERROR;
    report(&link, KEY2_RADAR_STOPPED, result->stop_confirmed);
    if (!result->stop_confirmed && error == KEY2_RADAR_OK) error = KEY2_RADAR_STOP_FAILED;
    if (cancelled(&link)) error = KEY2_RADAR_CANCELLED;
    if (error != KEY2_RADAR_OK) {
        result->count = 0;
    } else if (hooks->obstacle) {
        for (uint8_t i = 0; i < result->count; ++i) hooks->obstacle(i, &result->obstacles[i]);
    }
    return error;
}

Key2RadarError key2_radar_ensure_idle(const Key2RadarHooks *hooks, Key2RadarResult *result)
{
    return radar_session(hooks, result, false);
}

Key2RadarError key2_radar_scan(const Key2RadarHooks *hooks, Key2RadarResult *result)
{
    return radar_session(hooks, result, true);
}

const char *key2_radar_error_name(Key2RadarError error)
{
    static const char *const names[] = {
        "ok", "cancelled", "uart5_or_dma_busy", "uart5_io", "command_timeout",
        "firmware_version", "zone1_pose", "command_rejected", "radar_error",
        "scan_stalled", "scan_timeout", "invalid_scan_result", "stop_unconfirmed",
        "invalid_argument"
    };
    if ((unsigned)error >= sizeof names / sizeof names[0]) return "unknown";
    return names[error];
}
