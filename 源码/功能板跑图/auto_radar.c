#include "auto_radar.h"
#include "auto_config.h"

/* CY-lidar01 protocol v6 over function-board CN4. USART2 uses PA2/PA3 AF7. */
#define REG(address) (*(volatile uint32_t *)(address))
#define RCC_AHB1ENR REG(0x40023830u)
#define RCC_APB1ENR REG(0x40023840u)
#define GPIOA_MODER REG(0x40020000u)
#define GPIOA_PUPDR REG(0x4002000Cu)
#define GPIOA_AFRL REG(0x40020020u)
#define UART_SR REG(0x40004400u)
#define UART_DR REG(0x40004404u)
#define UART_BRR REG(0x40004408u)
#define UART_CR1 REG(0x4000440Cu)
#define UART_CR2 REG(0x40004410u)
#define UART_CR3 REG(0x40004414u)
#define DMA_HISR REG(0x40026004u)
#define DMA_HIFCR REG(0x4002600Cu)
#define DMA_S5CR REG(0x40026088u)
#define DMA_S5NDTR REG(0x4002608Cu)
#define DMA_S5PAR REG(0x40026090u)
#define DMA_S5M0AR REG(0x40026094u)
#define DMA_S5FCR REG(0x4002609Cu)

enum { RX_CAPACITY = 512, MAX_PAYLOAD = 224, RAW_CAPACITY = 235, ENCODED_CAPACITY = 236 };
enum { HELLO = 0x01, HEARTBEAT = 0x02, STOP = 0x04, SELECT_ZONE = 0x05,
       SCAN_ONCE = 0x07, READ_SAVED = 0x13, EVT_HELLO = 0x81, EVT_ACK = 0x82,
       EVT_STATE = 0x83, EVT_RESULT = 0x87, EVT_ERROR = 0x8A, EVT_GRID = 0x8D,
       EVT_SAVED = 0x8E, ZONE = 1 };

static volatile uint8_t dma_rx[RX_CAPACITY];

typedef struct {
    uint32_t (*now)(void);
    bool (*cancelled)(void);
    uint32_t last_heartbeat;
    uint16_t tx_sequence, rx_tail;
    size_t encoded_size;
    bool discard, rx_failed;
    uint8_t encoded[ENCODED_CAPACITY];
} Link;

typedef struct { uint8_t type; size_t size; uint8_t raw[RAW_CAPACITY]; } Event;
typedef struct { int16_t x, y; uint16_t heading; } Pose;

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

static bool uart_init(Link *link)
{
    RCC_AHB1ENR |= (1u << 21) | 1u;
    RCC_APB1ENR |= 1u << 17;
    (void)RCC_AHB1ENR;
    (void)RCC_APB1ENR;
    UART_CR1 = 0;
    DMA_S5CR &= ~1u;
    const uint32_t start = link->now();
    while (DMA_S5CR & 1u) {
        if (link->cancelled() || (uint32_t)(link->now() - start) >= 10u) return false;
    }
    GPIOA_AFRL = (GPIOA_AFRL & ~0xFF00u) | 0x7700u;
    GPIOA_PUPDR &= ~0xF0u; /* External 4.7 kΩ pull-up to 3.3 V for radar open-drain TX. */
    GPIOA_MODER = (GPIOA_MODER & ~0xF0u) | 0xA0u;
    UART_BRR = 139u; /* 16 MHz APB1, 115200 baud, oversampling by 16. */
    UART_CR2 = 0;
    UART_CR3 = 0;
    (void)UART_SR;
    (void)UART_DR;
    DMA_HIFCR = 0xF40u;
    DMA_S5FCR = 0;
    DMA_S5PAR = 0x40004404u;
    DMA_S5M0AR = (uint32_t)(uintptr_t)dma_rx;
    DMA_S5NDTR = RX_CAPACITY;
    DMA_S5CR = (4u << 25) | (1u << 10) | (1u << 8) | 1u;
    UART_CR3 = 1u << 6; /* DMAR */
    UART_CR1 = (1u << 13) | (1u << 3) | (1u << 2);
    return true;
}

static size_t command_frame(uint8_t *encoded, uint16_t sequence, uint8_t command,
                            uint8_t size, uint8_t argument)
{
    uint8_t raw[12] = {0x4C, 0x52, 6, TRIAL_RADAR_NODE, command,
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

static bool send(Link *link, uint8_t command, uint8_t size, uint8_t argument)
{
    uint8_t encoded[14];
    size_t length = command_frame(encoded, link->tx_sequence++, command, size, argument);
    uint32_t start = link->now();
    for (size_t i = 0; i < length; ++i) {
        while (!(UART_SR & (1u << 7))) {
            if ((uint32_t)(link->now() - start) >= 8u) return false;
        }
        UART_DR = encoded[i];
    }
    return true;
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
        event->raw[3] != TRIAL_RADAR_NODE) return false;
    event->type = event->raw[4];
    event->size = read16(event->raw + 7);
    return event->size <= MAX_PAYLOAD && event->size + 11u == out &&
           crc16(event->raw, out - 2u) == read16(event->raw + out - 2u);
}

static bool next_event(Link *link, Event *event)
{
    if ((UART_SR & 0xFu) || (DMA_HISR & 0x340u)) {
        link->rx_failed = true;
        return false;
    }
    /* Snapshot the DMA producer so each call is bounded even in a busy stream. */
    const uint16_t head = (uint16_t)((RX_CAPACITY - DMA_S5NDTR) & (RX_CAPACITY - 1u));
    while (link->rx_tail != head) {
        const uint8_t byte = dma_rx[link->rx_tail];
        link->rx_tail = (uint16_t)((link->rx_tail + 1u) & (RX_CAPACITY - 1u));
        if (!byte) {
            bool decoded = !link->discard && decode_frame(link, event);
            link->discard = false;
            link->encoded_size = 0;
            if (decoded) return true;
        } else if (link->encoded_size == sizeof link->encoded) {
            link->discard = true;
        } else if (!link->discard) {
            link->encoded[link->encoded_size++] = byte;
        }
    }
    return false;
}

static bool heartbeat(Link *link)
{
    uint32_t now = link->now();
    if ((uint32_t)(now - link->last_heartbeat) < 500u) return true;
    link->last_heartbeat = now;
    return send(link, HEARTBEAT, 0, 0);
}

static bool stop(Link *link)
{
    if (!send(link, STOP, 0, 0)) return false;
    const uint32_t start = link->now();
    Event event;
    while (!link->rx_failed && (uint32_t)(link->now() - start) < 400u) {
        if (!next_event(link, &event)) continue;
        const uint8_t *data = event.raw + 9;
        if (event.type == EVT_ACK && event.size == 2u && data[0] == STOP) return data[1] == 0;
        if (event.type == EVT_STATE && event.size == 5u && data[0] == 3u && !data[2]) return true;
    }
    return false;
}

static bool query(Link *link, uint8_t command, uint8_t size, uint8_t argument,
                  uint8_t expected_type, uint8_t *response, size_t *response_size)
{
    if (!send(link, command, size, argument)) return false;
    bool ack = false, received = false;
    Event event;
    const uint32_t start = link->now();
    while (!link->cancelled() && !link->rx_failed && (uint32_t)(link->now() - start) < 1500u) {
        if (!heartbeat(link)) return false;
        if (!next_event(link, &event)) continue;
        const uint8_t *data = event.raw + 9;
        if (event.type == EVT_ERROR) return false;
        if (event.type == EVT_ACK && event.size == 2u && data[0] == command) {
            if (data[1]) return false;
            ack = true;
        } else if (event.type == expected_type) {
            if (event.size > *response_size) return false;
            for (size_t i = 0; i < event.size; ++i) response[i] = data[i];
            *response_size = event.size;
            received = true;
        }
        if (ack && received) return true;
    }
    return false;
}

static bool version_valid(const uint8_t *hello, size_t size)
{
    return size == 13u && hello[0] == 1u && hello[1] >= 35u && hello[1] <= 37u &&
           hello[2] == 6u && hello[3] <= 2u && hello[10] <= 1u;
}

static Pose pose_from(const uint8_t *data)
{
    return (Pose){(int16_t)read16(data), (int16_t)read16(data + 2), read16(data + 4)};
}

static bool pose_valid(Pose pose)
{
    return pose.x >= 0 && pose.x < 2400 && pose.y >= 0 && pose.y < 2400 && pose.heading < 23040u;
}

static bool poses_agree(Pose actual, Pose expected)
{
    const int32_t dx = actual.x - expected.x, dy = actual.y - expected.y;
    const unsigned heading = actual.heading > expected.heading ? actual.heading - expected.heading : expected.heading - actual.heading;
    return dx * dx + dy * dy <= 100 && (heading <= 64u || heading >= 23040u - 64u);
}

static bool verify_saved_pose(const uint8_t *saved, size_t size, Pose current)
{
    if (size < 33u || saved[17] != 1u || saved[9] > 1u || saved[10] > 25u ||
        size != 33u + saved[10] || (!saved[9] && saved[10])) return false;
    uint32_t grids = 0;
    for (size_t i = 33; i < size; ++i) {
        if (saved[i] > 24u || (grids & (1u << saved[i]))) return false;
        grids |= 1u << saved[i];
    }
    const Pose persisted = pose_from(saved + 11);
    if (!pose_valid(persisted) || !pose_valid(current) || !poses_agree(current, persisted)) return false;
    const Pose expected = {TRIAL_RADAR_POSE_X, TRIAL_RADAR_POSE_Y, TRIAL_RADAR_POSE_H};
    return !TRIAL_RADAR_POSE_REQUIRED || (pose_valid(expected) && poses_agree(current, expected));
}

static bool finish_result(const uint8_t *data, size_t length, uint8_t grid_count,
                          uint32_t grid_sequence, TrialObstacle *obstacles, size_t capacity)
{
    if (length < 8u || read32(data) != grid_sequence || data[4] != 14u || data[5] != 1u || data[6] ||
        data[7] != grid_count || grid_count > capacity || length != 8u + 8u * grid_count) return false;
#if TRIAL_RADAR_EXPECT_COUNT >= 0
    if (grid_count != TRIAL_RADAR_EXPECT_COUNT) return false;
#endif
    for (size_t i = 0; i < grid_count; ++i) {
        const uint8_t *point = data + 8u + 8u * i;
        const int32_t x = (int16_t)read16(point), y = (int16_t)read16(point + 2);
        const int32_t field_x = TRIAL_RADAR_A * x + TRIAL_RADAR_B * y + TRIAL_RADAR_TX;
        const int32_t field_y = TRIAL_RADAR_C * x + TRIAL_RADAR_D * y + TRIAL_RADAR_TY;
        if (point[4] > 14u || point[5] > 100u || x < 0 || x >= 2400 || y < 0 || y >= 2400 ||
            field_x < 0 || field_x >= 2400 || field_y < 0 || field_y >= 2400) return false;
        obstacles[i] = (TrialObstacle){(int16_t)field_x, (int16_t)field_y, 25u + TRIAL_RADAR_PAD_MM};
    }
    return true;
}

static bool collect_scan(Link *link, TrialObstacle *obstacles, size_t capacity, size_t *count)
{
    const uint32_t start = link->now();
    uint32_t last_progress = start, last_hello = start, grid_sequence = 0;
    uint8_t grid_count = 0;
    int progress = -1;
    bool accepted = false, have_grid = false, have_result = false, hello_pending = false, hello_seen = false;
    Event event;
    while (!link->cancelled() && !link->rx_failed) {
        const uint32_t now = link->now();
        if ((uint32_t)(now - start) >= 8000u || (uint32_t)(now - last_progress) >= 3500u ||
            (!accepted && (uint32_t)(now - start) >= 1500u) || !heartbeat(link)) return false;
        if ((uint32_t)(now - last_hello) >= 2000u) {
            if (hello_pending || !send(link, HELLO, 0, 0)) return false;
            last_hello = now;
            hello_pending = true;
            hello_seen = false;
        }
        if (!next_event(link, &event)) continue;
        const uint8_t *data = event.raw + 9;
        if (event.type == EVT_ERROR) return false;
        if (event.type == EVT_HELLO && hello_pending) {
            if (!version_valid(data, event.size) || data[3] != ZONE) return false;
            hello_seen = true;
        } else if (event.type == EVT_ACK && event.size == 2u) {
            if (data[0] == HELLO && hello_pending) {
                if (data[1] || !hello_seen) return false;
                hello_pending = false;
            } else if (data[0] == SCAN_ONCE) {
                if (data[1]) return false;
                accepted = true;
            }
        } else if (accepted && event.type == EVT_STATE && event.size == 5u) {
            if (data[2] > 1u || data[4] || data[3] > 14u || data[0] == 3u) return false;
            if (data[0] == 4u && (data[1] == 1u || data[1] == 4u)) {
                if (!have_result || progress != 14) return false;
                *count = grid_count;
                return true;
            }
            if ((data[0] == 1u || data[0] == 2u) && data[1] == 1u && data[3] > progress) {
                progress = data[3];
                last_progress = now;
            }
        } else if (accepted && event.type == EVT_GRID && progress == 14) {
            if (have_grid || event.size < 5u || data[4] > 25u || event.size != 5u + data[4]) return false;
            for (size_t i = 5; i < event.size; ++i) if (data[i] > 24u && data[i] != 255u) return false;
            grid_sequence = read32(data);
            grid_count = data[4];
            have_grid = true;
        } else if (accepted && event.type == EVT_RESULT && progress == 14) {
            if (!have_grid || have_result || !finish_result(data, event.size, grid_count, grid_sequence, obstacles, capacity)) return false;
            have_result = true;
        }
    }
    return false;
}

bool trial_radar_scan(TrialObstacle *obstacles, size_t capacity, size_t *count,
                      uint32_t (*now_ms)(void), bool (*cancelled)(void))
{
    if (!count) return false;
    *count = 0;
    if (!obstacles || !now_ms || !cancelled || cancelled() || TRIAL_RADAR_NODE < 1 ||
        TRIAL_RADAR_NODE > 254 || TRIAL_RADAR_PAD_MM > 200u) return false;
    if (TRIAL_RADAR_A * TRIAL_RADAR_A + TRIAL_RADAR_B * TRIAL_RADAR_B != 1 ||
        TRIAL_RADAR_C * TRIAL_RADAR_C + TRIAL_RADAR_D * TRIAL_RADAR_D != 1 ||
        TRIAL_RADAR_A * TRIAL_RADAR_C + TRIAL_RADAR_B * TRIAL_RADAR_D != 0) return false;
    Link link = {.now = now_ms, .cancelled = cancelled, .last_heartbeat = now_ms()};
    if (!uart_init(&link)) return false;
    uint8_t hello[13], saved[58];
    size_t hello_size = sizeof hello, saved_size = sizeof saved;
    if (!query(&link, HELLO, 0, 0, EVT_HELLO, hello, &hello_size) || !version_valid(hello, hello_size)) return false;
    if (hello[10] && !stop(&link)) return false;
    if (!query(&link, READ_SAVED, 0, 0, EVT_SAVED, saved, &saved_size)) return false;
    if (hello[3] != ZONE) {
        hello_size = sizeof hello;
        if (!query(&link, SELECT_ZONE, 1, ZONE, EVT_HELLO, hello, &hello_size) ||
            !version_valid(hello, hello_size) || hello[3] != ZONE || hello[10]) return false;
    }
    if (!verify_saved_pose(saved, saved_size, pose_from(hello + 4)) || cancelled()) return false;
    bool result = send(&link, SCAN_ONCE, 0, 0) && collect_scan(&link, obstacles, capacity, count);
    bool stopped = stop(&link);
    if (!result || !stopped || cancelled()) {
        *count = 0;
        return false;
    }
    return true;
}
