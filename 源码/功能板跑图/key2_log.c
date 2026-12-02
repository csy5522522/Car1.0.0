#include "key2_log.h"

#include <stddef.h>

/* STM32F407VE. Sectors 3 and 7 are excluded from the KEY2 firmware image. */
#define INTENT_BASE ((uintptr_t)0x0800c000u)
#define SECTOR7_BASE ((uintptr_t)0x08060000u)
#define LOG_BASE ((uintptr_t)0x0807c000u)
enum {
    INTENT_SECTOR_SIZE = 16 * 1024, SECTOR7_SIZE = 128 * 1024,
    SLOTS = 32, SLOT_SIZE = 512, EVENT_BASE = 12, EVENT_BYTES = 12, EVENTS = 12,
    SCAN_BASE = 160, SCAN_CRC = 440, SCAN_COMMIT = 444,
    FINAL_BASE = 448, FINAL_CRC = 504, FINAL_COMMIT = 508
};
enum { SCAN_HEADER = 20, OBSTACLE_BYTES = 9, FINAL_BYTES = 24 };
_Static_assert(SCAN_BASE + SCAN_HEADER + KEY2_RADAR_MAX_OBSTACLES * OBSTACLE_BYTES <= SCAN_CRC,
               "Radar result exceeds flash slot");
static const uint8_t signature[] = {0xfe, 'K', '2', '1'};
/* Final byte commits the intent with one bit. The rest of sector 3 stays FF. */
static const uint8_t rotate_intent[] = {
    0xfe,'K','E','Y','2','-','L','O','G','-','R','O','T','A','T','E',
    0x01,0x07,0x20,0x02,0x4b,0x32,0xa9,0x56,0x3c,0xc3,0x5a,0xa5,0x66,0x99,0xf0,0xfe
};
static const uint8_t scan_marker[] = {'S','C','A','N'}, end_marker[] = {'D','O','N','E'};
_Static_assert(KEY1_RAM_SLOT_BYTES == SLOT_SIZE, "RAM and flash scan formats must agree");
_Alignas(4) volatile uint8_t key1_ram_scan[KEY1_RAM_SLOT_BYTES];
static uintptr_t active;
static unsigned next_event;

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define FLASH_ACR REG32(0x40023c00u)
#define FLASH_KEYR REG32(0x40023c04u)
#define FLASH_SR REG32(0x40023c0cu)
#define FLASH_CR REG32(0x40023c10u)
#define FLASH_LOCK (1u << 31)
enum {
    FLASH_BUSY = 1u << 16, FLASH_ERRORS = 0xf2, FLASH_EOP = 1,
    FLASH_DCEN = 1u << 10, FLASH_DCRST = 1u << 12
};

static void put16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void put32(uint8_t *data, uint32_t value)
{
    put16(data, (uint16_t)value);
    put16(data + 2, (uint16_t)(value >> 16));
}

static uint32_t checksum(const uint8_t *data, unsigned count)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned n = 0; n < count; ++n) {
        crc ^= data[n];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static bool blank(uintptr_t address, unsigned length)
{
    while (length && (address & 3u)) {
        if (*(const volatile uint8_t *)address++ != 0xff) return false;
        --length;
    }
    while (length >= 4) {
        if (REG32(address) != UINT32_MAX) return false;
        address += 4;
        length -= 4;
    }
    while (length--) if (*(const volatile uint8_t *)address++ != 0xff) return false;
    return true;
}

static bool owned(uintptr_t address)
{
    const volatile uint8_t *p = (const volatile uint8_t *)address;
    /* The first write clears a single bit. A torn signature must be the
     * expected programmed prefix, a partly programmed byte, then all FF. */
    if (p[0] != signature[0]) return false;
    for (unsigned i = 1; i < sizeof(signature); ++i) {
        if (p[i] == signature[i]) continue;
        return (p[i] & signature[i]) == signature[i] &&
               blank(address + i + 1, SLOT_SIZE - i - 1);
    }
    /* The legacy format never writes these gaps, even on interrupted runs. */
    return blank(address + EVENT_BASE + EVENTS * EVENT_BYTES,
                 SCAN_BASE - EVENT_BASE - EVENTS * EVENT_BYTES)
        && blank(address + SCAN_BASE + SCAN_HEADER + KEY2_RADAR_MAX_OBSTACLES * OBSTACLE_BYTES,
                 SCAN_CRC - SCAN_BASE - SCAN_HEADER - KEY2_RADAR_MAX_OBSTACLES * OBSTACLE_BYTES)
        && blank(address + FINAL_BASE + FINAL_BYTES, FINAL_CRC - FINAL_BASE - FINAL_BYTES);
}

typedef struct { uint32_t cr, acr; } FlashSettings;

static bool open_flash(FlashSettings *saved)
{
    if (FLASH_SR & FLASH_BUSY) return false;
    saved->cr = FLASH_CR;
    if (saved->cr & ((1u << 16) | 7u)) return false; /* STRT, MER, SER, PG */
    if (saved->cr & FLASH_LOCK) {
        FLASH_KEYR = 0x45670123u;
        FLASH_KEYR = 0xcdef89abu;
        if (FLASH_CR & FLASH_LOCK) return false;
    }
    saved->acr = FLASH_ACR;
    if (saved->acr & FLASH_DCEN) {
        FLASH_ACR = saved->acr & ~FLASH_DCEN;
        FLASH_ACR = (saved->acr & ~FLASH_DCEN) | FLASH_DCRST;
        FLASH_ACR = saved->acr & ~FLASH_DCEN;
    }
    FLASH_SR = FLASH_ERRORS | FLASH_EOP;
    return true;
}

static void close_flash(const FlashSettings *saved)
{
    FLASH_CR = saved->cr;
    FLASH_SR = FLASH_ERRORS | FLASH_EOP;
    if (saved->acr & FLASH_DCEN) FLASH_ACR = saved->acr;
}

static bool program(uintptr_t address, const uint8_t *data, unsigned length)
{
    bool intent = address == INTENT_BASE && data == rotate_intent && length == sizeof(rotate_intent);
    bool in_slot = active && address >= active && address + length <= active + SLOT_SIZE;
    if (in_slot && active == (uintptr_t)key1_ram_scan) {
        if (!blank(address, length)) return false;
        for (unsigned i = 0; i < length; ++i)
            key1_ram_scan[address - active + i] = data[i];
        return true;
    }
    FlashSettings saved;
    if ((!intent && !in_slot) || !blank(address, length) || !open_flash(&saved)) return false;
    FLASH_CR = 1; /* PG, byte programming; valid throughout the MCU voltage range. */
    bool ok = true;
    for (unsigned i = 0; i < length; ++i) {
        if (data[i] == 0xff) continue;
        volatile uint8_t *to = (volatile uint8_t *)(address + i);
        *to = data[i];
        __asm volatile ("dsb" ::: "memory");
        while (FLASH_SR & FLASH_BUSY) {}
        if ((FLASH_SR & FLASH_ERRORS) || *to != data[i]) {
            ok = false;
            break;
        }
    }
    close_flash(&saved);
    return ok;
}

typedef enum { INTENT_EMPTY, INTENT_PARTIAL, INTENT_COMMITTED, INTENT_FOREIGN } IntentState;

static IntentState read_intent(void)
{
    if (!blank(INTENT_BASE + sizeof(rotate_intent), INTENT_SECTOR_SIZE - sizeof(rotate_intent)))
        return INTENT_FOREIGN;
    bool empty = true, exact = true;
    for (unsigned i = 0; i < sizeof(rotate_intent); ++i) {
        uint8_t byte = *(const volatile uint8_t *)(INTENT_BASE + i);
        /* Interrupted programming or erasing can leave any subset of the
         * intended zero bits. A zero outside that pattern is foreign. */
        if ((byte & rotate_intent[i]) != rotate_intent[i]) return INTENT_FOREIGN;
        if (byte != 0xff) empty = false;
        if (byte != rotate_intent[i]) exact = false;
    }
    if (empty) return INTENT_EMPTY;
    return exact ? INTENT_COMMITTED : INTENT_PARTIAL;
}

static bool erase_sector(unsigned sector)
{
    if (sector != 3 && sector != 7) return false;
    FlashSettings saved;
    if (!open_flash(&saved)) return false;
    uint32_t erase = 2u | (sector << 3); /* SER, SNB, PSIZE x8 */
    FLASH_CR = erase;
    FLASH_CR = erase | (1u << 16); /* STRT */
    __asm volatile ("dsb" ::: "memory");
    while (FLASH_SR & FLASH_BUSY) {}
    bool ok = !(FLASH_SR & FLASH_ERRORS);
    close_flash(&saved);
    if (!ok) return false;
    return sector == 3 ? blank(INTENT_BASE, INTENT_SECTOR_SIZE) : blank(SECTOR7_BASE, SECTOR7_SIZE);
}

/* 0 means foreign or non-contiguous data. One past the last slot means full. */
static uintptr_t next_slot(void)
{
    uintptr_t next = LOG_BASE + SLOTS * SLOT_SIZE;
    for (unsigned i = 0; i < SLOTS; ++i) {
        uintptr_t address = LOG_BASE + i * SLOT_SIZE;
        if (blank(address, SLOT_SIZE)) {
            if (address < next) next = address;
        } else if (next < address || !owned(address)) {
            return 0;
        }
    }
    return next;
}

static uintptr_t allocate_slot(bool allow_rotation)
{
    IntentState state = read_intent();
    if (!allow_rotation) {
        if (state == INTENT_EMPTY) {
            uintptr_t next = next_slot();
            if (next && next < LOG_BASE + SLOTS * SLOT_SIZE) return next;
        }
        /* KEY1 must not erase a full journal or resolve a previous rotation. */
        for (unsigned i = 0; i < SLOT_SIZE; ++i) key1_ram_scan[i] = 0xff;
        return (uintptr_t)key1_ram_scan;
    }
    if (state == INTENT_FOREIGN) return 0;
    if (state != INTENT_COMMITTED) {
        uintptr_t next = next_slot();
        if (!next) return 0;
        bool full = next == LOG_BASE + SLOTS * SLOT_SIZE;
        if (state == INTENT_EMPTY && !full) return next;
        if (!blank(SECTOR7_BASE, LOG_BASE - SECTOR7_BASE)) return 0;
        if (state == INTENT_PARTIAL) {
            /* A torn intent may be prepared while the old batch is full or
             * being cleared after sector 7 was verified empty. It cannot
             * authorize erasure of a partly filled batch. */
            if ((!full && next != LOG_BASE) || !erase_sector(3)) return 0;
            if (!full) return LOG_BASE;
        }
        if (!program(INTENT_BASE, rotate_intent, sizeof(rotate_intent))) return 0;
    }
    /* From here an independently committed intent proves ownership of the
     * old batch, including slots whose signatures a partial erase destroyed.
     * Clear the intent completely before any new batch record can exist. */
    if (!blank(SECTOR7_BASE, LOG_BASE - SECTOR7_BASE) || !erase_sector(7) || !erase_sector(3)) return 0;
    return LOG_BASE;
}

static bool begin(uint32_t start_ms, bool allow_rotation)
{
    if (active || (REG32(0xe0042000u) & 0xfffu) != 0x413u ||
        *(const volatile uint16_t *)(uintptr_t)0x1fff7a22u != 512u) return false;
    active = allocate_slot(allow_rotation);
    if (!active) return false;
    next_event = 0;
    uint8_t header[12];
    for (unsigned i = 0; i < sizeof(signature); ++i) header[i] = signature[i];
    put32(header + 4, start_ms);
    put32(header + 8, ~start_ms);
    if (program(active, header, sizeof(header))) {
        if (!allow_rotation && active != (uintptr_t)key1_ram_scan) key1_ram_scan[0] = 0;
        return true;
    }
    active = 0;
    return false;
}

bool key1_log_begin(uint32_t start_ms) { return begin(start_ms, false); }
bool key2_log_begin(uint32_t start_ms) { return begin(start_ms, true); }

bool key2_log_stage(Key2LogStage stage, uint32_t now_ms, int32_t value)
{
    if (!active || next_event >= EVENTS || stage < KEY2_LOG_SERVO_PREPARE ||
        stage > KEY2_LOG_SCAN_HOME_VERIFIED) return false;
    uintptr_t address = active + EVENT_BASE + EVENT_BYTES * next_event++;
    uint8_t event[EVENT_BYTES];
    put32(event, now_ms);
    put32(event + 4, (uint32_t)value);
    event[8] = (uint8_t)stage;
    put16(event + 9, (uint16_t)checksum(event, 9));
    event[11] = 0x5a; /* last byte commits this stage */
    return program(address, event, sizeof(event));
}

static bool commit(unsigned offset, const uint8_t *data, unsigned length,
                   unsigned crc_offset, unsigned marker_offset, const uint8_t marker[4])
{
    uint8_t crc[4];
    put32(crc, checksum(data, length));
    return program(active + offset, data, length) &&
           program(active + crc_offset, crc, sizeof(crc)) &&
           program(active + marker_offset, marker, 4);
}

bool key2_log_scan(Key2RadarError error, const Key2RadarResult *r)
{
    if (!active || !r || r->count > KEY2_RADAR_MAX_OBSTACLES) return false;
    uint8_t data[SCAN_HEADER + KEY2_RADAR_MAX_OBSTACLES * OBSTACLE_BYTES];
    put32(data, r->scan_sequence);
    put16(data + 4, r->detail);
    put16(data + 6, r->heading_q6);
    put16(data + 8, (uint16_t)r->pose_x_mm);
    put16(data + 10, (uint16_t)r->pose_y_mm);
    data[12] = r->zone;
    data[13] = r->firmware_major;
    data[14] = r->firmware_minor;
    data[15] = r->laps;
    data[16] = r->count;
    data[17] = (uint8_t)r->stop_confirmed;
    data[18] = (uint8_t)error;
    data[19] = r->remote_code;
    for (unsigned i = 0; i < r->count; ++i) {
        const Key2RadarObstacle *ob = &r->obstacles[i];
        uint8_t *p = data + SCAN_HEADER + OBSTACLE_BYTES * i;
        put16(p, (uint16_t)ob->x_mm);
        put16(p + 2, (uint16_t)ob->y_mm);
        p[4] = ob->grid;
        p[5] = ob->frame_hits;
        p[6] = ob->confidence;
        put16(p + 7, ob->point_count);
    }
    return commit(SCAN_BASE, data, SCAN_HEADER + OBSTACLE_BYTES * r->count,
                  SCAN_CRC, SCAN_COMMIT, scan_marker);
}

bool key2_log_finish(const Key2LogResult *r)
{
    if (!active || !r) return false;
    uint8_t data[FINAL_BYTES];
    put32(data, r->end_ms);
    put32(data + 4, (uint32_t)r->initial_position);
    put32(data + 8, (uint32_t)r->extended_position);
    put32(data + 12, (uint32_t)r->final_position);
    data[16] = r->outcome;
    data[17] = r->servo_failure;
    data[18] = r->restore_failure;
    data[19] = r->failed_command;
    data[20] = r->device_reason;
    data[21] = r->restore_command;
    data[22] = r->restore_reason;
    data[23] = (uint8_t)r->initial_torque;
    bool ok = commit(FINAL_BASE, data, sizeof(data), FINAL_CRC, FINAL_COMMIT, end_marker);
    active = 0;
    return ok;
}
