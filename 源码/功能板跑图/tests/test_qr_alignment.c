/* Host-side UART register model. Run with cc -std=c11 tests/test_qr_alignment.c. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t *register_at(uint32_t address);
#define QR_REG(address) (*register_at(address))
#include "../qr_alignment.c"

static uint32_t *register_at(uint32_t address)
{
    static uint32_t gpio[16], usart[16], rcc[32], nvic[128];
    if (address >= 0xE000E100u) return &nvic[(address - 0xE000E100u) / 4u];
    if (address >= 0x40023800u) return &rcc[(address - 0x40023800u) / 4u];
    if (address >= 0x40020000u) return &gpio[(address - 0x40020000u) / 4u];
    return &usart[(address - 0x40011000u) / 4u];
}

static void send_bytes(const char *s)
{
    for (; *s; ++s) {
        USART1_SR = 1u << 5;
        USART1_DR = (unsigned char)*s;
        qr_rx_irq();
    }
}

static uint32_t tick;
static bool stop;
static uint32_t qr_test_now(void) { return tick++; }
static bool qr_test_cancelled(void) { return stop; }

int main(void)
{
    const TrialControl control = {.now = qr_test_now, .cancelled = qr_test_cancelled};
    char task[QR_TASK_SIZE];
    /* Bytes from before the approach have no effect on the new task window. */
    send_bytes("156+123+516+231\r");
    tick = UINT32_MAX - 2u;
    assert(qr_wait_task(&control, 4u, task) == QR_TIMEOUT);
    assert(!task[0] && !qr_task_ready() && USART1_BRR == 1667u);
    assert(!(USART1_CR1 & (1u << 3))); /* Never transmit. */
    const char *invalid[] = {"", "56+123+516+231", "156-123+516+231", "116+123+516+231",
        "156+121+516+231", "156+123+514+231", "176+123+516+231", "156+123+516+234",
        "junk156+123+516+231", "156+123+516+231x"};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i) {
        send_bytes(invalid[i]);
        send_bytes("\r\n");
        assert(!qr_task_ready());
    }
    send_bytes("156+");
    qr_open_window(); /* repeated polling must preserve the partial code. */
    assert(qr_wait_task(&control, 4u, task) == QR_TIMEOUT);
    send_bytes("123+516+231");
    assert(!qr_task_ready()); /* terminator required */
    send_bytes("\r\n254+321+452+312\n");
    assert(qr_task_ready());
    assert(qr_wait_task(&control, 0, task) == QR_OK);
    assert(!strcmp(task, "156+123+516+231") && !qr_task_ready());

    qr_open_window();
    send_bytes("452+321+254+312");
    USART1_SR = (1u << 5) | 8u; /* deliberately overrun */
    USART1_DR = '0';
    qr_rx_irq();
    send_bytes("\r\n");
    assert(!qr_task_ready());
    send_bytes("452+321+254+312\n");
    assert(qr_wait_task(&control, 0, task) == QR_OK && !strcmp(task, "452+321+254+312"));

    qr_open_window();
    send_bytes("452+321+254+312\n");
    stop = true;
    assert(qr_wait_task(&control, 10u, task) == QR_CANCELLED && !qr_task_ready());
    stop = false;
    assert(qr_wait_task(&control, 2u, task) == QR_TIMEOUT && !task[0]);
    qr_close_window();
    puts("fresh QR, task grammar, UART error, timeout, cancellation and retry passed");
    return 0;
}
