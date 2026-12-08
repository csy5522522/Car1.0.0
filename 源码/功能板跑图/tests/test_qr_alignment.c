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
    static uint32_t gpioa[16], gpioc[16], usart1[16], usart2[16], usart6[16], rcc[32], nvic[128];
    if (address >= 0xE000E100u) return &nvic[(address - 0xE000E100u) / 4u];
    if (address >= 0x40023800u) return &rcc[(address - 0x40023800u) / 4u];
    if (address >= 0x40020800u) return &gpioc[(address - 0x40020800u) / 4u];
    if (address >= 0x40020000u) return &gpioa[(address - 0x40020000u) / 4u];
    if (address >= 0x40011400u) return &usart6[(address - 0x40011400u) / 4u];
    if (address >= 0x40011000u) return &usart1[(address - 0x40011000u) / 4u];
    assert(address >= 0x40004400u && address < 0x40004440u);
    return &usart2[(address - 0x40004400u) / 4u];
}

static void send_bytes(const char *s)
{
    for (; *s; ++s) {
        QR_UART_SR = 1u << 5;
        QR_UART_DR = (unsigned char)*s;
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
    assert(!task[0] && !qr_task_ready());
#if defined(TRIAL_QR_CN8)
    assert(QR_REG(0x40023830u) == (1u << 2));
    assert(QR_REG(0x40023844u) == (1u << 5) && QR_REG(0x40023840u) == 0u);
    /* Only PC7 selects AF8. PC6 stays in reset input mode with no pull. */
    assert(QR_REG(0x40020820u) == (8u << 28) && QR_REG(0x40020824u) == 0u);
    assert(QR_REG(0x40020800u) == (2u << 14) && QR_REG(0x4002080Cu) == (1u << 14));
    assert(QR_REG(0x40011408u) == 139u && QR_REG(0x40011008u) == 0u && QR_REG(0x40004408u) == 0u);
    assert(QR_REG(0x4001140Cu) == ((1u << 13) | (1u << 5) | (1u << 2)));
    assert(QR_REG(0x40011410u) == 0u && QR_REG(0x40011414u) == 0u);
    assert(QR_REG(0xE000E108u) == (1u << 7) && QR_REG(0xE000E104u) == 0u);
#elif defined(TRIAL_QR_CN4)
    assert(QR_REG(0x40023840u) == (1u << 17) && QR_REG(0x40023844u) == 0u);
    assert(QR_REG(0x40020020u) == (7u << 12) && QR_REG(0x40020024u) == 0u);
    assert(QR_REG(0x40020000u) == (2u << 6) && QR_REG(0x4002000Cu) == (1u << 6));
    assert(QR_REG(0x40004408u) == 1667u && QR_REG(0x40011008u) == 0u);
    assert(QR_REG(0x4000440Cu) == ((1u << 13) | (1u << 5) | (1u << 2)));
    assert(QR_REG(0xE000E104u) == (1u << 6));
#else
    assert(QR_REG(0x40023844u) == (1u << 4) && QR_REG(0x40023840u) == 0u);
    assert(QR_REG(0x40020024u) == (7u << 8) && QR_REG(0x40020020u) == 0u);
    assert(QR_REG(0x40020000u) == (2u << 20) && QR_REG(0x4002000Cu) == (1u << 20));
    assert(QR_REG(0x40011008u) == 1667u && QR_REG(0x40004408u) == 0u);
    assert(QR_REG(0x4001100Cu) == ((1u << 13) | (1u << 5) | (1u << 2)));
    assert(QR_REG(0xE000E104u) == (1u << 5));
#endif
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
    assert(QR_IRQ_DISABLE == QR_IRQ_ENABLE && QR_IRQ_CLEAR == QR_IRQ_ENABLE && QR_UART_CR1 == 0u);
#ifdef TRIAL_QR_CN8
    assert(QR_REG(0xE000E188u) == (1u << 7) && QR_REG(0xE000E184u) == 0u);
    assert(QR_REG(0xE000E288u) == (1u << 7) && QR_REG(0xE000E284u) == 0u);
#endif

    qr_open_window();
    send_bytes("452+321+254+312");
    QR_UART_SR = (1u << 5) | 8u; /* deliberately overrun */
    QR_UART_DR = '0';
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
