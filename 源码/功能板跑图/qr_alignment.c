#include "qr_alignment.h"

/* CY-SCAN01 TX -> functional board CN2 pin 1 (PA10, USART1 RX), 9600 8N1.
 * CN2 pin 2 stays undriven. USART3 and UART5 are independent buses. */
#ifndef QR_REG
#define QR_REG(address) (*(volatile uint32_t *)(address))
#endif
#define RCC_AHB1ENR  QR_REG(0x40023830u)
#define RCC_APB2ENR  QR_REG(0x40023844u)
#define GPIOA_MODER  QR_REG(0x40020000u)
#define GPIOA_PUPDR  QR_REG(0x4002000Cu)
#define GPIOA_AFRH   QR_REG(0x40020024u)
#define USART1_SR    QR_REG(0x40011000u)
#define USART1_DR    QR_REG(0x40011004u)
#define USART1_BRR   QR_REG(0x40011008u)
#define USART1_CR1   QR_REG(0x4001100Cu)
#define USART1_CR2   QR_REG(0x40011010u)
#define USART1_CR3   QR_REG(0x40011014u)
#define NVIC_ISER1   QR_REG(0xE000E104u)
#define NVIC_ICER1   QR_REG(0xE000E184u)
#define NVIC_ICPR1   QR_REG(0xE000E284u)
#define USART1_IRQ_BIT (1u << (37u - 32u))

static volatile bool active, complete;
static volatile char received[QR_TASK_SIZE];
static unsigned used;
static bool discard;

/* Same task grammar as vision_robot.task.TaskCode. Each batch uses the same
 * three unique colors, and each group of ring IDs is a permutation of 123. */
static bool valid_task(void)
{
    unsigned colors[2];
    for (unsigned group = 0; group < 4; ++group) {
        unsigned mask = 0;
        const unsigned max_digit = (group & 1u) ? 3u : 6u;
        if (group && received[4u * group - 1u] != '+') return false;
        for (unsigned i = 0; i < 3u; ++i) {
            const unsigned digit = (unsigned char)received[4u * group + i];
            if (digit < '1' || digit > '0' + max_digit) return false;
            const unsigned bit = 1u << (digit - '1');
            if (mask & bit) return false;
            mask |= bit;
        }
        if (!(group & 1u)) colors[group / 2u] = mask;
    }
    return colors[0] == colors[1];
}

void qr_open_window(void)
{
    if (active) return;
    RCC_AHB1ENR |= 1u;
    RCC_APB2ENR |= 1u << 4;
    (void)RCC_APB2ENR;
    GPIOA_AFRH  = (GPIOA_AFRH & ~(15u << 8)) | (7u << 8);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~(3u << 20)) | (1u << 20);
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 20)) | (2u << 20);
    USART1_CR1 = 0;
    USART1_CR2 = 0;
    USART1_CR3 = 0;
    USART1_BRR = (16000000u + 4800u) / 9600u;
    (void)USART1_SR;
    (void)USART1_DR; /* Drop any byte or error left by a prior window. */
    NVIC_ICPR1 = USART1_IRQ_BIT;
    used = 0;
    discard = false;
    complete = false;
    active = true;
    USART1_CR1 = (1u << 13) | (1u << 5) | (1u << 2); /* UE, RXNEIE, RE. */
    NVIC_ISER1 = USART1_IRQ_BIT;
}

void qr_close_window(void)
{
    if (!active) return;
    NVIC_ICER1 = USART1_IRQ_BIT;
    USART1_CR1 = 0;
    NVIC_ICPR1 = USART1_IRQ_BIT;
    active = false;
    complete = false;
}

bool qr_task_ready(void)
{
    return active && complete;
}

void qr_rx_irq(void)
{
    const uint32_t status = USART1_SR;
    if (!(status & ((1u << 5) | 0x0Fu))) return;
    const uint8_t byte = (uint8_t)USART1_DR;
    if (!active || complete) return;
    if (status & 0x0Fu) {
        /* A UART error makes the entire current scan unreliable. */
        used = 0;
        discard = true;
    } else if (byte == '\r' || byte == '\n') {
        if (!discard && used == QR_TASK_SIZE - 1u && valid_task()) {
            received[used] = '\0';
            complete = true;
            USART1_CR1 = 0; /* Latch the first valid task until the caller takes it. */
        }
        used = 0;
        discard = false;
    } else if (!discard) {
        if (used < QR_TASK_SIZE - 1u) received[used++] = (char)byte;
        else discard = true;
    }
}

QrResult qr_wait_task(const TrialControl *control, uint32_t timeout_ms, char task[QR_TASK_SIZE])
{
    qr_open_window();
    const uint32_t start = control->now();
    task[0] = '\0';
    do {
        if (control->cancelled()) {
            qr_close_window();
            return QR_CANCELLED;
        }
        if (qr_task_ready()) {
            for (unsigned i = 0; i < QR_TASK_SIZE; ++i) task[i] = received[i];
            qr_close_window();
            return QR_OK;
        }
    } while ((uint32_t)(control->now() - start) < timeout_ms);
    return QR_TIMEOUT;
}
