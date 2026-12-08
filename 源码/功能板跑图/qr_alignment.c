#include "qr_alignment.h"

/* The scanner connects to pin 1 (RX) and shares ground.
 * The TX pin stays undriven. USART3 and the U24 radar on UART5 are independent. */
#ifndef QR_REG
#define QR_REG(address) (*(volatile uint32_t *)(address))
#endif
#define RCC_AHB1ENR  QR_REG(0x40023830u)
#ifdef TRIAL_QR_CN8
#define QR_UART_BASE 0x40011400u /* CN8.1, USART6_RX on PC7 */
#define QR_UART_ENR  QR_REG(0x40023844u)
#define QR_UART_CLOCK (1u << 5)
#define QR_RX_PIN    7u
#define QR_GPIO_BASE 0x40020800u
#define QR_GPIO_CLOCK (1u << 2)
#define QR_RX_AF     8u
#define QR_BAUD      115200u
#else
#define QR_GPIO_BASE 0x40020000u
#define QR_GPIO_CLOCK 1u
#define QR_RX_AF     7u
#define QR_BAUD      9600u
#ifdef TRIAL_QR_CN4
#define QR_UART_BASE 0x40004400u /* CN4.1, USART2_RX on PA3 */
#define QR_UART_ENR  QR_REG(0x40023840u)
#define QR_UART_CLOCK (1u << 17)
#define QR_RX_PIN    3u
#else
#define QR_UART_BASE 0x40011000u /* CN2.1, USART1_RX on PA10 */
#define QR_UART_ENR  QR_REG(0x40023844u)
#define QR_UART_CLOCK (1u << 4)
#define QR_RX_PIN    10u
#endif
#endif
#define QR_GPIO_MODER QR_REG(QR_GPIO_BASE)
#define QR_GPIO_PUPDR QR_REG(QR_GPIO_BASE + 0x0Cu)
#define QR_GPIO_AFR  QR_REG(QR_GPIO_BASE + 0x20u + 4u * (QR_RX_PIN / 8u))
#define QR_RX_MODE_SHIFT (2u * QR_RX_PIN)
#define QR_RX_AF_SHIFT (4u * (QR_RX_PIN % 8u))
#define QR_UART_SR   QR_REG(QR_UART_BASE + 0x00u)
#define QR_UART_DR   QR_REG(QR_UART_BASE + 0x04u)
#define QR_UART_BRR  QR_REG(QR_UART_BASE + 0x08u)
#define QR_UART_CR1  QR_REG(QR_UART_BASE + 0x0Cu)
#define QR_UART_CR2  QR_REG(QR_UART_BASE + 0x10u)
#define QR_UART_CR3  QR_REG(QR_UART_BASE + 0x14u)
#define QR_IRQ_OFFSET (4u * (QR_UART_IRQ / 32u))
#define QR_IRQ_ENABLE QR_REG(0xE000E100u + QR_IRQ_OFFSET)
#define QR_IRQ_DISABLE QR_REG(0xE000E180u + QR_IRQ_OFFSET)
#define QR_IRQ_CLEAR QR_REG(0xE000E280u + QR_IRQ_OFFSET)
#define QR_UART_IRQ_BIT (1u << (QR_UART_IRQ % 32u))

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
    RCC_AHB1ENR |= QR_GPIO_CLOCK;
    QR_UART_ENR |= QR_UART_CLOCK;
    (void)QR_UART_ENR;
    QR_GPIO_AFR = (QR_GPIO_AFR & ~(15u << QR_RX_AF_SHIFT)) | (QR_RX_AF << QR_RX_AF_SHIFT);
    QR_GPIO_PUPDR = (QR_GPIO_PUPDR & ~(3u << QR_RX_MODE_SHIFT)) | (1u << QR_RX_MODE_SHIFT);
    QR_GPIO_MODER = (QR_GPIO_MODER & ~(3u << QR_RX_MODE_SHIFT)) | (2u << QR_RX_MODE_SHIFT);
    QR_UART_CR1 = 0;
    QR_UART_CR2 = 0;
    QR_UART_CR3 = 0;
    QR_UART_BRR = (16000000u + QR_BAUD / 2u) / QR_BAUD;
    (void)QR_UART_SR;
    (void)QR_UART_DR; /* Drop any byte or error left by a prior window. */
    QR_IRQ_CLEAR = QR_UART_IRQ_BIT;
    used = 0;
    discard = false;
    complete = false;
    active = true;
    QR_UART_CR1 = (1u << 13) | (1u << 5) | (1u << 2); /* UE, RXNEIE, RE. */
    QR_IRQ_ENABLE = QR_UART_IRQ_BIT;
}

void qr_close_window(void)
{
    if (!active) return;
    QR_IRQ_DISABLE = QR_UART_IRQ_BIT;
    QR_UART_CR1 = 0;
    QR_IRQ_CLEAR = QR_UART_IRQ_BIT;
    active = false;
    complete = false;
}

bool qr_task_ready(void)
{
    return active && complete;
}

void qr_rx_irq(void)
{
    const uint32_t status = QR_UART_SR;
    if (!(status & ((1u << 5) | 0x0Fu))) return;
    const uint8_t byte = (uint8_t)QR_UART_DR;
    if (!active || complete) return;
    if (status & 0x0Fu) {
        /* A UART error makes the entire current scan unreliable. */
        used = 0;
        discard = true;
    } else if (byte == '\r' || byte == '\n') {
        if (!discard && used == QR_TASK_SIZE - 1u && valid_task()) {
            received[used] = '\0';
            complete = true;
            QR_UART_CR1 = 0; /* Latch the first valid task until the caller takes it. */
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
