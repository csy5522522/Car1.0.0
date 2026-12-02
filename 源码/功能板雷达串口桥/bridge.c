#include <stdbool.h>
#include <stdint.h>

#define REG32(address) (*(volatile uint32_t *)(address))
#define RCC_AHB1ENR REG32(0x40023830u)
#define RCC_APB1ENR REG32(0x40023840u)
#define GPIOA 0x40020000u
#define GPIOC 0x40020800u
#define GPIOD 0x40020C00u

typedef struct {
    volatile uint32_t sr, dr, brr, cr1, cr2, cr3;
} Uart;

#define USART2 ((Uart *)0x40004400u)
#define UART5  ((Uart *)0x40005000u)
enum {
    PARITY_ERROR = 1u, FRAME_ERROR = 2u, NOISE = 4u, OVERRUN = 8u,
    RX_READY = 1u << 5, TX_EMPTY = 1u << 7,
    UART_ENABLE_TX_RX = (1u << 13) | (1u << 3) | (1u << 2),
    BAUD = 115200u, APB1_CLOCK = 16000000u,
    QUEUE_SIZE = 4096u, QUEUE_MASK = QUEUE_SIZE - 1u,
};

typedef struct {
    uint8_t bytes[QUEUE_SIZE];
    uint16_t head, tail;
    /* Can be inspected with SWD. Never insert diagnostics into the byte stream. */
    volatile uint32_t hardware_overruns, bad_bytes, queue_drops;
} Queue;

static Queue to_radar, to_pc;

static void alternate_pin(uintptr_t port, unsigned pin, unsigned af, bool receive)
{
    const unsigned pair = pin * 2u;
    const unsigned nibble = (pin & 7u) * 4u;
    volatile uint32_t *afr = &REG32(port + 0x20u + (pin / 8u) * 4u);
    *afr = (*afr & ~(15u << nibble)) | (af << nibble);
    REG32(port + 4u) &= ~(1u << pin); /* push-pull TX */
    REG32(port + 12u) = (REG32(port + 12u) & ~(3u << pair)) |
                        ((receive ? 1u : 0u) << pair);
    REG32(port) = (REG32(port) & ~(3u << pair)) | (2u << pair);
}

static void uart_init(Uart *uart)
{
    uart->cr1 = 0;
    uart->cr2 = 0;
    uart->cr3 = 0;
    uart->brr = (APB1_CLOCK + BAUD / 2u) / BAUD;
    uart->cr1 = UART_ENABLE_TX_RX;
}

static void receive_byte(Uart *source, Queue *q)
{
    uint32_t status = source->sr;
    if (!(status & (RX_READY | OVERRUN | FRAME_ERROR | PARITY_ERROR | NOISE))) return;

    /* STM32F4 clears receive/error flags on the SR then DR read sequence. */
    uint8_t value = (uint8_t)source->dr;
    if (status & OVERRUN) ++q->hardware_overruns;
    if (status & (FRAME_ERROR | PARITY_ERROR | NOISE)) {
        ++q->bad_bytes;
        return;
    }
    if (!(status & RX_READY)) return;

    uint16_t next = (q->head + 1u) & QUEUE_MASK;
    if (next == q->tail) {
        ++q->queue_drops;
        return;
    }
    q->bytes[q->head] = value;
    q->head = next;
}

static void send_byte(Uart *destination, Queue *q)
{
    if (q->head == q->tail || !(destination->sr & TX_EMPTY)) return;
    destination->dr = q->bytes[q->tail];
    q->tail = (q->tail + 1u) & QUEUE_MASK;
}

extern uint32_t _stack_top, _data_start, _data_end, _data_load, _bss_start, _bss_end;

static void unexpected_interrupt(void)
{
    for (;;) {}
}

void Reset_Handler(void)
{
    uint32_t *src = &_data_load;
    for (uint32_t *p = &_data_start; p < &_data_end; ++p) *p = *src++;
    for (uint32_t *p = &_bss_start; p < &_bss_end; ++p) *p = 0;

    /* Cold reset: HSI 16 MHz, AHB/APB1 prescalers = 1. */
    RCC_AHB1ENR |= (1u << 0) | (1u << 2) | (1u << 3);
    RCC_APB1ENR |= (1u << 17) | (1u << 20);
    (void)RCC_APB1ENR;
    uart_init(USART2);
    uart_init(UART5);
    alternate_pin(GPIOA, 2, 7, false); /* CN4.2 host RX */
    alternate_pin(GPIOA, 3, 7, true);  /* CN4.1 host TX */
    alternate_pin(GPIOC, 12, 8, false); /* U24.4 radar RX */
    alternate_pin(GPIOD, 2, 8, true);   /* U24.3 radar TX */

    for (;;) {
        receive_byte(USART2, &to_radar);
        receive_byte(UART5, &to_pc);
        send_byte(UART5, &to_radar);
        send_byte(USART2, &to_pc);
    }
}

/* Cortex-M4 core vectors + all 82 external IRQs of the STM32F407. */
__attribute__((section(".vectors"), used))
const uintptr_t vectors[98] = {
    [0] = (uintptr_t)&_stack_top, [1] = (uintptr_t)Reset_Handler,
    [2 ... 97] = (uintptr_t)unexpected_interrupt,
};
