#ifndef QR_ALIGNMENT_H
#define QR_ALIGNMENT_H

#include "auto_trial.h"

#define QR_TASK_SIZE 16u /* "156+123+516+231" and NUL. */

#if defined(TRIAL_QR_CN8)
#define QR_UART_IRQ 71u /* USART6 */
#elif defined(TRIAL_QR_CN4)
#define QR_UART_IRQ 38u /* USART2 */
#else
#define QR_UART_IRQ 37u /* USART1 */
#endif

typedef enum { QR_OK, QR_TIMEOUT, QR_CANCELLED } QrResult;

/* A single window covers the approach, stop and local search at the QR board. */
void qr_open_window(void);
bool qr_task_ready(void);
void qr_close_window(void);
void qr_rx_irq(void);

/* Timeout keeps this window and any incoming partial frame alive for the search. */
QrResult qr_wait_task(const TrialControl *control, uint32_t timeout_ms, char task[QR_TASK_SIZE]);

#endif
