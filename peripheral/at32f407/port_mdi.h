#ifndef __PORT_MDI_H__
#define __PORT_MDI_H__

#include <stdbool.h>
#include "at32f403a_407.h"
#include "mringbuf.h"

typedef struct {
    usart_type *ptUsart;
    mringbuf_t tTxQueue;
    volatile uint8_t chTXFlag;
    volatile const uint8_t *pchRxBuf;
    volatile uint32_t wRxBoundary; /* Completed bytes at last DMA IRQ. */
    volatile uint32_t wRxRead;     /* Foreground consumer only. */
    volatile bool bRxLost;         /* IRQ sets, stopped RX clears. */
} at32_usart_priv_t;

/* Generic USART Handlers */
void at32_usart_init(at32_usart_priv_t *ptPriv,
                     usart_type *ptUsart,
                     uint8_t *pchTxBuf, uint32_t wTxBufSize,
                     uint8_t *pchRxBuf, uint32_t wRxBufSize);

void at32_usart_timer_1ms(at32_usart_priv_t *ptPriv);
void at32_usart_irq_handler(at32_usart_priv_t *ptPriv);
void at32_usart_rx_dma_isr(void);
void at32_usart_tx_dma_isr(void);

/* Instance Wrappers */
void at32_usart2_init(void);

#endif /* __PORT_MDI_H__ */
