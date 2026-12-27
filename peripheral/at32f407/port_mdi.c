/**
 * @file   port_mdi.c
 * @brief  AT32F407 MDI adapter — binds peripheral hardware to MDI objects
 *
 * USART2 with circular RX DMA and queued TX DMA.
 * GPIO wrappers for status LED.
 */

#include "mdi_hw.h"
#include "at32f403a_407.h"
#include "at32f403a_407_dma.h"
#include "mdi/legacy/mdi.h"
#include <stdbool.h>

#include "port_mdi.h"

/*============================================================================
 * AT32F407 USART2 adapter (optimized DMA-driven stream pattern)
 *===========================================================================*/
#define USART2_TX_BUFFER_SIZE  2048
#define USART2_RX_BUFFER_SIZE  256U
#define USART2_RX_HALF_SIZE    (USART2_RX_BUFFER_SIZE / 2U)

static const uint32_t s_wRxErrors = USART_ROERR_FLAG | USART_FERR_FLAG |
                                     USART_NERR_FLAG | USART_PERR_FLAG;

#define USART_TXFLAG_IDLE   0
#define USART_TXFLAG_BUSY   1

#define USART_DELAYTIME     5

static uint8_t s_chUsart2TxBuf[USART2_TX_BUFFER_SIZE];
static uint8_t s_chUsart2RxBuf[USART2_RX_BUFFER_SIZE];

/* DMA TX flat buffer and state */
static uint8_t s_chUsart2DmaTxBuf[512];
static volatile bool s_bTxDmaActive = false;

/* ---- GPIO wrappers ---- */

static int32_t at32_gpio_Set(void *pPriv, mdi_gpio_level_t eLevel)
{
    void **ap = (void **)pPriv;
    gpio_bits_write((gpio_type *)ap[0], (uint16_t)(uintptr_t)ap[1], (confirm_state)eLevel);
    return 0;
}

static int32_t at32_gpio_Toggle(void *pPriv)
{
    void **ap = (void **)pPriv;
    gpio_bits_toggle((gpio_type *)ap[0], (uint16_t)(uintptr_t)ap[1]);
    return 0;
}

static int32_t at32_gpio_Get_ActiveLow(void *pPriv)
{
    void **ap = (void **)pPriv;
    uint16_t hwPins = (uint16_t)(uintptr_t)ap[1];
    return ((gpio_type *)ap[0])->idt & hwPins ? MDI_GPIO_LOW : MDI_GPIO_HIGH;
}

/* ---- LED GPIO instance (active-low, PD13 = AT-START-F407 LED2) ---- */

static void *s_apvLedStatPriv[] = { GPIOD, (void *)(uintptr_t)GPIO_PINS_13 };
static mdi_gpio_t s_tLedStatus = {
    .pPriv = s_apvLedStatPriv, .fnSet = at32_gpio_Set,
    .fnGet = at32_gpio_Get_ActiveLow, .fnToggle = at32_gpio_Toggle,
};

/* ---- USART2 DMA & Ringbuffer logic ---- */

at32_usart_priv_t s_tUsart2Priv = { .ptUsart = NULL };

void at32_usart_dma_init(void)
{
    dma_init_type dma_init_struct;

    // Enable DMA1 clock
    crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);

    // 1. Configure DMA1 Channel 3 for USART2 RX
    dma_reset(DMA1_CHANNEL3);
    dma_default_para_init(&dma_init_struct);
    dma_init_struct.buffer_size = USART2_RX_BUFFER_SIZE;
    dma_init_struct.direction = DMA_DIR_PERIPHERAL_TO_MEMORY;
    dma_init_struct.memory_base_addr = (uint32_t)s_tUsart2Priv.pchRxBuf;
    dma_init_struct.memory_data_width = DMA_MEMORY_DATA_WIDTH_BYTE;
    dma_init_struct.memory_inc_enable = TRUE;
    dma_init_struct.peripheral_base_addr = (uint32_t)&USART2->dt;
    dma_init_struct.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_BYTE;
    dma_init_struct.peripheral_inc_enable = FALSE;
    dma_init_struct.priority = DMA_PRIORITY_HIGH;
    dma_init_struct.loop_mode_enable = TRUE; // Circular mode!
    dma_init(DMA1_CHANNEL3, &dma_init_struct);

    // Enable Half Transfer and Full Transfer interrupts for RX DMA
    dma_interrupt_enable(DMA1_CHANNEL3, DMA_HDT_INT, TRUE);
    dma_interrupt_enable(DMA1_CHANNEL3, DMA_FDT_INT, TRUE);

    // Configure flexible DMA channel for USART2 RX
    dma_flexible_config(DMA1, FLEX_CHANNEL3, DMA_FLEXIBLE_UART2_RX);

    // Enable DMA1 Channel 3 NVIC interrupt
    nvic_irq_enable(DMA1_Channel3_IRQn, 8, 1);

    // Enable DMA1 Channel 3
    dma_channel_enable(DMA1_CHANNEL3, TRUE);

    // 2. Configure DMA1 Channel 4 for USART2 TX
    dma_reset(DMA1_CHANNEL4);
    dma_default_para_init(&dma_init_struct);
    dma_init_struct.buffer_size = 0; // Will be set dynamically
    dma_init_struct.direction = DMA_DIR_MEMORY_TO_PERIPHERAL;
    dma_init_struct.memory_base_addr = (uint32_t)s_chUsart2DmaTxBuf;
    dma_init_struct.memory_data_width = DMA_MEMORY_DATA_WIDTH_BYTE;
    dma_init_struct.memory_inc_enable = TRUE;
    dma_init_struct.peripheral_base_addr = (uint32_t)&USART2->dt;
    dma_init_struct.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_BYTE;
    dma_init_struct.peripheral_inc_enable = FALSE;
    dma_init_struct.priority = DMA_PRIORITY_MEDIUM;
    dma_init_struct.loop_mode_enable = FALSE; // Normal mode
    dma_init(DMA1_CHANNEL4, &dma_init_struct);

    // Enable Full Transfer interrupt for TX DMA
    dma_interrupt_enable(DMA1_CHANNEL4, DMA_FDT_INT, TRUE);

    // Configure flexible DMA channel for USART2 TX
    dma_flexible_config(DMA1, FLEX_CHANNEL4, DMA_FLEXIBLE_UART2_TX);

    // Enable DMA1 Channel 4 NVIC interrupt
    nvic_irq_enable(DMA1_Channel4_IRQn, 8, 2);

    // Keep DMA1 Channel 4 disabled until we start transmitting
    dma_channel_enable(DMA1_CHANNEL4, FALSE);
}

/**
 * @brief Record one completed half without consuming DMA bytes.
 * @return None.
 * @note DMA1 channel 3 IRQ only. Coalesced events hide complete turns.
 */
void at32_usart_rx_dma_isr(void)
{
    at32_usart_priv_t *ptPriv = &s_tUsart2Priv;
    const uint32_t wEdges = DMA1_HDT3_FLAG | DMA1_FDT3_FLAG;
    const uint32_t wFlags = DMA1->sts & wEdges;
    const uint32_t wBase = ptPriv->wRxBoundary;
    const uint32_t wNext = wBase + USART2_RX_HALF_SIZE;
    const uint32_t wExpected = (wBase % USART2_RX_BUFFER_SIZE == 0U)
                             ? DMA1_HDT3_FLAG : DMA1_FDT3_FLAG;

    if (wFlags == 0U) {
        return;
    }
    /* A delayed W1C can hide a repeated edge. Its opposite stays set. */
    dma_flag_clear(wFlags);
    if (wFlags != wExpected || (DMA1->sts & wEdges) != 0U ||
        wNext - ptPriv->wRxRead >= USART2_RX_BUFFER_SIZE) {
        ptPriv->bRxLost = true;
    }
    ptPriv->wRxBoundary = wNext;
}

void at32_usart_tx_dma_start(void)
{
    nvic_irq_disable(DMA1_Channel4_IRQn);
    
    if (s_bTxDmaActive) {
        nvic_irq_enable(DMA1_Channel4_IRQn, 8, 2);
        return;
    }
    
    uint16_t hwCount = (uint16_t)mringbuf_GetUsed(&s_tUsart2Priv.tTxQueue);
    if (hwCount == 0) {
        nvic_irq_enable(DMA1_Channel4_IRQn, 8, 2);
        return;
    }
    
    if (hwCount > sizeof(s_chUsart2DmaTxBuf)) {
        hwCount = sizeof(s_chUsart2DmaTxBuf);
    }
    
    for (uint16_t i = 0; i < hwCount; i++) {
        mringbuf_Read(&s_tUsart2Priv.tTxQueue, &s_chUsart2DmaTxBuf[i]);
    }
    
    s_bTxDmaActive = true;
    
    dma_channel_enable(DMA1_CHANNEL4, FALSE);
    DMA1_CHANNEL4->dtcnt = hwCount;
    dma_channel_enable(DMA1_CHANNEL4, TRUE);
    
    nvic_irq_enable(DMA1_Channel4_IRQn, 8, 2);
}

void at32_usart_tx_dma_isr(void)
{
    s_bTxDmaActive = false;
    at32_usart_tx_dma_start();
}

void at32_usart2_init(void)
{
    if (s_tUsart2Priv.ptUsart != NULL) return;
    at32_usart_init(&s_tUsart2Priv, USART2,
                    s_chUsart2TxBuf, USART2_TX_BUFFER_SIZE,
                    s_chUsart2RxBuf, USART2_RX_BUFFER_SIZE);
    at32_usart_dma_init();
}

void at32_usart_init(at32_usart_priv_t *ptPriv,
                     usart_type *ptUsart,
                     uint8_t *pchTxBuf, uint32_t wTxBufSize,
                     uint8_t *pchRxBuf, uint32_t wRxBufSize)
{
    if (ptPriv == NULL || ptUsart == NULL || pchRxBuf == NULL ||
        wRxBufSize != USART2_RX_BUFFER_SIZE) {
        return;
    }
    ptPriv->ptUsart = ptUsart;
    mringbuf_Init(&ptPriv->tTxQueue, pchTxBuf, (uint16_t)wTxBufSize);
    ptPriv->chTXFlag = USART_TXFLAG_IDLE;
    ptPriv->pchRxBuf = pchRxBuf;
    ptPriv->wRxBoundary = 0U;
    ptPriv->wRxRead = 0U;
    ptPriv->bRxLost = false;
}

void at32_usart_timer_1ms(at32_usart_priv_t *ptPriv)
{
    (void)ptPriv;
}

static int32_t at32_stream_Write(void *pPriv, const uint8_t *pchData, uint32_t wLen)
{
    at32_usart_priv_t *ptPriv = (at32_usart_priv_t *)pPriv;
    if (NULL == ptPriv || NULL == ptPriv->ptUsart) return 0;

    uint32_t i;
    for (i = 0; i < wLen; i++) {
        if (mringbuf_Write(&ptPriv->tTxQueue, pchData[i]) == 0) {
            break;
        }
    }

    at32_usart_tx_dma_start();
    return i;
}

/**
 * @brief Snapshot committed bytes relative to the foreground cursor.
 * @param ptPriv USART2 state.
 * @return Available count, zero on a crossing, EIO on lost framing.
 * @note A pending IRQ owns the boundary. Retry on the next poll.
 */
static int32_t _at32_usart_RxPending(const at32_usart_priv_t *ptPriv)
{
    const uint32_t wBase = ptPriv->wRxBoundary;
    const uint16_t hwLeft = dma_data_number_get(DMA1_CHANNEL3);
    const uint32_t wFlags = DMA1->sts;
    const uint32_t wHalf = wFlags & (DMA1_HDT3_FLAG | DMA1_FDT3_FLAG);

    if (ptPriv->bRxLost || (wFlags & DMA1_DTERR3_FLAG) != 0U ||
        DMA1_CHANNEL3->ctrl_bit.chen == 0U) {
        return MDI_STATUS_EIO;
    }
    if (hwLeft > USART2_RX_BUFFER_SIZE ||
        wHalf == (DMA1_HDT3_FLAG | DMA1_FDT3_FLAG)) {
        return MDI_STATUS_EIO;
    }
    if (wBase != ptPriv->wRxBoundary || wHalf != 0U) {
        return 0;
    }

    /* Zero and the circular reload both designate slot zero. */
    const uint32_t wPos = (USART2_RX_BUFFER_SIZE - hwLeft) %
                          USART2_RX_BUFFER_SIZE;
    const uint32_t wOffset = wPos % USART2_RX_HALF_SIZE;
    const uint32_t wCount = wBase + wOffset - ptPriv->wRxRead;
    if (wPos - wOffset != wBase % USART2_RX_BUFFER_SIZE ||
        wCount >= USART2_RX_BUFFER_SIZE) {
        return MDI_STATUS_EIO;
    }
    return (int32_t)wCount;
}

/**
 * @brief Drop the entire failed snapshot, including any old delimiter.
 * @param ptPriv USART2 state.
 * @return None.
 * @note Stop only RX DMA. A delayed stop keeps loss latched for retry.
 */
static void _at32_usart_DiscardRx(at32_usart_priv_t *ptPriv)
{
    ptPriv->bRxLost = true;
    dma_channel_enable(DMA1_CHANNEL3, FALSE);
    if (DMA1_CHANNEL3->ctrl_bit.chen != 0U) {
        return;
    }
    dma_flag_clear(DMA1_GL3_FLAG);
    ptPriv->wRxBoundary = 0U;
    ptPriv->wRxRead = 0U;
    dma_data_number_set(DMA1_CHANNEL3, USART2_RX_BUFFER_SIZE);
    /* Leave any new error latched if it preempts the rearm. */
    ptPriv->bRxLost = false;
    (void)ptPriv->ptUsart->sts;
    (void)usart_data_receive(ptPriv->ptUsart);
    dma_channel_enable(DMA1_CHANNEL3, TRUE);
}

/**
 * @brief Consume one bounded snapshot directly from circular RX DMA.
 * @param pPriv USART2 state.
 * @param pchBuf Destination. Ignore its contents on a nonpositive result.
 * @param wLen Byte limit.
 * @return Read count or EIO if any bytes might have been lost.
 * @note Validate again after copying in case DMA overtook the reader.
 */
static int32_t at32_stream_Read(void *pPriv, uint8_t *pchBuf, uint32_t wLen)
{
    at32_usart_priv_t *ptPriv = (at32_usart_priv_t *)pPriv;
    uint32_t wCount = 0U;

    if (ptPriv == NULL || ptPriv->ptUsart == NULL ||
        pchBuf == NULL || wLen == 0U) {
        return 0;
    }
    int32_t nReady = _at32_usart_RxPending(ptPriv);
    if (nReady > 0) {
        const uint32_t wStart = ptPriv->wRxRead;
        wCount = (uint32_t)nReady < wLen ? (uint32_t)nReady : wLen;
        for (uint32_t wIndex = 0U; wIndex < wCount; ++wIndex) {
            const uint32_t wPos = (wStart + wIndex) % USART2_RX_BUFFER_SIZE;
            pchBuf[wIndex] = ptPriv->pchRxBuf[wPos];
        }
        nReady = _at32_usart_RxPending(ptPriv);
    }
    if (nReady == MDI_STATUS_EIO) {
        _at32_usart_DiscardRx(ptPriv);
        return MDI_STATUS_EIO;
    }
    if (nReady == 0) {
        return 0;
    }
    ptPriv->wRxRead += wCount;
    return (int32_t)wCount;
}

static int32_t at32_stream_IsBusy(void *pPriv)
{
    (void)pPriv;
    return s_bTxDmaActive ? 1 : 0;
}

static mdi_stream_t s_tStreamSerial = {
    .pPriv    = &s_tUsart2Priv,
    .fnWrite  = at32_stream_Write,
    .fnRead   = at32_stream_Read,
    .fnIsBusy = at32_stream_IsBusy,
};

/**
 * @brief Preserve an observed USART error for the next foreground read.
 * @param ptPriv USART2 state.
 * @return None.
 * @note With DMA running, only the error IRQ may start STS/DT clearing.
 */
void at32_usart_irq_handler(at32_usart_priv_t *ptPriv)
{
    if (ptPriv != NULL && ptPriv->ptUsart != NULL &&
        (ptPriv->ptUsart->sts & s_wRxErrors) != 0U) {
        ptPriv->bRxLost = true;
        (void)usart_data_receive(ptPriv->ptUsart);
    }
}

/*============================================================================
 * Global hardware resource pool
 *===========================================================================*/

const mdi_hardware_t HW = {
    .ptLedStatus = &s_tLedStatus,   /* PD13 — primary heartbeat LED */
    .ptSerial    = &s_tStreamSerial,
};
