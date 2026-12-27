#include "mdi_hw.h"
#include "at32f421.h"

#include "port_mdi.h"

/*============================================================================
 * AT32F421 USART1 (RS232/Dwin) 适配
 *===========================================================================*/
#define USART1_TX_BUFFER_SIZE  256
#define USART1_RX_BUFFER_SIZE  256

#define USART_RXFLAG_IDLE   0
#define USART_RXFLAG_BUSY   1
#define USART_RXFLAG_FINISH 2

#define USART_TXFLAG_IDLE   0
#define USART_TXFLAG_BUSY   1

#define USART_DELAYTIME     5

static uint8_t s_chUsart1TxBuf[USART1_TX_BUFFER_SIZE];
static uint8_t s_chUsart1RxBuf[USART1_RX_BUFFER_SIZE];

static int32_t at32_gpio_Set(void *pPriv, mdi_gpio_level_t eLevel)
{
    void **ap = (void **)pPriv;
    gpio_bits_write((gpio_type *)ap[0], (uint16_t)(uintptr_t)ap[1], (confirm_state)eLevel);
    return 0;
}

static int32_t at32_gpio_Get(void *pPriv)
{
    return MDI_GPIO_LOW;
}

static int32_t at32_gpio_Toggle(void *pPriv)
{
    void **ap = (void **)pPriv;
    gpio_bits_toggle((gpio_type *)ap[0], (uint16_t)(uintptr_t)ap[1]);
    return 0;
}

/*============================================================================
 * 外设实例（静态分配）
 * 这里将具体的引脚、寄存器通过 pPriv 与操作函数绑定
 *===========================================================================*/
static void *s_apvLedPriv[] = { GPIOF, (void *)(uintptr_t)GPIO_PINS_7 };
static mdi_gpio_t s_tLedGpio = {
    .pPriv    = s_apvLedPriv,
    .fnSet    = at32_gpio_Set,
    .fnGet    = at32_gpio_Get,
    .fnToggle = at32_gpio_Toggle,
};

at32_usart_priv_t s_tUsart1Priv = {
    .ptUsart = NULL,
};

void at32_usart1_init(void)
{
    // 如果硬件指针已经绑定了，说明初始化过了，直接返回
    if (s_tUsart1Priv.ptUsart != NULL) { 
        return; 
    }
    at32_usart_init(&s_tUsart1Priv, USART1, 
                    s_chUsart1TxBuf, USART1_TX_BUFFER_SIZE,
                    s_chUsart1RxBuf, USART1_RX_BUFFER_SIZE);
}

/* Generic Initialization */
void at32_usart_init(at32_usart_priv_t *ptPriv, 
                     usart_type *ptUsart,
                     uint8_t *pchTxBuf, uint32_t wTxBufSize,
                     uint8_t *pchRxBuf, uint32_t wRxBufSize)
{
    if (NULL == ptPriv || NULL == ptUsart) return;
    
    ptPriv->ptUsart = ptUsart;
    mringbuf_Init(&ptPriv->tTxQueue, pchTxBuf, (uint16_t)wTxBufSize);
    mringbuf_Init(&ptPriv->tRxQueue, pchRxBuf, (uint16_t)wRxBufSize);
    ptPriv->chTXFlag = USART_TXFLAG_IDLE;
    ptPriv->chRXFlag = USART_RXFLAG_IDLE;
    ptPriv->chRXFinishTime = 0;
    atomic_init(&ptPriv->chRxLost, 0U);
}

/* Generic 1ms Timer Logic */
void at32_usart_timer_1ms(at32_usart_priv_t *ptPriv)
{
    if (NULL == ptPriv) return;
    if (ptPriv->chRXFlag == USART_RXFLAG_BUSY) {
        if (ptPriv->chRXFinishTime > 0) {
            ptPriv->chRXFinishTime--;
            }
        else {
            ptPriv->chRXFlag = USART_RXFLAG_FINISH;
        }
    }
}

static int32_t at32_stream_Write(void *pPriv, const uint8_t *pchData, uint32_t wLen)
{
    at32_usart_priv_t *ptPriv = (at32_usart_priv_t *)pPriv;
    uint32_t i;

    for (i = 0; i < wLen; i++) {
        if (mringbuf_Write(&ptPriv->tTxQueue, pchData[i]) == 0) {
            break;
        }
    }

    if (ptPriv->chTXFlag == USART_TXFLAG_IDLE && mringbuf_GetUsed(&ptPriv->tTxQueue) > 0) {
        uint8_t chData;
        if (mringbuf_Read(&ptPriv->tTxQueue, &chData) == 1) {
            usart_data_transmit(ptPriv->ptUsart, chData);
        ptPriv->chTXFlag = USART_TXFLAG_BUSY;
        }
    }
    return i;
}

/**
 * @brief Fetch one burst, dropping the snapshot on an RX fault.
 * @param pPriv Port instance.
 * @param pchBuf Foreground receive buffer.
 * @param wLen Capacity in bytes.
 * @return Trusted count or negative MDI status.
 * @note The foreground owns the tail. New errors during discard stay set.
 */
static int32_t at32_stream_Read(void *pPriv, uint8_t *pchBuf,
                                uint32_t wLen)
{
    at32_usart_priv_t *ptPriv = (at32_usart_priv_t *)pPriv;
    if (ptPriv == NULL || (wLen != 0U && pchBuf == NULL)) {
        return MDI_STATUS_EINVAL;
    }
    if (wLen == 0U) {
        return 0;
    }
    const uint16_t hwLimit = wLen > UINT16_MAX ? UINT16_MAX : (uint16_t)wLen;
    uint16_t hwRead = 0U;
    /* Only the IRQ and the timer own the idle-gap state. */
    if (ptPriv->chRXFlag == USART_RXFLAG_FINISH) {
        hwRead = mringbuf_ReadBulk(&ptPriv->tRxQueue, pchBuf, hwLimit);
    }
    if (atomic_exchange_explicit(&ptPriv->chRxLost, 0U,
                                 memory_order_relaxed) != 0U) {
        /* Discard the queued snapshot without touching the ISR's head. */
        (void)mringbuf_ReadBulk(&ptPriv->tRxQueue, NULL, UINT16_MAX);
        return MDI_STATUS_EIO;
    }
    return (int32_t)hwRead;
}

static int32_t at32_stream_IsBusy(void *pPriv)
{
    at32_usart_priv_t *ptPriv = (at32_usart_priv_t *)pPriv;
    return (ptPriv->chTXFlag == USART_TXFLAG_BUSY) ? 1 : 0;
}

static mdi_stream_t s_tStreamSerial = {
    .pPriv    = &s_tUsart1Priv,
    .fnWrite  = at32_stream_Write,
    .fnRead   = at32_stream_Read,
    .fnIsBusy = at32_stream_IsBusy,
};

/* Generic IRQ Handler logic */
void at32_usart_irq_handler(at32_usart_priv_t *ptPriv)
{
    if (NULL == ptPriv || NULL == ptPriv->ptUsart) return;
    uint8_t chData;
    usart_type *ptHW = ptPriv->ptUsart;

    if (ptHW->ctrl1_bit.rdbfien != RESET) {
        const uint32_t wErrors = USART_ROERR_FLAG | USART_PERR_FLAG |
                                 USART_FERR_FLAG | USART_NERR_FLAG;
        const uint32_t wStatus = ptHW->sts;
        if ((wStatus & (USART_RDBF_FLAG | wErrors)) != 0U) {
            /* One STS/DT sequence consumes data and clears any RX error. */
            const uint8_t chByte = (uint8_t)usart_data_receive(ptHW);
            if ((wStatus & wErrors) != 0U ||
                mringbuf_Write(&ptPriv->tRxQueue, chByte) == 0U) {
                atomic_store_explicit(&ptPriv->chRxLost, 1U,
                                      memory_order_relaxed);
            }
            ptPriv->chRXFinishTime = USART_DELAYTIME;
            ptPriv->chRXFlag = USART_RXFLAG_BUSY;
        }
    }

    if (ptHW->ctrl1_bit.tdcien != RESET) {
        if (usart_flag_get(ptHW, USART_TDC_FLAG) != RESET) {
            usart_flag_clear(ptHW, USART_TDC_FLAG);
            if (mringbuf_Read(&ptPriv->tTxQueue, &chData) == 1) {
                usart_data_transmit(ptHW, chData);
                ptPriv->chTXFlag = USART_TXFLAG_BUSY;
            } else {
                ptPriv->chTXFlag = USART_TXFLAG_IDLE;
            }
        }
    }
}

/*============================================================================
 * 全局硬件资源池实例化
 *===========================================================================*/

const mdi_hardware_t HW = {
    .ptLedStatus   = &s_tLedGpio,
    .ptSerial      = &s_tStreamSerial,
};
