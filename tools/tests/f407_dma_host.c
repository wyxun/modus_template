/**
 * @file f407_dma_host.c
 * @brief Replay DMA boundaries, UART loss and recovery through legacy MDI.
 * @author Codex
 * @date 2026-12-27
 */
#include <assert.h>
#include "at32f403a_407_dma.h"
#include "at32f403a_407_gpio.h"
#include "at32f403a_407_usart.h"

static dma_type s_tDma;
static dma_channel_type s_tRx;
static dma_channel_type s_tTx;
static usart_type s_tUart;
static gpio_type s_tPort;
static unsigned s_wInterrupts;
static unsigned s_wInjectAt;
static unsigned s_wDelayed;
static unsigned s_wDuringRearm;

#define DMA1_BASE (&s_tDma)
#define DMA1_CHANNEL3_BASE (&s_tRx)
#define DMA1_CHANNEL4_BASE (&s_tTx)
#define USART2_BASE (&s_tUart)
#define GPIOD_BASE (&s_tPort)
#define gpio_bits_write(port,pins,level) ((void)(port), (void)(level))
#define gpio_bits_toggle(port,...) ((void)(port))
#define crm_periph_clock_enable(...) ((void)0)
#define nvic_irq_enable(...) ((void)0)
#define nvic_irq_disable(...) assert(0)
#define dma_flexible_config(...) ((void)0)
#define dma_reset(...) ((void)0)
#define dma_default_para_init(...) ((void)0)
#define dma_init(c,d) ((c)->dtcnt = (d)->buffer_size)
#define dma_data_number_set(c,n) ((c)->dtcnt = (n))
#define dma_channel_enable(c,b) ((c)->ctrl_bit.chen = (b))
#define MAKE_VALUE(r,b) (((r) << 16) | (b))
#define gpio_default_para_init(cfg) ((void)(cfg))
#define gpio_init(port,cfg) ((void)(cfg))
#define usart_init(u,baud,...) assert((baud) == 115200U)
#define usart_transmitter_enable(...) ((void)0)
#define usart_receiver_enable(...) ((void)0)
#define usart_parity_selection_config(...) ((void)0)
#define usart_hardware_flow_control_set(...) ((void)0)
#define usart_dma_transmitter_enable(...) ((void)0)
#define usart_dma_receiver_enable(...) ((void)0)
#define usart_enable(u,b) assert(s_tRx.ctrl_bit.chen == 1U)
#define usart_flag_clear(u,f) ((u)->sts &= ~(f))

#include "port_mdi.c"
#include "rx_irq.inc"

/** @brief Require error-only operation. @param ptUart UART.
 * @param wIrq Interrupt. @param eOn Enable state. @return None.
 */
void usart_interrupt_enable(usart_type *ptUart, uint32_t wIrq,
                            confirm_state eOn)
{
    assert(wIrq == USART_ERR_INT && eOn == TRUE);
    ptUart->ctrl3_bit.errien = 1U;
}

/** @brief Model STS/DT clearing and preemption while stopped.
 * @param ptUart UART. @return Discarded byte.
 */
uint16_t usart_data_receive(usart_type *ptUart)
{
    if (s_wDuringRearm != 0U && s_tRx.ctrl_bit.chen == 0U) {
        s_wDuringRearm = 0U;
        ptUart->sts = USART_NERR_FLAG;
        USART2_IRQHandler();
    }
    ptUart->sts = 0U;
    return (uint16_t)ptUart->dt;
}

/** @brief Track RX sources. @param ptChannel DMA channel.
 * @param wFlag Enabled source. @param eOn Enable state. @return None.
 */
void dma_interrupt_enable(dma_channel_type *ptChannel, uint32_t wFlag,
                          confirm_state eOn)
{
    if (ptChannel == DMA1_CHANNEL3) {
        assert(eOn == TRUE);
        s_wInterrupts |= wFlag;
    }
}

/** @brief Inject loss after the tentative copy. @param ptCh DMA.
 * @return Remaining transfer count.
 */
uint16_t dma_data_number_get(dma_channel_type *ptCh)
{
    if (s_wInjectAt != 0U) {
        --s_wInjectAt;
        if (s_wInjectAt == 0U) {
            s_tUart.sts = USART_ROERR_FLAG;
            USART2_IRQHandler();
        }
    }
    return (uint16_t)ptCh->dtcnt;
}

/** @brief Model DMA writes. @param wCount Bytes.
 * @param bServe Run the real IRQ at each boundary. @return None.
 */
static void _test_Feed(uint32_t wCount, bool bServe)
{
    for (uint32_t wIndex = 0U; wIndex < wCount; ++wIndex) {
        assert(s_tRx.ctrl_bit.chen != 0U && s_tRx.dtcnt != 0U);
        s_chUsart2RxBuf[USART2_RX_BUFFER_SIZE - s_tRx.dtcnt] =
            (uint8_t)wIndex;
        --s_tRx.dtcnt;
        if (s_tRx.dtcnt == 128U) {
            s_tDma.sts |= DMA1_HDT3_FLAG;
        }
        if (s_tRx.dtcnt == 0U) {
            s_tDma.sts |= DMA1_FDT3_FLAG;
            s_tRx.dtcnt = 256U;
        }
        if (bServe && s_tDma.sts != 0U) {
            DMA1_Channel3_IRQHandler();
        }
    }
}

/** @brief Allow another turn before a pending flag is cleared.
 * @param wFlags W1C mask. @return None.
 */
void dma_flag_clear(uint32_t wFlags)
{
    if (s_wDelayed != 0U) {
        _test_Feed(s_wDelayed, false);
        s_wDelayed = 0U;
    }
    if ((wFlags & DMA1_GL3_FLAG) != 0U) {
        wFlags |= DMA1_HDT3_FLAG | DMA1_FDT3_FLAG | DMA1_DTERR3_FLAG;
    }
    s_tDma.sts &= ~wFlags;
}

/** @brief Loss drops even the old newline. @return None. */
static void _test_Lost(void)
{
    uint8_t achData[8] = {0};
    assert(MDI_Stream_Read(HW.ptSerial, achData, 0U) == 0);
    assert(MDI_Stream_Read(HW.ptSerial, achData, 8U) == MDI_STATUS_EIO);
    assert(MDI_Stream_Read(HW.ptSerial, achData, 8U) == 0);
    _test_Feed(1U, true);
    assert(MDI_Stream_Read(HW.ptSerial, achData, 8U) == 1);
    assert(achData[0] == 0U);
}

/** @brief Run from the actual stream initializer. @return Zero on success. */
int main(void)
{
    uint8_t achData[256] = {0};
    const uint32_t awErrors[] = { USART_PERR_FLAG | USART_FERR_FLAG,
                                 USART_FERR_FLAG, USART_NERR_FLAG,
                                 USART_ROERR_FLAG };
    halusart2_Init();
    assert(s_tUart.ctrl3_bit.errien == 1U);
    assert(s_tRx.dtcnt == 256U);
    assert(s_wInterrupts == (DMA_HDT_INT | DMA_FDT_INT));

    _test_Feed(127U, true);
    assert(MDI_Stream_Read(HW.ptSerial, achData, 0U) == 0);
    assert(MDI_Stream_Read(HW.ptSerial, achData, 126U) == 126);
    assert(achData[125] == 125U);
    _test_Feed(129U, true);
    s_tRx.dtcnt = 0U;
    assert(MDI_Stream_Read(HW.ptSerial, achData, 256U) == 130);
    assert(achData[0] == 126U && achData[129] == 128U);
    s_tRx.dtcnt = 256U;
    _test_Feed(255U, true);
    assert(MDI_Stream_Read(HW.ptSerial, achData, UINT32_MAX) == 255);
    assert(achData[254] == 254U);

    _test_Feed(256U, true);
    _test_Lost();
    _test_Feed(512U, false);
    DMA1_Channel3_IRQHandler();
    _test_Lost();
    _test_Feed(15U, true);
    assert(MDI_Stream_Read(HW.ptSerial, achData, 15U) == 15);
    s_wDelayed = 384U;
    _test_Feed(112U, true);
    DMA1_Channel3_IRQHandler();
    _test_Lost();

    for (unsigned wIndex = 0U; wIndex < 4U; ++wIndex) {
        _test_Feed(24U, true);
        s_tUart.sts = awErrors[wIndex];
        USART2_IRQHandler();
        assert(s_tUart.sts == 0U);
        _test_Lost();
    }
    _test_Feed(24U, true);
    s_wInjectAt = 2U;
    _test_Lost();
    assert(s_wInjectAt == 0U);
    s_tDma.sts = DMA1_DTERR3_FLAG;
    s_tRx.ctrl_bit.chen = 0U;
    s_wDuringRearm = 1U;
    assert(MDI_Stream_Read(HW.ptSerial, achData, 8U) == MDI_STATUS_EIO);
    assert(s_wDuringRearm == 0U);
    _test_Feed(24U, true);
    _test_Lost();
    return 0;
}
