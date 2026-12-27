/**
 * @file uart_shell_host.c
 * @brief Run the firmware's UART adapter and MShell on the host.
 * @author Codex
 * @date 2026-12-27
 */
#include <assert.h>
#include <stdlib.h>
#include "mringbuf.h"
#if defined(MDI_MAIN_STREAM_RESOURCE)
#define PT32_UART1_BASE ((uintptr_t)&s_tUart)
#include "mdi/backend.h"
static pt32_uart_t s_tUart;
#endif
#include "src/main.c"

/* The real main binds s_tUartIO before entering our single host run. */
enum { SHELL_BATCH = 8U };
uint8_t g_chGLogMask = 0U;
const struct {
    uint8_t chPurpose, chInterface, chMajor, chMinor;
} MODUSVersion = MODUS_VERSION;

/** @brief No probe is connected. @return None. */
void debug_transport_init(void) {}
/** @brief Ignore logs. @param pchFormat Format string. @return None. */
void util_debug_Printf(const char *pchFormat, ...) { (void)pchFormat; }
/** @brief No application objects are registered. @return Empty list. */
mlist_t *mbase_GetBaseList(void) { return NULL; }
/** @brief Reject events. @param wId Object. @param wEvent Mask.
 * @return Failure.
 */
int mbase_EventPost(uint32_t wId, uint32_t wEvent)
{
    (void)wId;
    (void)wEvent;
    return MODUS_EFAIL;
}

#if defined(MDI_MAIN_STREAM_RESOURCE)
/** @brief Boot the reference UART against host registers. @return None. */
void peripheral_Init(void)
{
    assert(MDI_UART_STREAM_INIT(g_tPt32Stream, g_achPt32StreamTx,
        PT32_STREAM_CAPACITY, g_achPt32StreamRx, PT32_STREAM_CAPACITY)
        == MDI_OK);
    assert(pt32_uart_IrqEnable(&s_tUart) == MDI_OK);
}

/** @brief Deliver bytes through the real ISR. @param pchData RX bytes.
 * @return None.
 */
static void _test_Queue(const char *pchData)
{
    for (; *pchData != '\0'; ++pchData) {
        s_tUart.RDR = (uint8_t)*pchData;
        s_tUart.ISR |= PT32_UART_ISR_RX_READY;
        MDI_UART_STREAM_IRQ(board_stream);
    }
}

/** @brief Signal hardware loss even without a pending byte. @return None. */
static void _test_LoseByte(void)
{
    s_tUart.ISR |= PT32_UART_ISR_OVERRUN;
    MDI_UART_STREAM_IRQ(board_stream);
}

/** @brief Leave a stale LF before the command and drop only its sign.
 * @return None.
 */
static void _test_Overflow(void)
{
    unsigned wUsed = MDI_STREAM_Available(board_stream);
    const unsigned wPad = PT32_STREAM_CAPACITY - sizeof("\nset ");
    assert(wUsed <= wPad);
    for (; wUsed < wPad; ++wUsed) {
        _test_Queue(" ");
    }
    _test_Queue("\nset -");
    assert(MDI_STREAM_Available(board_stream) == PT32_STREAM_CAPACITY - 1U);
}
#else
_Static_assert(MDI_STATUS_EIO == -5 && MDI_STATUS_EAGAIN == -7,
               "Legacy stream errors have different values from static MDI");
static mringbuf_t s_tRx;
static int32_t s_nReadStatus;

/** @brief Expose the legacy count or error through the CH592 binding.
 * @param pPriv RX queue. @param pchBuf Destination. @param wLen Capacity.
 * @return Byte count, EIO for loss, or EAGAIN for idle.
 */
static int32_t _test_Read(void *pPriv, uint8_t *pchBuf, uint32_t wLen)
{
    if (s_nReadStatus != 0) {
        const int32_t nStatus = s_nReadStatus;
        s_nReadStatus = 0;
        return nStatus;
    }
    const uint16_t hwRead = mringbuf_ReadBulk(pPriv, pchBuf, (uint16_t)wLen);
    return hwRead == 0U ? MDI_STATUS_EAGAIN : (int32_t)hwRead;
}

static mdi_stream_t s_tSerial = { .pPriv = &s_tRx, .fnRead = _test_Read };
const mdi_hardware_t HW = { .ptSerial = &s_tSerial };

/** @brief Initialize the legacy RX queue. @return None. */
void peripheral_Init(void)
{
    static uint8_t s_achRx[64];
    assert(mringbuf_Init(&s_tRx, s_achRx, sizeof(s_achRx)) == MODUS_SUCCESS);
}

/** @brief Load the legacy queue. @param pchData RX bytes. @return None. */
static void _test_Queue(const char *pchData)
{
    const uint16_t hwLen = (uint16_t)strlen(pchData);
    assert(mringbuf_WriteBulk(&s_tRx, (const uint8_t *)pchData, hwLen)
           == hwLen);
}

/** @brief Report loss after the legacy provider drained RX. @return None. */
static void _test_LoseByte(void)
{
    assert(mringbuf_GetUsed(&s_tRx) == 0U);
    s_nReadStatus = MDI_STATUS_EIO;
}
#endif

static unsigned s_wCalls;
static int32_t s_nValue;

/** @brief Observe dispatch. @param pchArgs Signed input. @return None. */
static void _test_Set(const char *pchArgs)
{
    ++s_wCalls;
    assert(mshell_ParseInt32(&pchArgs, &s_nValue) == MSHELL_PARSE_OK);
    assert(mshell_AtEnd(pchArgs));
}

/** @brief Register a harmless command. @param ptModus App. @return None. */
void modus_Init(modus_t *ptModus)
{
    static const mshell_cmd_t s_tSet = { "set", _test_Set, "record value" };
    assert(ptModus != NULL);
    assert(mshell_RegisterCmd((uintptr_t)&s_tSet, 0U) == MODUS_SUCCESS);
}

/** @brief Poll for one snapshot. @param wLen Queued bytes. @return None. */
static void _test_Poll(size_t wLen)
{
    for (size_t wOffset = 0U; wOffset < wLen; wOffset += SHELL_BATCH) {
        mshell_Poll();
    }
}

/** @brief Include an idle poll between fragments.
 * @param pchData RX bytes. @return None.
 */
static void _test_Feed(const char *pchData)
{
    _test_Queue(pchData);
    _test_Poll(strlen(pchData));
    mshell_Poll();
}

/** @brief Exercise normal input, loss and resynchronization. @return None. */
void modus_Run(void)
{
    char achRead[SHELL_BATCH] = {0};
    _test_Feed("set -1\r\n");
    assert(s_wCalls == 1U && s_nValue == -1);
    _test_Feed("set ");
    _test_Feed("-2\n");
    assert(s_wCalls == 2U && s_nValue == -2);
    _test_Feed("set 3\r");
    assert(s_wCalls == 3U && s_nValue == 3);

#if defined(MDI_MAIN_STREAM_RESOURCE)
    _test_Overflow();
    _test_Poll(PT32_STREAM_CAPACITY - 1U);
    assert(MDI_STREAM_Available(board_stream) == 0U);
    _test_Feed("6\r");
    assert(s_wCalls == 3U);
    _test_Feed("set -7\n");
    assert(s_wCalls == 4U && s_nValue == -7);

    /* Another loss extends the snapshot. Its last short read must not
     * consume the fresh bytes already queued behind it. */
    _test_Overflow();
    mshell_Poll();
    _test_Overflow();
    mshell_Poll();
    const unsigned wPending = MDI_STREAM_Available(board_stream);
    assert(wPending == PT32_STREAM_CAPACITY - 1U - SHELL_BATCH);
    _test_Queue("8\rset 9\n");
    _test_Poll(wPending);
    assert(MDI_STREAM_Available(board_stream) == SHELL_BATCH);
    mshell_Poll();
    assert(s_wCalls == 5U && s_nValue == 9);
#endif

    const unsigned wBefore = s_wCalls;
    _test_Feed("set ");
    _test_LoseByte();
    mshell_Poll();
    _test_LoseByte();
    mshell_Poll();
    _test_Feed("4\r\n");
    assert(s_wCalls == wBefore);
    _test_Feed("set \xe2\x88\x92" "4\n");
    assert(s_wCalls == wBefore);
    _test_Feed("set -5\n");
    assert(s_wCalls == wBefore + 1U && s_nValue == -5);

    _test_LoseByte();
    assert(s_uart_read(achRead, sizeof(achRead)) == MSHELL_READ_LOST);
    assert(s_uart_read(achRead, sizeof(achRead)) == 0U);
    exit(EXIT_SUCCESS);
}
