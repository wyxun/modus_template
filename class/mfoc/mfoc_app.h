/**
 * @file mfoc_app.h
 * @brief Stopped MFOC initialization and foreground feedback integration.
 * @author Codex
 * @date 2026-10-21
 */
#ifndef MFOC_APP_H
#define MFOC_APP_H
#include "modus.h"
#include "mfoc_motor.h"

#ifndef MFOC_ISR_MEASURE
#define MFOC_ISR_MEASURE 0
#endif
#if MFOC_ISR_MEASURE && !defined(MFOC_ISR_BUDGET_TICKS)
#define MFOC_ISR_BUDGET_TICKS (MFOC_PERFC_HZ / MFOC_MOTOR_RUN_FREQ_HZ)
#endif

typedef enum {
    MFOC_APP_UNINITIALIZED = 0,
    MFOC_APP_IDLE,
    MFOC_APP_ERROR,
} mfoc_app_state_t;

/** @brief Fixed motor, Core and encoder configuration. */
typedef struct {
    mfoc_motor_cfg_t motor;
} mfoc_app_cfg_t;

#if MFOC_ISR_MEASURE
/** @brief ISR maximum and overrun latch for the current reporting window. */
typedef struct {
    volatile uint32_t wMaximumTicks;
    volatile bool bOverrun;
    int64_t lReportTimestamp;
    int64_t lReportPeriodTicks;
} mfoc_app_isr_timing_t;
#endif

#if defined(MFOC_APP_5562_HALL) && MSHELL_ENABLE && MFOC_COMMISSIONING_ENABLE
#define MFOC_APP_HALL_SAMPLES 32U
typedef struct {
    mfoc_tick_t tick[MFOC_APP_HALL_SAMPLES];
    uint8_t code[MFOC_APP_HALL_SAMPLES];
    uint8_t count;
    bool incomplete;
} mfoc_app_hall_pass_t;
#endif

/** @brief Application-owned Motor and initialization progress. */
typedef struct {
    modus_base_t *ptBase;
    mfoc_motor_t motor;
    mfoc_app_state_t state;
    mfoc_result_t result;
#if defined(MFOC_APP_5562_HALL) && MSHELL_ENABLE && MFOC_COMMISSIONING_ENABLE
    mfoc_app_hall_pass_t hall_pass[2];
    uint8_t hall_direction;
    bool hall_capturing;
#endif
#if MFOC_ISR_MEASURE
    mfoc_app_isr_timing_t tIsrTiming;
#endif
} mfoc_app_t;

/** @brief Initialize the owned Motor, then register the stopped application.
 * @param object Application address. @param cfg Configuration address.
 * @return MODUS initialization status. */
int mfoc_app_Init(uintptr_t object, uintptr_t cfg);

/** @brief Satisfy the mandatory MODUS clock callback; no periodic work.
 * @param object Application address. @return Success for a nonnull object. */
int mfoc_app_Clock(uintptr_t object);

/** @brief Service foreground encoder sampling after successful Init.
 * @param object Application address. @return Progress or failure.
 * @note Does not start Motor or run the current loop. */
int mfoc_app_Run(uintptr_t object);
#endif
