/**
 * @file mfoc_app.c
 * @brief Stopped MFOC application with one owned Motor.
 * @author Codex
 * @date 2026-10-21
 */
#include "mfoc_app.h"
#include "mfoc_debug.h"
#if MFOC_RUNTIME_BUS
#include "mfoc_board_bus.h"
#endif
#include "mfoc_numeric.h"
#include "mfoc_config.h"
#include "mfoc_motor_config_internal.h"
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
#include "perf_counter.h"
#endif
#include <stddef.h>

#if defined(AT32F413RCT7)
mfoc_result_t _mfoc_app_CheckSafety(mfoc_motor_t *motor);
#endif
#if defined(MFOC_APP_5562_HALL) && MSHELL_ENABLE && MFOC_COMMISSIONING_ENABLE
void _mfoc_app_PollHall(mfoc_app_t *app);
#endif

#if defined(MFOC_APP_5562_HALL)
#if !MFOC_FEEDBACK_ENABLE_POSITION ||                                          \
    MFOC_FEEDBACK_BACKEND != MFOC_FEEDBACK_POSITION ||                         \
    MFOC_FEEDBACK_ENABLE_SMO || MFOC_FEEDBACK_ENABLE_FLUX ||                    \
    MFOC_FEEDBACK_ENABLE_EKF || MFOC_FEEDBACK_ENABLE_HFI
#error "The 5562 Hall project requires Hall-only feedback"
#endif
#if MFOC_IDENTIFICATION_ENABLE && !defined(MFOC_APP_RS_DIAGNOSTIC)
#error "The 5562 Hall project requires the Rs diagnostic to enable identification"
#endif
#endif

#if defined(AT32F413_BUS_NOMINAL_MV)
_Static_assert(MFOC_MOTOR_BASE_VOLTAGE_MILLIVOLT == AT32F413_BUS_NOMINAL_MV,
               "Motor profile voltage base must match the AT32F413 bus");
#endif

static modus_base_t s_base;
static modus_base_cfg_t s_base_cfg = {
    .wId = FOC_APP,
    .FcnInterface = {.Clock = mfoc_app_Clock, .Run = mfoc_app_Run},
};

int mfoc_app_Init(uintptr_t object, uintptr_t cfg)
{
    mfoc_app_t *app = (mfoc_app_t *)object;
    if (app == NULL || cfg == 0U) { return MODUS_EFAIL; }
    *app = (mfoc_app_t){0};
    app->ptBase = &s_base;
    const mfoc_app_cfg_t *config = (const mfoc_app_cfg_t *)cfg;
#if MFOC_RUNTIME_BUS
    mfoc_board_bus_Reset();
#endif
    app->result = mfoc_motor_Init(&app->motor, &config->motor);
    if (app->result != MFOC_RESULT_OK) {
        app->state = MFOC_APP_ERROR;
        return MODUS_EFAIL;
    }
    s_base_cfg.wParent = object;
    int status = mbase_Init(app->ptBase, &s_base_cfg);
    app->state = status == MODUS_SUCCESS ? MFOC_APP_IDLE : MFOC_APP_ERROR;
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
    app->tIsrTiming.lReportPeriodTicks = perfc_convert_ms_to_ticks(1000U);
    app->tIsrTiming.lReportTimestamp = get_system_ticks();
#endif
#if MWAVEFORM_ENABLE && defined(MFOC_NUMERIC_FLOAT)
    if (status == MODUS_SUCCESS) { mfoc_debug_WaveformInit(); }
#endif
    return status;
}

int mfoc_app_Clock(uintptr_t object)
{
    return object != 0U ? MODUS_SUCCESS : MODUS_EFAIL;
}

#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
/** @brief Report the maximum ISR ticks in the preceding one-second window.
 * @param app Application owning the timing window. @return None.
 * @note Snapshot and reset are atomic with respect to the control IRQ. */
static void _mfoc_app_ReportIsrTiming(mfoc_app_t *app)
{
    mfoc_app_isr_timing_t *timing = &app->tIsrTiming;
    uint32_t maximum = 0U;
    bool overrun = false;
    perfc_global_interrupt_status_t irq_state = 0U;

    if (!__perfc_is_time_out(timing->lReportPeriodTicks,
        &timing->lReportTimestamp, true)) { return; }
    irq_state = perfc_port_disable_global_interrupt();
    maximum = timing->wMaximumTicks;
    overrun = timing->bOverrun;
    timing->wMaximumTicks = 0U;
    timing->bOverrun = false;
    perfc_port_resume_global_interrupt(irq_state);
    if (maximum == 0U) { return; }
    uint32_t tenths_us = (uint32_t)perfc_convert_ticks_to_us(
        (int64_t)maximum * 10);
    MLOGF(T, "mfoc ISR max=%lu ticks (%lu.%lu us)%s\r\n",
        (unsigned long)maximum,
        (unsigned long)(tenths_us / 10U),
        (unsigned long)(tenths_us % 10U),
        overrun ? " (overrun)" : "");
}
#endif

int mfoc_app_Run(uintptr_t object)
{
    mfoc_app_t *app = (mfoc_app_t *)object;
    if (app == NULL || app->state != MFOC_APP_IDLE) {
        return MODUS_EFAIL;
    }
#if defined(MFOC_APP_5562_HALL) && MSHELL_ENABLE && MFOC_COMMISSIONING_ENABLE
    if (app->hall_capturing) {
        _mfoc_app_PollHall(app);
        return MODUS_SUCCESS;
    }
#endif
#if defined(AT32F413RCT7)
    app->result = _mfoc_app_CheckSafety(&app->motor);
    if (app->result != MFOC_RESULT_OK) {
        return MODUS_EFAIL;
    }
#endif
#if MFOC_RUNTIME_BUS
    mfoc_board_bus_sample_t sample = {0};
    mfoc_result_t bus_rc = MFOC_RESULT_OK;
    if (mfoc_board_bus_Poll(&sample)) {
        bus_rc = mfoc_board_bus_Publish(&sample);
    }
#endif
    app->result = mfoc_motor_Run(&app->motor);
#if MFOC_RUNTIME_BUS
    /* Keep servicing feedback even if publication failed this iteration. */
    if (app->result == MFOC_RESULT_OK) {
        app->result = bus_rc;
    }
#endif
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
    _mfoc_app_ReportIsrTiming(app);
#endif
    return app->result == MFOC_RESULT_OK ? MODUS_SUCCESS : MODUS_EFAIL;
}

/* Rescale the inherited gains if the project selects a new current base.
 * The discrete ki_ts values assume the existing current and speed rates. */
#ifndef MFOC_APP_CURRENT_BASE_RATIO
#if defined(MFOC_APP_PI_REFERENCE_MILLIAMP)
#define MFOC_APP_CURRENT_BASE_RATIO                                          \
    ((float)MFOC_MOTOR_BASE_CURRENT_MILLIAMP / MFOC_APP_PI_REFERENCE_MILLIAMP)
#else
#define MFOC_APP_CURRENT_BASE_RATIO 1.0f
#endif
#endif
#ifndef MFOC_APP_CURRENT_LIMIT_PU
#define MFOC_APP_CURRENT_LIMIT_PU (0.14f / MFOC_APP_CURRENT_BASE_RATIO)
#endif
#ifndef MFOC_APP_SPEED_CURRENT_LIMIT_PU
#define MFOC_APP_SPEED_CURRENT_LIMIT_PU (0.10f / MFOC_APP_CURRENT_BASE_RATIO)
#endif
#if !defined(MFOC_APP_D_PI) || !defined(MFOC_APP_Q_PI)
#define MFOC_APP_CURRENT_PI { \
    .kp = MFOC_SCALAR(0.472810f * MFOC_APP_CURRENT_BASE_RATIO), \
    .ki_ts = MFOC_SCALAR(0.070097f * MFOC_APP_CURRENT_BASE_RATIO), \
    .out_min = MFOC_SCALAR(-0.55f), .out_max = MFOC_SCALAR(0.55f), \
    .i_min = MFOC_SCALAR(-0.50f), .i_max = MFOC_SCALAR(0.50f)}
#endif
#ifndef MFOC_APP_D_PI
#define MFOC_APP_D_PI MFOC_APP_CURRENT_PI
#endif
#ifndef MFOC_APP_Q_PI
#define MFOC_APP_Q_PI MFOC_APP_CURRENT_PI
#endif

/* The speed PI produces a current command, so its scaling is inverse. */
#ifndef MFOC_APP_SPEED_PI
#define MFOC_APP_SPEED_PI { \
    .kp = MFOC_SCALAR(0.6489304f / MFOC_APP_CURRENT_BASE_RATIO), \
    .ki_ts = MFOC_SCALAR(0.010193372f / MFOC_APP_CURRENT_BASE_RATIO), \
    .out_min = MFOC_SCALAR(-MFOC_APP_SPEED_CURRENT_LIMIT_PU), \
    .out_max = MFOC_SCALAR(MFOC_APP_SPEED_CURRENT_LIMIT_PU), \
    .i_min = MFOC_SCALAR(-MFOC_APP_SPEED_CURRENT_LIMIT_PU), \
    .i_max = MFOC_SCALAR(MFOC_APP_SPEED_CURRENT_LIMIT_PU)}
#endif

#ifndef MFOC_APP_SPEED_MAX
#define MFOC_APP_SPEED_MAX MFOC_SCALAR(0.7583333f)
#endif
#ifndef MFOC_APP_SMO_CUTOFF_RAD_S
#define MFOC_APP_SMO_CUTOFF_RAD_S 4000U
#endif
#ifndef MFOC_APP_SMO_GAIN_V
#define MFOC_APP_SMO_GAIN_V 5.0f
#endif
#ifndef MFOC_APP_SMO_BOUNDARY_PU
#define MFOC_APP_SMO_BOUNDARY_PU 0.1f
#endif
#ifndef MFOC_APP_SMO_CURRENT_LIMIT_PU
#define MFOC_APP_SMO_CURRENT_LIMIT_PU 1.0f
#endif
#ifndef MFOC_APP_OPENLOOP_ACCEL_PU_S
#define MFOC_APP_OPENLOOP_ACCEL_PU_S 0.2f
#endif

MODUS_DECLARE_OBJECT(mfoc_app, MfocApp,
    .motor = {
        .current_base_milliamp = MFOC_MOTOR_BASE_CURRENT_MILLIAMP,
        .voltage_base_millivolt = MFOC_MOTOR_BASE_VOLTAGE_MILLIVOLT,
        .electrical_speed_base_hz =
            MFOC_SCALAR(MFOC_MOTOR_BASE_ELECTRICAL_HZ),
        .params = {
            .pole_pairs = MFOC_MOTOR_POLE_PAIRS,
            .rs = MFOC_SCALAR(MFOC_MOTOR_RS_PU),
            .ld = MFOC_SCALAR(MFOC_MOTOR_LD_PU),
            .lq = MFOC_SCALAR(MFOC_MOTOR_LQ_PU),
            .flux = MFOC_SCALAR(MFOC_MOTOR_FLUX_PU),
            .inertia = MFOC_SCALAR(MFOC_MOTOR_INERTIA_PU),
        },
        .limits = {
            .i_max = MFOC_SCALAR(MFOC_APP_CURRENT_LIMIT_PU),
            .speed_max = MFOC_APP_SPEED_MAX,
        },
        .core = {
            .d = MFOC_APP_D_PI, .q = MFOC_APP_Q_PI,
            .bus = MFOC_ONE,
        },
        .feedback = {.smo = {
            .sample_hz = MFOC_MOTOR_RUN_FREQ_HZ,
            .speed_base_hz = MFOC_SCALAR(MFOC_MOTOR_BASE_ELECTRICAL_HZ),
            .cutoff_rad_s = MFOC_APP_SMO_CUTOFF_RAD_S,
            .h = MFOC_SCALAR(MFOC_APP_SMO_GAIN_V / MFOC_MOTOR_BASE_VOLTAGE_VOLT),
            .boundary = MFOC_SCALAR(MFOC_APP_SMO_BOUNDARY_PU),
            .i_limit = MFOC_SCALAR(MFOC_APP_SMO_CURRENT_LIMIT_PU),
        }, .flux = {
            .sample_hz = MFOC_MOTOR_RUN_FREQ_HZ,
            .speed_base_hz = MFOC_SCALAR(MFOC_MOTOR_BASE_ELECTRICAL_HZ),
            .gain = MFOC_SCALAR(MFOC_FLUX_GAIN),
            .pll_kp = MFOC_SCALAR(MFOC_FLUX_PLL_KP),
            .pll_ki = MFOC_SCALAR(MFOC_FLUX_PLL_KI),
        },
#if MFOC_FEEDBACK_ENABLE_EKF
        .ekf = {
            .sample_hz = MFOC_MOTOR_RUN_FREQ_HZ,
            .speed_base_hz = MFOC_MOTOR_BASE_ELECTRICAL_HZ,
            .q = MFOC_EKF_Q, .r = MFOC_EKF_R, .p0 = MFOC_EKF_P0,
            .min_speed = MFOC_EKF_MIN_SPEED,
            .max_angle_var = MFOC_EKF_MAX_ANGLE_VAR,
            .max_speed_var = MFOC_EKF_MAX_SPEED_VAR,
        },
#endif
        },
        .speed = MFOC_APP_SPEED_PI,
        .speed_divider = MFOC_SPEED_LOOP_DIVIDER,
        .openloop = {MFOC_MOTOR_RUN_FREQ_HZ,
            MFOC_SCALAR(MFOC_MOTOR_BASE_ELECTRICAL_HZ),
            MFOC_SCALAR(MFOC_APP_OPENLOOP_ACCEL_PU_S)},
    },
)
