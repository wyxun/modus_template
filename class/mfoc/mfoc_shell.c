/**
 * @file mfoc_shell.c
 * @brief Foreground board diagnostics and Motor command handling.
 * @author Codex
 * @date 2026-12-19
 */
#include "mfoc_app.h"
#include "mfoc_numeric.h"
#include "mfoc_config.h"
#include "mfoc_motor_config_internal.h"
#if defined(AT32F413RCT7)
#include "mfoc_safety.h"
#endif
#ifndef MFOC_APP_ENCODER_DIAGNOSTIC
#define MFOC_APP_ENCODER_DIAGNOSTIC 1
#endif
#if MSHELL_ENABLE && MFOC_APP_ENCODER_DIAGNOSTIC
#include "mdi/service.h"
#endif
#if MSHELL_ENABLE && !MFOC_APP_ENCODER_DIAGNOSTIC && MFOC_FEEDBACK_ENABLE_POSITION
#include "mfoc_port.h"
#endif
#if defined(MFOC_APP_5562_HALL) && MSHELL_ENABLE && MFOC_COMMISSIONING_ENABLE
#include "mfoc_at32_hall_capture.h"
#endif
#include "mdebug/mshell.h"
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
#include "perf_counter.h"
#endif
#include <math.h>
#include <stddef.h>

#if defined(AT32F413RCT7)
/** @brief A missing ADC stream cannot report shutdown in its own IRQ.
 * @param motor Motor supervised even in builds without a shell.
 * @return Trip failure or safety status on a board fault. */
mfoc_result_t _mfoc_app_CheckSafety(mfoc_motor_t *motor)
{
    mfoc_motor_status_t status = {0};
    mfoc_motor_GetStatus(motor, &status);
    if (status.state != MFOC_MOTOR_RUNNING ||
        mfoc_at32_safety_GetFault() == MFOC_AT32_SAFETY_NONE) {
        return MFOC_RESULT_OK;
    }
    const mfoc_result_t stop = mfoc_motor_Trip(motor, MFOC_MOTOR_FAULT_SAMPLE);
    return stop == MFOC_RESULT_OK ? MFOC_RESULT_SAFETY : stop;
}
#endif

#if MSHELL_ENABLE
extern mfoc_app_t tMfocApp;

#if defined(MFOC_APP_5562_HALL) && MFOC_COMMISSIONING_ENABLE
/** @brief Save raw transitions in the active pass. @param app Owner.
 * @return None. @note Foreground, with work bounded by free trace slots. */
void _mfoc_app_PollHall(mfoc_app_t *app)
{
    mfoc_app_hall_pass_t *pass = &app->hall_pass[app->hall_direction];
    while (!pass->incomplete) {
        mfoc_comm_hall_sample_t sample = {0};
        bool available = false;
        const mfoc_result_t rc = mfoc_at32_hall_capture_Read(&sample,
                                                            &available);
        if (rc != MFOC_RESULT_OK) {
            pass->incomplete = true;
            return;
        }
        if (!available) { return; }
        if (pass->count == MFOC_APP_HALL_SAMPLES) {
            pass->incomplete = true;
            return;
        }
        pass->tick[pass->count] = sample.tick;
        pass->code[pass->count] = sample.raw_code;
        ++pass->count;
    }
}

/** @brief Drain the current pass and restore the board's normal Hall input.
 * @param app Capture owner. @return None. */
static void _mfoc_app_EndHall(mfoc_app_t *app)
{
    if (!app->hall_capturing) { return; }
    _mfoc_app_PollHall(app);
    bool complete = false;
    const mfoc_result_t rc = mfoc_at32_hall_capture_End(&complete);
    app->hall_pass[app->hall_direction].incomplete |= !complete;
    app->hall_capturing = false;
    if (rc != MFOC_RESULT_OK) {
        MLOGF(W, "hall feedback restore result=%d\r\n", (int)rc);
    }
}

/** @brief Only a live forward pass can advance to reverse.
 * @param app Capture owner. @param reverse Requested direction.
 * @return True if both the motor and the pass permit the request. */
static bool _mfoc_app_CanBeginHall(const mfoc_app_t *app, bool reverse)
{
    mfoc_motor_status_t status = {0};
    mfoc_motor_GetStatus(&app->motor, &status);
    if (app->state != MFOC_APP_IDLE || status.state != MFOC_MOTOR_IDLE) {
        return false;
    }
    if (reverse) {
        return app->hall_capturing && app->hall_direction == 0U;
    }
    return !app->hall_capturing;
}

/** @brief Begin a stopped pass or advance to reverse. @param app Owner.
 * @param reverse True for the second pass. @return Capture status. */
static mfoc_result_t _mfoc_app_BeginHall(mfoc_app_t *app, bool reverse)
{
    if (!_mfoc_app_CanBeginHall(app, reverse)) {
        return MFOC_RESULT_INVALID_STATE;
    }
    _mfoc_app_EndHall(app);
    mfoc_comm_hall_sample_t seed = {0};
    const mfoc_result_t rc = mfoc_at32_hall_capture_Begin(&seed);
    if (rc != MFOC_RESULT_OK) { return rc; }
    if (!reverse) { app->hall_pass[1] = (mfoc_app_hall_pass_t){0}; }
    app->hall_direction = reverse ? 1U : 0U;
    mfoc_app_hall_pass_t *pass = &app->hall_pass[app->hall_direction];
    pass->count = 1U;
    pass->incomplete = false;
    pass->tick[0] = seed.tick;
    pass->code[0] = seed.raw_code;
    app->hall_capturing = true;
    return MFOC_RESULT_OK;
}

/** @brief Report a wiring check without an electrical angle reference.
 * @param app Capture owner. @return None. */
static void _mfoc_app_ReportHall(const mfoc_app_t *app)
{
    mfoc_comm_hall_t hall = {0};
    mfoc_comm_hall_report_t report = {0};
    mfoc_comm_HallBegin(&hall);
    for (unsigned int dir = 0U; dir < 2U; ++dir) {
        const mfoc_app_hall_pass_t *pass = &app->hall_pass[dir];
        mfoc_comm_HallStartPass(&hall, dir == 0U);
        for (unsigned int i = 0U; i < pass->count; ++i) {
            const mfoc_comm_hall_sample_t sample = {
                .raw_code = pass->code[i], .tick = pass->tick[i],
            };
            mfoc_comm_HallObserve(&hall, &sample);
        }
    }
    mfoc_comm_HallFinish(&hall, 0U, &report);
    const bool incomplete =
        app->hall_pass[0].incomplete || app->hall_pass[1].incomplete;
    const char *verdict = "insufficient";
    if (incomplete) {
        verdict = "capture incomplete";
    } else if (report.sequence_verdict == MFOC_COMM_VERIFIED) {
        verdict = "verified";
    } else if (report.sequence_verdict == MFOC_COMM_CANDIDATE) {
        verdict = "candidate";
    } else {
        /* Both passes must establish the same six-code cycle. */
    }
    char missing[7] = {0};
    unsigned int n = 0U;
    for (unsigned int code = 1U; code < 7U; ++code) {
        if ((report.missing_code_mask & (1U << code)) != 0U) {
            missing[n] = (char)('0' + code);
            ++n;
        }
    }
    MLOGF(I, "hall %s fwd=%u rev=%u missing_1_to_6=%s jumps=%lu "
        "bad_ticks=%lu seen_0_7=0x%02x\r\n", verdict,
        (unsigned int)app->hall_pass[0].count,
        (unsigned int)app->hall_pass[1].count, n == 0U ? "none" : missing,
        (unsigned long)report.jump_edges, (unsigned long)report.invalid_ticks,
        (unsigned int)(0x81U & ~(unsigned int)report.missing_code_mask));
    if (!incomplete && report.sequence_verdict != MFOC_COMM_INSUFFICIENT) {
        const uint8_t *code = report.raw_order;
        MLOGF(I, "hall order fwd=%u,%u,%u,%u,%u,%u rev=%u,%u,%u,%u,%u,%u\r\n",
            (unsigned int)code[0], (unsigned int)code[1],
            (unsigned int)code[2], (unsigned int)code[3],
            (unsigned int)code[4], (unsigned int)code[5],
            (unsigned int)code[0], (unsigned int)code[5],
            (unsigned int)code[4], (unsigned int)code[3],
            (unsigned int)code[2], (unsigned int)code[1]);
    }
}

/** @brief Print one pass as raw ticks and pin codes. @param app Owner.
 * @param direction Pass index. @return None. */
static void _mfoc_app_PrintHallRaw(const mfoc_app_t *app, uint8_t direction)
{
    const mfoc_app_hall_pass_t *pass = &app->hall_pass[direction];
    MLOGF(I, "hall raw tick_hz=%lu (hex_tick code, first row is seed)\r\n",
          (unsigned long)mfoc_port_tick_frequency());
    for (unsigned int i = 0U; i < pass->count; ++i) {
        const mfoc_tick_t tick = pass->tick[i];
        MLOGF(I, "%08lx%08lx %u\r\n", (unsigned long)(uint32_t)(tick >> 32U),
            (unsigned long)(uint32_t)tick, (unsigned int)pass->code[i]);
    }
}

/** @brief Match exactly one Shell word. @param cursor Argument string.
 * @param word Expected word. @return True if no other arguments follow. */
static bool _mfoc_app_HallWordIs(const char *cursor, const char *word)
{
    return mshell_ConsumeWord(&cursor, word) && mshell_AtEnd(cursor);
}

/** @brief Handle a gate-closed Hall command. @param app Owner.
 * @param cursor Arguments following "motor hall". @return None. */
static void _mfoc_app_CmdHall(mfoc_app_t *app, const char *cursor)
{
    const bool forward = _mfoc_app_HallWordIs(cursor, "forward");
    const bool reverse = _mfoc_app_HallWordIs(cursor, "reverse");
    const char *raw_args = cursor;
    const bool raw = mshell_ConsumeWord(&raw_args, "raw");
    if (forward || reverse) {
        const mfoc_result_t rc = _mfoc_app_BeginHall(app, reverse);
        MLOGF(I, "hall %s result=%d\r\n", reverse ? "reverse" : "forward",
              (int)rc);
    } else if (_mfoc_app_HallWordIs(cursor, "report")) {
        _mfoc_app_EndHall(app);
        _mfoc_app_ReportHall(app);
    } else if (_mfoc_app_HallWordIs(cursor, "cancel")) {
        _mfoc_app_EndHall(app);
        for (unsigned int i = 0U; i < 2U; ++i) {
            app->hall_pass[i].count = 0U;
            app->hall_pass[i].incomplete = false;
        }
        MLOGF(I, "hall cancelled\r\n");
    } else if (!app->hall_capturing && raw &&
               (_mfoc_app_HallWordIs(raw_args, "forward") ||
                _mfoc_app_HallWordIs(raw_args, "reverse"))) {
        _mfoc_app_PrintHallRaw(app,
            _mfoc_app_HallWordIs(raw_args, "reverse") ? 1U : 0U);
    } else {
        MLOGF(I, "motor hall forward | reverse | report | cancel\r\n"
                 "motor hall raw <forward|reverse> (after report)\r\n");
    }
}
#endif

#if MFOC_APP_ENCODER_DIAGNOSTIC
#define MFOC_APP_POSITION_COMMAND "encoder"
/** @brief Print one mechanical encoder sample without changing Motor state.
 * @return None.
 * @note Foreground I2C access only; degrees use integer output. */
static void _mfoc_app_PrintPosition(void)
{
    uint16_t raw = 0U;
    mdi_status_t rc = mdi_g431_encoder_ReadRaw(&raw);
    if (rc != MDI_OK) {
        MLOGF(W, "encoder read failed result=%d\r\n", (int)MFOC_RESULT_IO);
        return;
    }
    uint32_t degrees100 = (raw * 36000U + 2048U) / 4096U;
    MLOGF(I, "encoder raw=%lu angle=%lu.%02lu deg\r\n",
        (unsigned long)raw, (unsigned long)(degrees100 / 100U),
        (unsigned long)(degrees100 % 100U));
}
#elif MFOC_FEEDBACK_ENABLE_POSITION
#define MFOC_APP_POSITION_COMMAND "position"
/** @brief Inspect the board's current electrical feedback in the shell.
 * @return None.
 */
static void _mfoc_app_PrintPosition(void)
{
    mfoc_angle_t angle = {0U};
    mfoc_scalar_t speed = MFOC_ZERO;
    mfoc_result_t rc = MFOC_RESULT_INVALID_STATE;
    if (tMfocApp.state == MFOC_APP_IDLE) {
        __IRQ_SAFE {
            rc = mfoc_port_position(&angle, &speed);
        }
    }
    if (rc != MFOC_RESULT_OK) {
        MLOGF(W, "position read failed result=%d\r\n", (int)rc);
        return;
    }
    MLOGF(I, "position angle_bam=0x%08lx speed_mpu=%ld\r\n",
        (unsigned long)angle.wBam32,
        (long)(1000.0f * mfoc_to_float(speed)));
}
#endif
#ifdef MFOC_APP_POSITION_COMMAND
#define MFOC_APP_POSITION_HELP MFOC_APP_POSITION_COMMAND " | "
#define MFOC_APP_POSITION_LIST MFOC_APP_POSITION_COMMAND "/"
#else
#define MFOC_APP_POSITION_HELP ""
#define MFOC_APP_POSITION_LIST ""
#endif

/** @brief Apply dq current and start only from IDLE.
 * @param d d-axis PU. @param q q-axis PU. @return Command/start result. */
static mfoc_result_t _mfoc_app_Current(float d, float q)
{
    const mfoc_dq_t ref = {mfoc_from_float(d), mfoc_from_float(q)};
    mfoc_motor_status_t status = {0};
    mfoc_result_t rc = MFOC_RESULT_INVALID_STATE;
    __IRQ_SAFE {
        mfoc_motor_GetStatus(&tMfocApp.motor, &status);
        rc = mfoc_motor_SetCurrent(&tMfocApp.motor, &ref);
    }
    if (rc == MFOC_RESULT_OK && status.state == MFOC_MOTOR_IDLE) {
        rc = mfoc_motor_Start(&tMfocApp.motor);
    }
    return rc;
}

/** @brief Apply an electrical-speed PU command and start from IDLE.
 * @param speed_ref Speed reference within the configured limit.
 * @return Command/start result.
 * @note The AT32 control replay calls this local ELF symbol directly. */
__attribute__((noinline))
static mfoc_result_t _mfoc_app_Speed(float speed_ref)
{
    mfoc_motor_status_t status = {0};
    mfoc_result_t rc = MFOC_RESULT_INVALID_STATE;
    mfoc_scalar_t ref = mfoc_from_float(speed_ref);
    __IRQ_SAFE {
        mfoc_motor_GetStatus(&tMfocApp.motor, &status);
        rc = mfoc_motor_SetSpeed(&tMfocApp.motor, ref);
    }
    if (rc == MFOC_RESULT_OK && status.state == MFOC_MOTOR_IDLE) {
        rc = mfoc_motor_Start(&tMfocApp.motor);
    }
    return rc;
}

/** @brief Print a consistent HFI snapshot from the foreground.
 * @return None. No algorithm, encoder read or periodic log is added. */
static void _mfoc_app_PrintHfi(void)
{
#if MFOC_FEEDBACK_ENABLE_HFI
    bool hfi_off = false;
    mfoc_hfi_state_t state = MFOC_HFI_ACQUIRE;
    mfoc_hfi_output_t output = {0};
    mfoc_motor_status_t status = {0};
    uint32_t steps = 0U;
    uint16_t lock = 0U;
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
    uint32_t maximum = 0U;
    bool overrun = false;
#endif
    __IRQ_SAFE {
        hfi_off = tMfocApp.motor.feedback.hfi_mode == MFOC_FEEDBACK_HFI_OFF;
        state = tMfocApp.motor.feedback.hfi.state;
        output = tMfocApp.motor.feedback.hfi_output;
        mfoc_motor_GetStatus(&tMfocApp.motor, &status);
        steps = tMfocApp.motor.feedback.hfi.startup_count;
        lock = tMfocApp.motor.feedback.hfi.lock_count;
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
        maximum = tMfocApp.tIsrTiming.wMaximumTicks;
        overrun = tMfocApp.tIsrTiming.bOverrun;
#endif
    }
    const char *name = "polarity";
    if (hfi_off) { name = "off"; }
    else if (state == MFOC_HFI_ACQUIRE) { name = "acquire"; }
    else if (state == MFOC_HFI_TRACK) { name = "track"; }
    else if (state == MFOC_HFI_FAILED) { name = "failed"; }
    else { /* Polarity identification substate. */ }
    uint32_t angle_mt = (uint32_t)(
        ((uint64_t)output.angle.wBam32 * 1000U) >> 32U);
    int32_t speed_mpu = (int32_t)(mfoc_to_float(output.speed) * 1000.0f);
    MLOGF(I, "hfi state=%s motor=%u valid=%u "
        "angle_mT=%lu speed_mpu=%ld polarity=%u steps=%lu lock=%u"
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
        " isr_win_max=%lu overrun=%u budget=%lu"
#endif
        "\r\n",
        name, (unsigned)status.state,
        (unsigned)(output.valid && status.state == MFOC_MOTOR_RUNNING),
        (unsigned long)angle_mt, (long)speed_mpu,
        (unsigned)MFOC_HFI_ENABLE_POLARITY, (unsigned long)steps,
        (unsigned)lock
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
        , (unsigned long)maximum, (unsigned)overrun,
        (unsigned long)MFOC_ISR_BUDGET_TICKS
#endif
        );
#else
    MLOGF(I, "hfi state=disabled (MFOC_FEEDBACK_ENABLE_HFI=0)\r\n");
#endif
}

/** @brief Print the independent Flux estimate and its configured scales.
 * @return None. This diagnostic does not start or reconfigure control. */
static void _mfoc_app_PrintFlux(void)
{
#if MFOC_FEEDBACK_ENABLE_FLUX
    mfoc_flux_output_t output = {0};
    mfoc_flux_cfg_t cfg = {0};
    mfoc_scalar_t psi = MFOC_ZERO;
    mfoc_motor_status_t status = {0};
    bool available = false;
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
    uint32_t maximum = 0U;
    bool overrun = false;
#endif
    __IRQ_SAFE {
        const mfoc_motor_t *motor = &tMfocApp.motor;
        output = motor->feedback.flux_output;
        cfg = motor->feedback.flux_cfg;
        psi = motor->params.flux;
        mfoc_motor_GetStatus(motor, &status);
        available = status.state == MFOC_MOTOR_RUNNING && !motor->hold_active &&
            motor->previous_core_output_valid && output.valid;
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
        maximum = tMfocApp.tIsrTiming.wMaximumTicks;
        overrun = tMfocApp.tIsrTiming.bOverrun;
#endif
    }
    uint32_t angle_mt = (uint32_t)(
        ((uint64_t)output.angle.wBam32 * 1000U) >> 32U);
    MLOGF(I, "flux motor=%u valid=%u angle_mT=%lu speed_mpu=%ld "
        "psi_mpu=%ld gain_mpu=%ld kp_mpu=%ld ki_mpu=%ld"
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
        " isr_win_max=%lu overrun=%u budget=%lu"
#endif
        "\r\n", (unsigned)status.state, (unsigned)available,
        (unsigned long)angle_mt, (long)(mfoc_to_float(output.speed) * 1000.0f),
        (long)(mfoc_to_float(psi) * 1000.0f),
        (long)(mfoc_to_float(cfg.gain) * 1000.0f),
        (long)(mfoc_to_float(cfg.pll_kp) * 1000.0f),
        (long)(mfoc_to_float(cfg.pll_ki) * 1000.0f)
#if MFOC_ISR_MEASURE && !defined(__NO_USE_LOG__)
        , (unsigned long)maximum, (unsigned)overrun,
        (unsigned long)MFOC_ISR_BUDGET_TICKS
#endif
        );
#else
    MLOGF(I, "flux state=disabled (MFOC_FEEDBACK_ENABLE_FLUX=0)\r\n");
#endif
}

#if MFOC_IDENTIFICATION_ENABLE && defined(MFOC_APP_RS_DIAGNOSTIC)
/** @brief Handle the optional resistance diagnostic.
 * @param cursor Remaining arguments. @return None. */
static void _mfoc_app_Identify(const char *cursor)
{
    if (mshell_ConsumeWord(&cursor, "status") && mshell_AtEnd(cursor)) {
        mfoc_motor_params_t result = {0};
        mfoc_result_t rc = mfoc_motor_GetIdentificationResult(
            &tMfocApp.motor, &result);
        long rs_mohm = rc == MFOC_RESULT_OK ?
            (long)(mfoc_to_float(result.rs) *
                   MFOC_MOTOR_BASE_RESISTANCE_OHM * 1000.0f + 0.5f) : 0L;
        MLOGF(I, "identify state=%u stage=%u result=%d rs_mohm=%ld\r\n",
            (unsigned)tMfocApp.motor.identification.state,
            (unsigned)tMfocApp.motor.identification.stage,
            (int)rc, rs_mohm);
        return;
    }
    if (!mshell_ConsumeWord(&cursor, "rs")) {
        MLOGF(W, "motor identify rs|status\r\n");
        return;
    }
    if (!mshell_AtEnd(cursor)) {
        MLOGF(W, "invalid arguments\r\n");
        return;
    }
    mfoc_result_t rc = mfoc_motor_StartIdentification(&tMfocApp.motor,
        MFOC_IDENTIFICATION_RESISTANCE);
    tMfocApp.result = rc;
    MLOGF(I, "motor identify result=%d\r\n", (int)rc);
}
#endif

/** @brief Apply a reference or start an open-loop sequence.
 * @param cursor Command line. @return False for malformed arguments. */
static bool _mfoc_app_Reference(const char *cursor)
{
    float d = 0.0f;
    float q = 0.0f;
    bool valid = false;
    if (mshell_ConsumeWord(&cursor, "current")) {
        valid = mshell_Parse(&cursor, &d) == MSHELL_PARSE_OK &&
            mshell_Parse(&cursor, &q) == MSHELL_PARSE_OK &&
            mshell_AtEnd(cursor);
        if (valid) {
            tMfocApp.result = _mfoc_app_Current(d, q);
            MLOGF(I, "motor current result=%d\r\n", (int)tMfocApp.result);
            return true;
        }
    } else if (mshell_ConsumeWord(&cursor, "speed")) {
        valid = mshell_Parse(&cursor, &q) == MSHELL_PARSE_OK &&
            mshell_AtEnd(cursor) && isfinite(q);
        if (valid) {
            tMfocApp.result = _mfoc_app_Speed(q);
            MLOGF(I, "motor speed result=%d\r\n", (int)tMfocApp.result);
            return true;
        }
    } else if (mshell_ConsumeWord(&cursor, "openloop")) {
        valid = mshell_Parse(&cursor, &q) == MSHELL_PARSE_OK &&
            mshell_Parse(&cursor, &d) == MSHELL_PARSE_OK &&
            mshell_AtEnd(cursor);
        if (valid) {
            tMfocApp.result = mfoc_motor_OpenLoopStart(&tMfocApp.motor,
                mfoc_from_float(q), mfoc_from_float(d));
            MLOGF(I, "motor openloop result=%d\r\n", (int)tMfocApp.result);
            return true;
        }
    } else if (mshell_ConsumeWord(&cursor, "sensorless")) {
        valid = mshell_Parse(&cursor, &q) == MSHELL_PARSE_OK &&
            mshell_Parse(&cursor, &d) == MSHELL_PARSE_OK &&
            mshell_AtEnd(cursor);
        valid = valid && isfinite(q) && isfinite(d);
        if (valid) {
            tMfocApp.result = mfoc_motor_SensorlessStart(&tMfocApp.motor,
                mfoc_from_float(q), mfoc_from_float(d));
            MLOGF(I, "motor sensorless result=%d\r\n",
                  (int)tMfocApp.result);
            return true;
        }
    } else {
        MLOGF(I, "usage: motor current <id> <iq> | speed <pu> | align\r\n"
            "       motor openloop <speed_pu> <id_pu>\r\n"
            "       motor sensorless <speed_pu> <current_pu>\r\n"
            "       motor hfi [start|status]; motor stop to end\r\n"
            "       motor flux [status]; observer only\r\n"
            "       motor " MFOC_APP_POSITION_HELP
            "stop | clear | status | help\r\n"
#if defined(MFOC_APP_5562_HALL) && MFOC_COMMISSIONING_ENABLE
            "       motor hall (gate-closed Hall check)\r\n"
#endif
            );
        return true;
    }
    return false;
}

/** @brief Dispatch commands with no parameters.
 * @param cursor Command line. @return False on trailing arguments. */
static bool _mfoc_app_Action(const char *cursor)
{
#ifdef MFOC_APP_POSITION_COMMAND
    if (mshell_ConsumeWord(&cursor, MFOC_APP_POSITION_COMMAND)) {
        if (!mshell_AtEnd(cursor)) {
            return false;
        }
        _mfoc_app_PrintPosition();
        return true;
    }
#endif
    if (mshell_ConsumeWord(&cursor, "align")) {
        if (mshell_AtEnd(cursor)) {
            tMfocApp.result = mfoc_motor_AlignStart(&tMfocApp.motor,
                MFOC_SCALAR(0.04f), MFOC_ZERO);
            MLOGF(I, "motor align result=%d\r\n", (int)tMfocApp.result);
            return true;
        }
    } else if (mshell_ConsumeWord(&cursor, "stop")) {
        if (mshell_AtEnd(cursor)) {
            tMfocApp.result = mfoc_motor_Stop(&tMfocApp.motor);
            MLOGF(I, "motor stop result=%d\r\n", (int)tMfocApp.result);
            return true;
        }
    } else if (mshell_ConsumeWord(&cursor, "clear")) {
        if (mshell_AtEnd(cursor)) {
            tMfocApp.result = mfoc_motor_ClearFault(&tMfocApp.motor);
            MLOGF(I, "motor clear result=%d\r\n", (int)tMfocApp.result);
            return true;
        }
    } else if (mshell_ConsumeWord(&cursor, "status")) {
        if (mshell_AtEnd(cursor)) {
            MLOGF(I, "mfoc app state=%u result=%d\r\n",
                (unsigned)tMfocApp.state, (int)tMfocApp.result);
            return true;
        }
    } else {
        return _mfoc_app_Reference(cursor);
    }
    return false;
}

/** @brief Parse Motor commands and execute control or diagnostics.
 * @param args Arguments after motor. @return None. */
static void _mfoc_app_CmdMotor(const char *args)
{
    if (args == NULL) {
        return;
    }
    const char *cursor = args;
#if defined(MFOC_APP_5562_HALL) && MFOC_COMMISSIONING_ENABLE
    if (mshell_ConsumeWord(&cursor, "hall")) {
        _mfoc_app_CmdHall(&tMfocApp, cursor);
        return;
    }
    if (tMfocApp.hall_capturing) {
        const char *command = cursor;
        if (mshell_ConsumeWord(&command, "stop") && mshell_AtEnd(command)) {
            _mfoc_app_EndHall(&tMfocApp);
        } else {
            MLOGF(W, "hall capture active; use motor hall report or cancel\r\n");
            return;
        }
    }
#endif

#if MFOC_IDENTIFICATION_ENABLE && defined(MFOC_APP_RS_DIAGNOSTIC)
    if (mshell_ConsumeWord(&cursor, "identify")) {
        _mfoc_app_Identify(cursor);
        return;
    }
#endif
    if (mshell_ConsumeWord(&cursor, "flux")) {
        if ((mshell_AtEnd(cursor) ||
             mshell_ConsumeWord(&cursor, "status")) && mshell_AtEnd(cursor)) {
            _mfoc_app_PrintFlux();
        } else {
            MLOGF(W, "invalid motor arguments\r\n");
        }
        return;
    } else if (mshell_ConsumeWord(&cursor, "hfi")) {
        if (mshell_AtEnd(cursor) || mshell_ConsumeWord(&cursor, "start")) {
            if (!mshell_AtEnd(cursor)) {
                MLOGF(W, "invalid motor arguments\r\n");
                return;
            }
            tMfocApp.result = mfoc_motor_HfiStart(&tMfocApp.motor);
            MLOGF(I, "motor hfi result=%d\r\n", (int)tMfocApp.result);
        } else if (mshell_ConsumeWord(&cursor, "status") &&
                   mshell_AtEnd(cursor)) {
            _mfoc_app_PrintHfi();
        } else {
            MLOGF(W, "invalid motor arguments\r\n");
        }
        return;
    }
    if (!_mfoc_app_Action(cursor)) {
        MLOGF(W, "invalid motor arguments\r\n");
    }
}

MODUS_SHELL_CMD(motor, _mfoc_app_CmdMotor,
    "MFOC: current/speed/openloop/sensorless/hfi/flux/"
    MFOC_APP_POSITION_LIST "align/stop/status");
#endif
