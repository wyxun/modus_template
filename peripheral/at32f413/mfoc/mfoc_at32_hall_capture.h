/**
 * @file mfoc_at32_hall_capture.h
 * @brief Gate-closed access to the F413 raw Hall capture queue.
 * @author Codex
 * @date 2026-12-04
 */
#ifndef MFOC_AT32_HALL_CAPTURE_H
#define MFOC_AT32_HALL_CAPTURE_H

#include "mfoc_types.h"

#if defined(MFOC_APP_5562_HALL) && MSHELL_ENABLE && MFOC_COMMISSIONING_ENABLE
#include "mfoc_comm_hall.h"

/** @brief Reserve the queue with the bridge closed and sample the seed level.
 * @param seed Raw initial pin level and tick. @return Capture status. */
mfoc_result_t mfoc_at32_hall_capture_Begin(mfoc_comm_hall_sample_t *seed);

/** @brief Consume one raw edge without applying the installed sector table.
 * @param sample Output edge. @param available Whether one was delivered.
 * @return IO if the capture lost any edges. */
mfoc_result_t mfoc_at32_hall_capture_Read(mfoc_comm_hall_sample_t *sample,
                                        bool *available);

/** @brief Release the queue and restore ordinary Hall feedback.
 * @param complete Whether all captured edges were delivered.
 * @return Result of restoring Hall feedback from the current raw level. */
mfoc_result_t mfoc_at32_hall_capture_End(bool *complete);
#endif
#endif
