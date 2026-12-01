/** @file mfoc_waveform_config.h
 * @brief Select the MODUS waveform channels and request same-frame position.
 * Include for all MFOC translation units in the application build. */
#ifndef MFOC_WAVEFORM_CONFIG_H
#define MFOC_WAVEFORM_CONFIG_H

/* Angle diagnostics need the same position read as the control frame. */
#if defined(MWAVEFORM_ENABLE) && MWAVEFORM_ENABLE &&                           \
    defined(MFOC_NUMERIC_FLOAT)
#define MFOC_DEBUG_HFI_WAVEFORM (MFOC_FEEDBACK_ENABLE_HFI &&                   \
    !MFOC_FEEDBACK_ENABLE_FLUX && !MFOC_FEEDBACK_ENABLE_SMO)
#define MFOC_DEBUG_POSITION_WAVEFORM (MFOC_FEEDBACK_ENABLE_POSITION &&         \
    !MFOC_DEBUG_HFI_WAVEFORM)
#else
#define MFOC_DEBUG_HFI_WAVEFORM 0
#define MFOC_DEBUG_POSITION_WAVEFORM 0
#endif

#define MFOC_FEEDBACK_OBSERVE_POSITION MFOC_DEBUG_POSITION_WAVEFORM

#endif
