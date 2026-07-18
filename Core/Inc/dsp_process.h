#ifndef __DSP_PROCESS_H
#define __DSP_PROCESS_H

#include "main.h"

/* ==================== DSP Processing ==================== */
/*
 * Processing pipeline:
 *   1. Convert ADC uint16 -> float32
 *   2. Remove DC offset
 *   3. Apply Hann window
 *   4. arm_rfft_fast_f32 (real FFT)
 *   5. Compute magnitude spectrum
 *   6. Find fundamental frequency bin (closest to test frequency)
 *   7. Extract exact magnitude & phase at fundamental (Hann scalloping correction)
 *   8. Calculate impedance: Z = V/I
 */

typedef struct {
    float32_t mag;       /* Magnitude at fundamental */
    float32_t phase_rad; /* Phase at fundamental, radians */
    float32_t freq_hz;   /* Interpolated frequency */
    uint32_t peak_bin;   /* FFT bin index of fundamental */
} DSP_ChannelResult;

/* Initialize DSP: pre-compute Hann window */
void DSP_Init(void);

/* Process both channels and compute impedance
 * adc1_raw: V_AMP raw ADC buffer (N samples)
 * adc2_raw: I_AMP raw ADC buffer (N samples)
 * test_freq: known excitation frequency in Hz
 * sample_rate: ADC sample rate in Hz
 * result: output LCR result
 */
void DSP_Process(const uint16_t *adc1_raw, const uint16_t *adc2_raw,
                 uint32_t test_freq, uint32_t sample_rate,
                 LCR_Result *result);

/* Extract single-channel result (used for calibration) */
void DSP_ExtractChannel(const uint16_t *raw_data, size_t len,
                        uint32_t test_freq, uint32_t sample_rate,
                        DSP_ChannelResult *chan_result);

#endif /* __DSP_PROCESS_H */
