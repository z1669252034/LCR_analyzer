#include "dsp_process.h"
#include "gpio_control.h"

/* Pre-computed Hann window coefficients */
float32_t hann_window[FFT_SIZE];
static float32_t fft_input[FFT_SIZE];   /* Reusable FFT input buffer */
static float32_t fft_output[FFT_SIZE];  /* FFT output (complex interleaved) */

/* Initialize DSP: pre-compute Hann window */
void DSP_Init(void)
{
    for (int i = 0; i < FFT_SIZE; i++) {
        hann_window[i] = 0.5f - 0.5f * arm_cos_f32(2.0f * PI * i / (FFT_SIZE - 1));
    }
}

/* Remove DC offset from a float buffer */
static void RemoveDC(float32_t *buf, size_t len)
{
    float32_t mean = 0.0f;
    for (size_t i = 0; i < len; i++) {
        mean += buf[i];
    }
    mean /= (float32_t)len;
    for (size_t i = 0; i < len; i++) {
        buf[i] -= mean;
    }
}

/* Apply Hann window to float buffer */
static void ApplyWindow(float32_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        buf[i] *= hann_window[i];
    }
}

/* Find peak bin near expected frequency */
static uint32_t FindPeakBin(const float32_t *mag_spectrum, size_t half_len,
                            uint32_t test_freq, uint32_t sample_rate)
{
    /* Calculate expected bin */
    float32_t expected_bin = (float32_t)test_freq * FFT_SIZE / (float32_t)sample_rate;
    int32_t center = (int32_t)(expected_bin + 0.5f);
    int32_t search_range = 5;  /* search +/-5 bins */

    /* Clamp search range */
    int32_t start = center - search_range;
    int32_t end = center + search_range;
    if (start < 1) start = 1;
    if (end >= (int32_t)half_len) end = half_len - 1;

    /* Find bin with maximum magnitude in search range */
    float32_t max_mag = 0.0f;
    uint32_t peak_bin = center;
    for (int32_t i = start; i <= end; i++) {
        if (mag_spectrum[i] > max_mag) {
            max_mag = mag_spectrum[i];
            peak_bin = (uint32_t)i;
        }
    }
    return peak_bin;
}

/* Hann scalloping correction for amplitude */
static float32_t HannAmplitudeCorrection(float32_t delta)
{
    /* Correction factor for Hann window:
     * A_corrected = A_measured / correction
     * correction = sinc(pi*delta) / (1 - delta^2)  (approximately)
     * More precisely: pi * delta * (1 - delta^2) / sin(pi * delta)
     */
    if (fabsf(delta) < 0.001f) return 1.0f;
    float32_t pi_delta = PI * delta;
    float32_t correction = pi_delta * (1.0f - delta * delta) / sinf(pi_delta);
    return correction;
}

/* Extract phase from complex FFT output at a specific bin */
static float32_t GetPhaseBin(const float32_t *fft_complex, uint32_t bin)
{
    /* CMSIS RFFT stores output as: [Re0, Re1, Re2, ..., Re(N/2), Im(N/2-1), ..., Im1]
     * For bin k (0 < k < N/2): Re = fft_complex[2*k], Im = fft_complex[2*k+1]
     * Actually CMSIS stores as packed: [R0, R1, R2,...R(N/2), 0, I(N/2-1),...I1]
     * For k > 0 and k < N/2: Re = fft_output[k], Im = fft_output[FFT_SIZE - k]
     * Wait, let me double check. arm_rfft_fast_f32 output format:
     * output[0] = real[0]
     * output[1] = real[N/2]
     * output[2*k] and output[2*k+1] for k=1..N/2-1 are complex pairs? No.
     *
     * ARM CMSIS RFFT format:
     * output[0] = R[0]
     * output[1] = R[1]
     * ...
     * output[N/2] = R[N/2]
     * output[N/2 + 1] = I[N/2 - 1]
     * output[N/2 + 2] = I[N/2 - 2]
     * ...
     * output[N-1] = I[1]
     */
    float32_t re, im;
    if (bin == 0) {
        re = fft_complex[0];
        im = 0.0f;
    } else if (bin == (FFT_SIZE / 2)) {
        re = fft_complex[1];
        im = 0.0f;
    } else {
        re = fft_complex[bin];
        im = fft_complex[FFT_SIZE - bin];
    }
    return atan2f(im, re);
}

/* Get magnitude at a specific bin */
static float32_t GetMagBin(const float32_t *fft_complex, uint32_t bin)
{
    float32_t re, im;
    if (bin == 0) {
        re = fft_complex[0];
        im = 0.0f;
    } else if (bin == (FFT_SIZE / 2)) {
        re = fft_complex[1];
        im = 0.0f;
    } else {
        re = fft_complex[bin];
        im = fft_complex[FFT_SIZE - bin];
    }
    return sqrtf(re * re + im * im);
}

/* Frequency interpolation using 3-point parabolic method */
static float32_t InterpolateFreq(const float32_t *mag, uint32_t peak_bin, uint32_t sample_rate)
{
    if (peak_bin == 0 || peak_bin >= (FFT_SIZE / 2 - 1)) {
        return (float32_t)peak_bin * (float32_t)sample_rate / (float32_t)FFT_SIZE;
    }
    float32_t a = mag[peak_bin - 1];
    float32_t b = mag[peak_bin];
    float32_t c = mag[peak_bin + 1];
    float32_t denom = 2.0f * b - a - c;
    float32_t delta = 0.0f;
    if (fabsf(denom) > 1e-9f) {
        delta = (a - c) / (2.0f * denom);
    }
    float32_t bin_fractional = (float32_t)peak_bin + delta;
    return bin_fractional * (float32_t)sample_rate / (float32_t)FFT_SIZE;
}

/* Process a single channel: raw ADC -> float -> DC remove -> window -> FFT -> result */
void DSP_ExtractChannel(const uint16_t *raw_data, size_t len,
                        uint32_t test_freq, uint32_t sample_rate,
                        DSP_ChannelResult *chan_result)
{
    if (len > FFT_SIZE) len = FFT_SIZE;

    /* Convert to float */
    for (size_t i = 0; i < len; i++) {
        fft_input[i] = (float32_t)raw_data[i];
    }

    /* Zero-pad if needed */
    for (size_t i = len; i < FFT_SIZE; i++) {
        fft_input[i] = 0.0f;
    }

    /* Remove DC */
    RemoveDC(fft_input, FFT_SIZE);

    /* Apply Hann window */
    ApplyWindow(fft_input, FFT_SIZE);

    /* Real FFT */
    arm_rfft_fast_instance_f32 rfft_inst;
    arm_rfft_fast_init_f32(&rfft_inst, FFT_SIZE);
    arm_rfft_fast_f32(&rfft_inst, fft_input, fft_output, 0);

    /* Compute magnitude spectrum */
    float32_t mag[FFT_HALF];
    mag[0] = fabsf(fft_output[0]);
    mag[FFT_HALF - 1] = fabsf(fft_output[1]);
    for (uint32_t k = 1; k < FFT_HALF - 1; k++) {
        float32_t re = fft_output[k];
        float32_t im = fft_output[FFT_SIZE - k];
        mag[k] = sqrtf(re * re + im * im);
    }

    /* Find fundamental peak */
    uint32_t peak_bin = FindPeakBin(mag, FFT_HALF, test_freq, sample_rate);

    /* Interpolate frequency */
    chan_result->freq_hz = InterpolateFreq(mag, peak_bin, sample_rate);

    /* Get magnitude at peak bin (with Hann correction) */
    float32_t bin_expected = (float32_t)test_freq * FFT_SIZE / (float32_t)sample_rate;
    float32_t delta = (float32_t)peak_bin - bin_expected;
    float32_t correction = HannAmplitudeCorrection(delta);
    chan_result->mag = GetMagBin(fft_output, peak_bin) * correction;

    /* Get phase at fundamental */
    chan_result->phase_rad = GetPhaseBin(fft_output, peak_bin);

    chan_result->peak_bin = peak_bin;
}

/* Process both channels and compute LCR result */
void DSP_Process(const uint16_t *adc1_raw, const uint16_t *adc2_raw,
                 uint32_t test_freq, uint32_t sample_rate,
                 LCR_Result *result)
{
    DSP_ChannelResult v_chan, i_chan;

    /* Extract V channel */
    DSP_ExtractChannel(adc1_raw, ADC_BUFFER_SIZE, test_freq, sample_rate, &v_chan);

    /* Extract I channel */
    DSP_ExtractChannel(adc2_raw, ADC_BUFFER_SIZE, test_freq, sample_rate, &i_chan);

    result->v_mag = v_chan.mag;
    result->v_phase = v_chan.phase_rad;
    result->i_mag = i_chan.mag;
    result->i_phase = i_chan.phase_rad;
    result->test_freq = test_freq;

    /* Calculate impedance: Z = V / I */
    if (i_chan.mag < 0.001f) {
        result->valid = 0;
        result->impedance = 1e9f;  /* Very high Z (open circuit) */
        result->phase_deg = 0.0f;
        result->resistance = 1e9f;
        result->reactance = 0.0f;
        result->capacitance = 0.0f;
        result->inductance = 0.0f;
        result->quality_factor = 0.0f;
        result->dissipation = 0.0f;
        return;
    }

    /* |Z| = V_mag / I_mag  (scaled by TIA feedback resistor, assumed 1kΩ) */
    /* TODO: Scale by actual PGA gain and TIA R_feedback */
    float32_t tia_rf = 1000.0f;  /* TIA feedback resistor = 1kΩ (R10) */
    float32_t pga_gain = (float32_t)PGA_GetGain(current_gain);
    float32_t impedance = (v_chan.mag / (i_chan.mag * pga_gain)) * tia_rf;

    /* Phase difference: V phase - I phase */
    float32_t phase_rad = v_chan.phase_rad - i_chan.phase_rad;
    /* Wrap to [-PI, PI] */
    while (phase_rad > PI) phase_rad -= 2.0f * PI;
    while (phase_rad < -PI) phase_rad += 2.0f * PI;
    float32_t phase_deg = phase_rad * 180.0f / PI;

    /* Series model: Rs = |Z|*cos(θ), Xs = |Z|*sin(θ) */
    float32_t rs = impedance * cosf(phase_rad);
    float32_t xs = impedance * sinf(phase_rad);

    /* Derive C or L from Xs at test frequency */
    float32_t omega = 2.0f * PI * (float32_t)test_freq;
    float32_t capacitance = 0.0f;
    float32_t inductance = 0.0f;
    if (fabsf(xs) > 1e-6f && omega > 0.0f) {
        if (xs < 0.0f) {
            /* Capacitive: X = -1/(ωC) → C = -1/(ω*X) */
            capacitance = -1.0f / (omega * xs);
        } else {
            /* Inductive: X = ωL → L = X/ω */
            inductance = xs / omega;
        }
    }

    /* Q = |Xs|/Rs, D = Rs/|Xs| */
    float32_t quality = 0.0f;
    float32_t dissipation = 0.0f;
    if (fabsf(xs) > 1e-9f) {
        quality = fabsf(xs / rs);
        dissipation = rs / fabsf(xs);
    }

    result->valid = 1;
    result->impedance = impedance;
    result->phase_deg = phase_deg;
    result->resistance = rs;
    result->reactance = xs;
    result->capacitance = capacitance;
    result->inductance = inductance;
    result->quality_factor = quality;
    result->dissipation = dissipation;
}
