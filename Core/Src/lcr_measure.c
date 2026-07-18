#include "lcr_measure.h"
#include "dac_sine.h"
#include "adc_dma.h"
#include "dsp_process.h"
#include "gpio_control.h"

static LCR_Config g_config;
static LCR_Result g_result;
static LCR_State g_state = LCR_STATE_IDLE;

LCR_Result g_lcr_result;
uint32_t current_test_freq = FREQ_1KHZ;
uint8_t current_gain = 4;  /* Start at 16x */

/* Initialize LCR measurement engine */
void LCR_Init(void)
{
    g_config.test_frequency = FREQ_1KHZ;
    g_config.mode = MODE_AUTO;
    g_config.auto_range = 1;
    g_config.averaging = 4;
    g_state = LCR_STATE_IDLE;
}

/* Configure measurement parameters */
void LCR_Configure(LCR_Config *config)
{
    if (config) {
        g_config = *config;
    }
}

/* Run measurement at a specific frequency (blocking) */
LCR_Result* LCR_MeasureFrequency(uint32_t freq_hz)
{
    g_config.test_frequency = freq_hz;
    return LCR_Measure();
}

/* Run one complete measurement cycle */
LCR_Result* LCR_Measure(void)
{
    memset(&g_result, 0, sizeof(g_result));

    /* Step 1: Set up excitation frequency */
    g_state = LCR_STATE_SETUP_FREQ;
    DAC_Sine_SetFrequency(g_config.test_frequency);
    HAL_Delay(10);  /* Let DAC stabilize */

    /* Step 2: Set initial gain (mid-range) */
    g_state = LCR_STATE_SETUP_GAIN;
    if (g_config.auto_range) {
        current_gain = 4;  /* Start at 16x */
    }
    PGA_SetGain(current_gain, 0);
    HAL_Delay(1);

    /* Step 3: Acquire data */
    g_state = LCR_STATE_ACQUIRE;
    ADC_Start();

    /* Wait for DMA half-complete */
    uint32_t timeout = 1000;  /* 1 second timeout */
    while (!adc_data_ready && timeout > 0) {
        HAL_Delay(1);
        timeout--;
    }

    if (timeout == 0) {
        g_state = LCR_STATE_ERROR;
        ADC_Stop();
        return &g_result;
    }

    /* Get the completed half-buffer */
    uint16_t *adc1_data, *adc2_data;
    uint8_t half = current_half;
    ADC_GetHalfBuffer(&adc1_data, &adc2_data, half);
    adc_data_ready = 0;  /* Clear flag after reading */

    /* We have enough data, stop ADC for now */
    ADC_Stop();

    /* Step 4: Process */
    g_state = LCR_STATE_PROCESS;

    /* Check signal level for auto-ranging */
    if (g_config.auto_range) {
        /* Quick check: compute rough magnitude */
        float32_t rough_max = 0.0f;
        for (int i = 0; i < ADC_HALF_SIZE; i++) {
            float32_t v = (float32_t)adc1_data[i];
            if (v > rough_max) rough_max = v;
        }

        current_gain = PGA_AutoRange(rough_max);

        /* Re-acquire with adjusted gain if needed */
        if (current_gain != 4) {  /* Re-acquire */
            ADC_Start();
            timeout = 1000;
            while (!adc_data_ready && timeout > 0) {
                HAL_Delay(1);
                timeout--;
            }
            half = current_half;
            ADC_GetHalfBuffer(&adc1_data, &adc2_data, half);
            adc_data_ready = 0;
            ADC_Stop();
        }
    }

    g_result.gain_setting = current_gain;

    /* DSP processing */
    DSP_Process(adc1_data, adc2_data,
                g_config.test_frequency, ADC_SAMPLE_RATE,
                &g_result);

    /* Step 5: Output */
    g_state = LCR_STATE_OUTPUT;
    g_lcr_result = g_result;
    g_state = LCR_STATE_IDLE;

    return &g_lcr_result;
}

/* Get current state */
LCR_State LCR_GetState(void)
{
    return g_state;
}

/* Get string for measurement mode */
const char* LCR_GetModeString(MeasureMode mode)
{
    switch (mode) {
        case MODE_IMPEDANCE: return "IMPEDANCE";
        case MODE_RESISTANCE: return "RESISTANCE";
        case MODE_CAPACITANCE: return "CAPACITANCE";
        case MODE_INDUCTANCE: return "INDUCTANCE";
        case MODE_AUTO: return "AUTO";
        default: return "UNKNOWN";
    }
}
