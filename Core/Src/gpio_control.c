#include "gpio_control.h"

/* Initialize all GPIO control pins */
void GPIO_Control_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* GAIN_A0, GAIN_A1, GAIN_A2 — PB0, PB1, PB2 */
    gpio.Pin = AD8231_GAIN_MASK;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(AD8231_GAIN_PORT, &gpio);

    /* VGA_CS1, VGA_CS2 — PB5, PB6 */
    gpio.Pin = AD8231_CS1_PIN | AD8231_CS2_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* MUXA0, MUXA1 — PB3, PB4 */
    gpio.Pin = ADG1609_MUX_MASK;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ADG1609_MUX_PORT, &gpio);

    /* Default: both CS high (disabled), gain=1, MUX=V_AMP */
    HAL_GPIO_WritePin(AD8231_CS1_PORT, AD8231_CS1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AD8231_CS2_PORT, AD8231_CS2_PIN, GPIO_PIN_SET);
    PGA_SetGain(0, 0);   /* gain=1x, both chips */
    MUX_SetChannel(MUX_CH_V_AMP);
}

/* Set AD8231 gain code (0-7) for selected chip(s) */
void PGA_SetGain(uint8_t gain_code, uint8_t cs_sel)
{
    if (gain_code > 7) gain_code = 7;

    /* Set GAIN_A[2:0] pins */
    uint16_t pin_state = 0;
    if (gain_code & 0x01) pin_state |= AD8231_GAIN_A0_PIN;
    if (gain_code & 0x02) pin_state |= AD8231_GAIN_A1_PIN;
    if (gain_code & 0x04) pin_state |= AD8231_GAIN_A2_PIN;

    /* Clear and set gain pins */
    HAL_GPIO_WritePin(AD8231_GAIN_PORT, AD8231_GAIN_MASK, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD8231_GAIN_PORT, pin_state, GPIO_PIN_SET);

    /* Pulse the appropriate CS line to latch gain (AD8231 latches on CS rising edge) */
    if (cs_sel == 0 || cs_sel == 1) {
        HAL_GPIO_WritePin(AD8231_CS1_PORT, AD8231_CS1_PIN, GPIO_PIN_RESET);
        for (volatile int i = 0; i < 10; i++) __NOP();
        HAL_GPIO_WritePin(AD8231_CS1_PORT, AD8231_CS1_PIN, GPIO_PIN_SET);
    }
    if (cs_sel == 0 || cs_sel == 2) {
        HAL_GPIO_WritePin(AD8231_CS2_PORT, AD8231_CS2_PIN, GPIO_PIN_RESET);
        for (volatile int i = 0; i < 10; i++) __NOP();
        HAL_GPIO_WritePin(AD8231_CS2_PORT, AD8231_CS2_PIN, GPIO_PIN_SET);
    }
}

/* Get the actual gain value from code */
uint8_t PGA_GetGain(uint8_t gain_code)
{
    if (gain_code > 7) gain_code = 7;
    return AD8231_GAIN_TABLE[gain_code];
}

/* Select MUX channel */
void MUX_SetChannel(MuxChannel channel)
{
    HAL_GPIO_WritePin(ADG1609_MUX_PORT, ADG1609_MUX_MASK, GPIO_PIN_RESET);
    if (channel & 0x01) HAL_GPIO_WritePin(ADG1609_MUX_PORT, ADG1609_MUX_A0_PIN, GPIO_PIN_SET);
    if (channel & 0x02) HAL_GPIO_WritePin(ADG1609_MUX_PORT, ADG1609_MUX_A1_PIN, GPIO_PIN_SET);
}

/* Auto-range: adjust gain based on signal level
 * Target: keep ADC reading between 500-3500 (out of 4095)
 */
uint8_t PGA_AutoRange(float v_mag_raw)
{
    static uint8_t best_gain = 4; /* start at 16x */
    const float target_min = 500.0f;
    const float target_max = 3500.0f;

    if (v_mag_raw < 10.0f) {
        /* Signal too weak, increase gain */
        if (best_gain < 7) best_gain++;
    } else if (v_mag_raw > target_max) {
        /* Signal too strong, decrease gain */
        if (best_gain > 0) best_gain--;
    } else if (v_mag_raw < target_min && best_gain < 7) {
        best_gain++;
    }

    PGA_SetGain(best_gain, 0);
    return best_gain;
}
