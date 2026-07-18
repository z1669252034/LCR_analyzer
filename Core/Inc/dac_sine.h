#ifndef __DAC_SINE_H
#define __DAC_SINE_H

#include "main.h"

/* ==================== DAC Sine Wave Generation ==================== */
/* Pre-computed sine table (12-bit, 0-4095 centered at 2048)
 * sine_table[i] = 2048 + 2047 * sin(2*pi*i / SINE_TABLE_SIZE)
 * Generated externally or at init time.
 */
extern const uint16_t sine_table[SINE_TABLE_SIZE];

/* Initialize DAC + TIM6 + DMA for sine wave output */
void DAC_Sine_Init(uint32_t frequency_hz);

/* Change the sine wave frequency (reconfigures TIM6 period) */
void DAC_Sine_SetFrequency(uint32_t frequency_hz);

/* Start sine wave output */
void DAC_Sine_Start(void);

/* Stop sine wave output (idle at mid-scale) */
void DAC_Sine_Stop(void);

/* Calculate TIM6 period for a given sine frequency */
static inline uint32_t DAC_Calc_Period(uint32_t freq_hz)
{
    /* f_TIM6 = SINE_TABLE_SIZE * freq_hz */
    /* TIM6_period = DAC_TIMER_CLK / f_TIM6 - 1 */
    uint32_t ftim = SINE_TABLE_SIZE * freq_hz;
    if (ftim == 0) return 0;
    uint32_t period = DAC_TIMER_CLK / ftim;
    if (period < 2) period = 2;  /* minimum period */
    return period - 1;
}

#endif /* __DAC_SINE_H */
