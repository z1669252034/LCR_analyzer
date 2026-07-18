#ifndef __ADC_DMA_H
#define __ADC_DMA_H

#include "main.h"

/* ==================== Dual ADC DMA Sampling ==================== */
/*
 * ADC1 (Master) + ADC2 (Slave) in Dual Regular Simultaneous Mode
 * TIM2 triggers both ADCs simultaneously.
 * DMA reads 32-bit words from ADC1_DR:
 *   bits[15:0]  = ADC1 data (V_AMP)
 *   bits[31:16] = ADC2 data (I_AMP)
 *
 * Circular double-buffer: half-transfer and full-transfer interrupts.
 * adc_buffer_raw holds half_num_words ADC samples per channel.
 * ADC_DMA_WORDS = total 32-bit words in DMA buffer.
 */

/* DMA buffer: 32-bit words, each containing ADC1[15:0] + ADC2[31:16] */
extern volatile uint32_t adc_buffer_raw[ADC_BUFFER_SIZE];
extern volatile uint32_t *adc_buffer_raw_ptr;

/* De-interleaved float buffers for DSP */
extern volatile uint8_t adc_data_ready;
extern volatile uint8_t current_half;

/* Get de-interleaved channel data from a half-buffer
 * half: 0 = first half, 1 = second half
 * adc1_data, adc2_data: pointers to static uint16_t arrays
 */
void ADC_GetHalfBuffer(uint16_t **adc1_data, uint16_t **adc2_data, uint8_t half);

/* Initialize ADC1/ADC2 for dual mode */
void ADC_DMA_Init(void);

/* Start continuous ADC sampling */
void ADC_Start(void);

/* Stop ADC sampling */
void ADC_Stop(void);

/* Convert raw ADC to voltage */
static inline float ADC_To_Voltage(uint16_t raw)
{
    return (float)raw * 3.3f / 4095.0f;
}

#endif /* __ADC_DMA_H */
