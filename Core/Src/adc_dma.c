#include "adc_dma.h"

/* DMA buffer: 32-bit words, each = ADC1[15:0] | ADC2[31:16] */
volatile uint32_t adc_buffer_raw[ADC_BUFFER_SIZE];
volatile uint8_t adc_data_ready = 0;
volatile uint8_t current_half = 0;

/* De-interleaved half-buffer storage */
static uint16_t adc1_half[ADC_HALF_SIZE];
static uint16_t adc2_half[ADC_HALF_SIZE];

void ADC_DMA_Init(void)
{
    /* Peripherals initialized in MX_ADC1/2_Init(), MX_DMA_Init(), MX_TIM2_Init() */
}

void ADC_Start(void)
{
    adc_data_ready = 0;
    current_half = 0;

    /* Start TIM2 to generate ADC trigger pulses */
    HAL_TIM_Base_Start(&htim2);

    /* Start ADC2 first (slave), then ADC1 master with DMA */
    HAL_ADC_Start(&hadc2);
    HAL_ADCEx_MultiModeStart_DMA(&hadc1,
                                  (uint32_t*)adc_buffer_raw,
                                  ADC_BUFFER_SIZE);
}

void ADC_Stop(void)
{
    HAL_ADCEx_MultiModeStop_DMA(&hadc1);
    HAL_ADC_Stop(&hadc2);
    HAL_TIM_Base_Stop(&htim2);
}

/* Extract de-interleaved data from a half of the DMA buffer */
void ADC_GetHalfBuffer(uint16_t **adc1_data, uint16_t **adc2_data, uint8_t half)
{
    uint32_t start_idx = half ? ADC_HALF_SIZE : 0;

    for (uint32_t i = 0; i < ADC_HALF_SIZE; i++) {
        uint32_t word = adc_buffer_raw[start_idx + i];
        adc1_half[i] = (uint16_t)(word & 0xFFFF);          /* ADC1: bits[15:0] */
        adc2_half[i] = (uint16_t)((word >> 16) & 0xFFFF);  /* ADC2: bits[31:16] */
    }

    *adc1_data = adc1_half;
    *adc2_data = adc2_half;
}

/* DMA Half-Transfer Complete Callback */
void HAL_ADCEx_MultiModeHalfConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) {
        current_half = 0;
        adc_data_ready = 1;
    }
}

/* DMA Full-Transfer Complete Callback */
void HAL_ADCEx_MultiModeConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) {
        current_half = 1;
        adc_data_ready = 1;
    }
}
