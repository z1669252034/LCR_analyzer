#include "main.h"
#include "adc_dma.h"

extern DMA_HandleTypeDef hdma_adc1;
extern DMA_HandleTypeDef hdma_dac1;

/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

void NMI_Handler(void) { while (1) {} }
void HardFault_Handler(void) { while (1) {} }
void MemManage_Handler(void) { while (1) {} }
void BusFault_Handler(void) { while (1) {} }
void UsageFault_Handler(void) { while (1) {} }
void DebugMon_Handler(void) {}
void SysTick_Handler(void) { HAL_IncTick(); }

/******************************************************************************/
/*           STM32G4xx Peripherals Interrupt Handlers                         */
/******************************************************************************/

/* DMA1 Channel1: ADC1 dual mode */
void DMA1_Channel1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc1);
}

/* DMA1 Channel2: DAC1 */
void DMA1_Channel2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_dac1);
}

/* ADC1 and ADC2 shared IRQ */
void ADC1_2_IRQHandler(void)
{
    HAL_ADC_IRQHandler(&hadc1);
    HAL_ADC_IRQHandler(&hadc2);
}

/* TIM2: ADC trigger timer */
void TIM2_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim2);
}

/* USART2 */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}
