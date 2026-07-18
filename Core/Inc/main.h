#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include "arm_math.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>

/* ==================== System Clock ==================== */
#define SYSTEM_CLOCK        144000000UL

/* ==================== ADC Sampling ==================== */
#define ADC_SAMPLE_RATE     2000000UL    /* 2MHz */
#define ADC_BUFFER_SIZE     4096         /* per channel */
#define ADC_HALF_SIZE       (ADC_BUFFER_SIZE / 2)
#define ADC_DMA_CHUNK       (ADC_BUFFER_SIZE * 2) /* dual ADC: 2 samples per trigger */

/* ==================== FFT ==================== */
#define FFT_SIZE            4096
#define FFT_HALF            (FFT_SIZE / 2)

/* ==================== DAC Sine Table ==================== */
#define SINE_TABLE_SIZE     256
#define DAC_TIMER           TIM6
#define DAC_TIMER_CLK       144000000UL

/* ==================== Measurement Frequencies (Hz) ==================== */
#define FREQ_100HZ          100
#define FREQ_1KHZ           1000
#define FREQ_10KHZ          10000
#define FREQ_100KHZ         100000

/* ==================== AD8231 Gain Control ==================== */
/* GAIN_A[2:0] mapping:
 *   000 = 1x    001 = 2x    010 = 4x    011 = 8x
 *   100 = 16x   101 = 32x   110 = 64x   111 = 128x
 */
#define AD8231_GAIN_PORT        GPIOB
#define AD8231_GAIN_A0_PIN      GPIO_PIN_0
#define AD8231_GAIN_A1_PIN      GPIO_PIN_1
#define AD8231_GAIN_A2_PIN      GPIO_PIN_2
#define AD8231_GAIN_MASK        (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2)

/* VGA chip selects (active low) */
#define AD8231_CS1_PORT         GPIOB
#define AD8231_CS1_PIN          GPIO_PIN_5
#define AD8231_CS2_PORT         GPIOB
#define AD8231_CS2_PIN          GPIO_PIN_6

/* ==================== ADG1609 MUX Control ==================== */
#define ADG1609_MUX_PORT        GPIOB
#define ADG1609_MUX_A0_PIN      GPIO_PIN_3
#define ADG1609_MUX_A1_PIN      GPIO_PIN_4
#define ADG1609_MUX_MASK        (GPIO_PIN_3 | GPIO_PIN_4)

/* MUX channels (ADG1609 is 4:1 diff mux) */
typedef enum {
    MUX_CH_V_AMP = 0,      /* A[1:0]=00: V_AMP (voltage across DUT) */
    MUX_CH_I_AMP = 1,      /* A[1:0]=01: I_AMP (current through DUT) */
    MUX_CH_TIA   = 2,      /* A[1:0]=10: TIA_OUT */
    MUX_CH_CAL   = 3       /* A[1:0]=11: calibration */
} MuxChannel;

/* ==================== Pin Assignments ==================== */
/* DAC: SINE output */
#define SINE_DAC            DAC1
#define SINE_DAC_CHANNEL    DAC_CHANNEL_1
#define SINE_GPIO_PORT      GPIOA
#define SINE_GPIO_PIN       GPIO_PIN_4

/* ADC1: V_AMP input */
#define V_AMP_ADC           ADC1
#define V_AMP_ADC_CHANNEL   ADC_CHANNEL_1
#define V_AMP_GPIO_PORT     GPIOA
#define V_AMP_GPIO_PIN      GPIO_PIN_0

/* ADC2: I_AMP input */
#define I_AMP_ADC           ADC2
#define I_AMP_ADC_CHANNEL   ADC_CHANNEL_3
#define I_AMP_GPIO_PORT     GPIOA
#define I_AMP_GPIO_PIN      GPIO_PIN_6

/* UART */
#define UART_PORT           USART2
#define UART_BAUD           115200UL

/* ==================== Measurement Modes ==================== */
typedef enum {
    MODE_IMPEDANCE = 0,  /* Measure |Z| and phase */
    MODE_RESISTANCE,     /* Measure R */
    MODE_CAPACITANCE,    /* Measure C */
    MODE_INDUCTANCE,     /* Measure L */
    MODE_AUTO            /* Auto-detect */
} MeasureMode;

/* ==================== LCR Measurement Result ==================== */
typedef struct {
    float impedance;       /* |Z| in ohms */
    float phase_deg;       /* Phase in degrees (-90 to +90) */
    float resistance;      /* R in ohms, series model */
    float reactance;       /* X in ohms, series model */
    float capacitance;     /* C in farads (series), 0 if inductive */
    float inductance;      /* L in henries (series), 0 if capacitive */
    float quality_factor;  /* Q = |X|/R */
    float dissipation;     /* D = R/|X| = 1/Q */
    float v_mag;           /* V_AMP magnitude (raw FFT) */
    float i_mag;           /* I_AMP magnitude (raw FFT) */
    float v_phase;         /* V_AMP phase at fund */
    float i_phase;         /* I_AMP phase at fund */
    uint32_t test_freq;    /* Excitation frequency used */
    uint8_t gain_setting;  /* PGA gain code [0..7] */
    uint8_t valid;         /* Result valid flag */
} LCR_Result;

/* ==================== Global Variables ==================== */
extern volatile uint8_t adc_data_ready;
extern volatile uint16_t adc_buffer[ADC_DMA_CHUNK];  /* interleaved ADC1/ADC2 */
extern float32_t v_buf[FFT_SIZE];     /* V_AMP float buffer */
extern float32_t i_buf[FFT_SIZE];     /* I_AMP float buffer */
extern float32_t hann_window[FFT_SIZE]; /* Pre-computed Hann window */
extern uint32_t current_test_freq;
extern uint8_t current_gain;
extern LCR_Result g_lcr_result;
extern char uart_tx_buf[256];

/* HAL handles */
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern DAC_HandleTypeDef hdac1;
extern DMA_HandleTypeDef hdma_adc1;
extern DMA_HandleTypeDef hdma_dac1;
extern TIM_HandleTypeDef htim2;     /* ADC trigger timer */
extern TIM_HandleTypeDef htim6;     /* DAC trigger timer */
extern UART_HandleTypeDef huart2;

/* ==================== Function Declarations ==================== */
void SystemClock_Config(void);
void MX_GPIO_Init(void);
void MX_DMA_Init(void);
void MX_ADC1_Init(void);
void MX_ADC2_Init(void);
void MX_DAC1_Init(void);
void MX_TIM2_Init(void);
void MX_TIM6_Init(void);
void MX_USART2_UART_Init(void);

void uart_printf(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
