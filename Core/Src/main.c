/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : LCR Meter — Auto-Balancing Bridge Impedance Analyzer
 * @platform       : STM32G474RET6 (NUCLEO-G474RE) @ 144MHz HSI
 * @description    : Measures impedance |Z|, phase, R, L, C using
 *                   AD8231 PGA + ADG1609 MUX + AD8065/AD8606 analog front-end.
 *
 * Architecture:
 *   DAC1 → SINE excitation → DUT (via LCR board J3 SMA)
 *   ADC1 (V_AMP) ← voltage across DUT (J1 SMA)
 *   ADC2 (I_AMP) ← current through DUT (via TIA)
 *   GPIO → AD8231 gain (GAIN_A[2:0], CS1/2)
 *   GPIO → ADG1609 MUX (MUXA[1:0])
 *
 * Measurement:
 *   FFT on V_AMP and I_AMP → magnitude & phase at excitation frequency
 *   |Z| = V_mag / I_mag * R_feedback
 *   Phase = ∠V - ∠I
 *   R = |Z|·cos(θ),  X = |Z|·sin(θ)
 *
 * UART commands (115200):
 *   MEAS [freq]   — measure at specified frequency (default 1kHz)
 *   FREQ [hz]     — set excitation frequency
 *   MODE [Z/R/C/L]— set measurement mode
 *   GAIN [0-7]    — set manual PGA gain
 *   AUTO [on/off] — toggle auto-ranging
 *   INFO          — print current settings
 *   HELP          — show commands
 ******************************************************************************
 */
/* USER CODE END Header */
#include "main.h"
#include "dac_sine.h"
#include "adc_dma.h"
#include "dsp_process.h"
#include "gpio_control.h"
#include "lcr_measure.h"

/* ==================== Global Variables ==================== */
float32_t v_buf[FFT_SIZE];
float32_t i_buf[FFT_SIZE];
char uart_tx_buf[256];

/* ==================== Private Variables ==================== */
static LCR_Config lcr_config;
static char uart_rx_buf[64];
static volatile uint8_t uart_rx_ready = 0;
static uint8_t uart_rx_idx = 0;

/* ==================== System Clock Configuration ==================== */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc_init = {0};
    RCC_ClkInitTypeDef clk_init = {0};

    /* HSI16: HSI16 on, HSI48 off */
    osc_init.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc_init.HSIState = RCC_HSI_ON;
    osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc_init.PLL.PLLState = RCC_PLL_ON;
    osc_init.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc_init.PLL.PLLM = RCC_PLLM_DIV1;       /* HSI / 1 = 16 MHz */
    osc_init.PLL.PLLN = 18;                   /* ×18 = 288 MHz VCO */
    osc_init.PLL.PLLP = RCC_PLLP_DIV2;        /* PLLP = 144 MHz */
    osc_init.PLL.PLLQ = RCC_PLLQ_DIV2;        /* PLLQ = 144 MHz (ADC) */
    osc_init.PLL.PLLR = RCC_PLLR_DIV2;        /* PLLR = 144 MHz (SYSCLK) */
    HAL_RCC_OscConfig(&osc_init);

    /* Clock: SYSCLK=PLLR=144MHz, HCLK=144MHz, PCLK1=144MHz, PCLK2=144MHz */
    clk_init.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                       | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk_init.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk_init.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk_init.APB1CLKDivider = RCC_HCLK_DIV1;
    clk_init.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&clk_init, FLASH_LATENCY_4);

    /* Enable SYSCFG for FPU interrupt handling */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
}

/* ==================== Peripheral Initialization ==================== */
void MX_GPIO_Init(void)
{
    GPIO_Control_Init();  /* AD8231 + ADG1609 control pins */
}

void MX_DMA_Init(void)
{
    /* DMA is initialized in HAL_ADC_MspInit() and HAL_DAC_MspInit()
     * We just need to enable the DMA IRQs and set priorities */
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);  /* ADC DMA */
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 3, 0);  /* DAC DMA */
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
}

void MX_ADC1_Init(void)
{
    ADC_MultiModeTypeDef multimode = {0};

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;  /* 144/4=36MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.GainCompensation = 0;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T2_TRGO;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode = DISABLE;
    HAL_ADC_Init(&hadc1);

    /* Dual mode: Regular Simultaneous, DMA mode 1 */
    multimode.Mode = ADC_DUALMODE_REGSIMULT;
    multimode.DMAAccessMode = ADC_DMAACCESSMODE_12_10_BITS; /* DMA transfers both ADC 32-bit */
    multimode.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_1CYCLE;
    HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode);

    /* ADC1 regular channel: IN1 (PA0) */
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ADC_CHANNEL_1;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset = 0;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

void MX_ADC2_Init(void)
{
    hadc2.Instance = ADC2;
    hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc2.Init.Resolution = ADC_RESOLUTION_12B;
    hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc2.Init.GainCompensation = 0;
    hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc2.Init.LowPowerAutoWait = DISABLE;
    hadc2.Init.ContinuousConvMode = DISABLE;
    hadc2.Init.NbrOfConversion = 1;
    hadc2.Init.DiscontinuousConvMode = DISABLE;
    hadc2.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T2_TRGO;
    hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc2.Init.DMAContinuousRequests = ENABLE;
    hadc2.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc2.Init.OversamplingMode = DISABLE;
    HAL_ADC_Init(&hadc2);

    /* ADC2 regular channel: IN3 (PA6) */
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ADC_CHANNEL_3;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset = 0;
    HAL_ADC_ConfigChannel(&hadc2, &sConfig);
}

void MX_DAC1_Init(void)
{
    hdac1.Instance = DAC1;
    HAL_DAC_Init(&hdac1);

    DAC_ChannelConfTypeDef sConfig = {0};
    sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;     /* TIM6 TRGO */
    sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
    HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1);
}

void MX_TIM2_Init(void)
{
    /* TIM2: ADC trigger timer
     * f_tim2 = 144MHz
     * Period = 144MHz / sample_rate - 1
     * For 2MHz: period = 71
     */
    TIM_MasterConfigTypeDef master_cfg = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 0;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = (SYSTEM_CLOCK / ADC_SAMPLE_RATE) - 1;  /* 71 for 2MHz */
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&htim2);

    /* TIM2 TRGO: update event triggers ADC */
    master_cfg.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master_cfg.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    master_cfg.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim2, &master_cfg);
}

void MX_TIM6_Init(void)
{
    /* TIM6: DAC trigger timer
     * f_tim6 = 144MHz (APB1 timer clock)
     * Default period for 1kHz sine: 144MHz/(256*1kHz)-1 = 561
     * Actual period set dynamically in DAC_Sine_SetFrequency()
     */
    TIM_MasterConfigTypeDef master_cfg = {0};

    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 0;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = DAC_Calc_Period(FREQ_1KHZ);
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&htim6);

    /* TIM6 TRGO: update event triggers DAC */
    master_cfg.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master_cfg.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim6, &master_cfg);
}

void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    HAL_UART_Init(&huart2);

    HAL_NVIC_SetPriority(USART2_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    /* Start UART RX interrupt for single character reception */
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
}

/* ==================== UART Helpers ==================== */
void uart_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(uart_tx_buf, sizeof(uart_tx_buf), fmt, args);
    va_end(args);
    if (len > 0) {
        HAL_UART_Transmit(&huart2, (uint8_t*)uart_tx_buf, len, 100);
    }
}

/* Parse a command from UART */
static void ParseCommand(char *cmd)
{
    char *token = strtok(cmd, " \r\n");

    if (token == NULL) return;

    if (strcmp(token, "MEAS") == 0 || strcmp(token, "meas") == 0) {
        uint32_t freq = FREQ_1KHZ;
        char *arg = strtok(NULL, " \r\n");
        if (arg) freq = (uint32_t)atoi(arg);
        if (freq < 10) freq = 10;
        if (freq > 200000) freq = 200000;

        uart_printf("Measuring at %lu Hz...\r\n", freq);
        LCR_Result *r = LCR_MeasureFrequency(freq);

        if (r->valid) {
            uart_printf("========================================\r\n");
            uart_printf(" LCR Measurement @ %lu Hz\r\n", r->test_freq);
            uart_printf("========================================\r\n");
            uart_printf(" |Z|      = %.3f ohm\r\n", r->impedance);
            uart_printf(" Phase    = %.3f deg\r\n", r->phase_deg);
            uart_printf(" R (ESR)  = %.3f ohm\r\n", r->resistance);
            uart_printf(" X        = %.3f ohm\r\n", r->reactance);
            if (r->capacitance > 0) {
                if (r->capacitance < 1e-6f)
                    uart_printf(" C        = %.3f nF\r\n", r->capacitance * 1e9f);
                else if (r->capacitance < 1e-3f)
                    uart_printf(" C        = %.3f uF\r\n", r->capacitance * 1e6f);
                else
                    uart_printf(" C        = %.3f mF\r\n", r->capacitance * 1e3f);
            }
            if (r->inductance > 0) {
                if (r->inductance < 1.0f)
                    uart_printf(" L        = %.3f uH\r\n", r->inductance * 1e6f);
                else if (r->inductance < 1000.0f)
                    uart_printf(" L        = %.3f mH\r\n", r->inductance * 1e3f);
                else
                    uart_printf(" L        = %.3f H\r\n", r->inductance);
            }
            uart_printf(" Q        = %.3f\r\n", r->quality_factor);
            uart_printf(" D        = %.3f\r\n", r->dissipation);
            uart_printf(" Gain     = %dx\r\n", PGA_GetGain(r->gain_setting));
            uart_printf(" V_mag    = %.1f\r\n", r->v_mag);
            uart_printf(" I_mag    = %.1f\r\n", r->i_mag);
            uart_printf("========================================\r\n");
        } else {
            uart_printf("ERROR: Measurement failed (open circuit?)\r\n");
        }
    }
    else if (strcmp(token, "FREQ") == 0 || strcmp(token, "freq") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            uint32_t freq = (uint32_t)atoi(arg);
            if (freq >= 10 && freq <= 200000) {
                current_test_freq = freq;
                DAC_Sine_SetFrequency(freq);
                uart_printf("Frequency set to %lu Hz\r\n", freq);
            } else {
                uart_printf("Invalid frequency (10-200000 Hz)\r\n");
            }
        } else {
            uart_printf("Current frequency: %lu Hz\r\n", current_test_freq);
        }
    }
    else if (strcmp(token, "MODE") == 0 || strcmp(token, "mode") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            if (arg[0] == 'Z' || arg[0] == 'z') lcr_config.mode = MODE_IMPEDANCE;
            else if (arg[0] == 'R' || arg[0] == 'r') lcr_config.mode = MODE_RESISTANCE;
            else if (arg[0] == 'C' || arg[0] == 'c') lcr_config.mode = MODE_CAPACITANCE;
            else if (arg[0] == 'L' || arg[0] == 'l') lcr_config.mode = MODE_INDUCTANCE;
            else if (arg[0] == 'A' || arg[0] == 'a') lcr_config.mode = MODE_AUTO;
            else { uart_printf("Invalid mode (Z/R/C/L/A)\r\n"); return; }
            uart_printf("Mode set to %s\r\n", LCR_GetModeString(lcr_config.mode));
        }
    }
    else if (strcmp(token, "GAIN") == 0 || strcmp(token, "gain") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            uint8_t gain = (uint8_t)atoi(arg);
            if (gain <= 7) {
                current_gain = gain;
                PGA_SetGain(gain, 0);
                lcr_config.auto_range = 0;
                uart_printf("Gain set to %dx (auto-range OFF)\r\n", PGA_GetGain(gain));
            } else {
                uart_printf("Invalid gain (0-7)\r\n");
            }
        } else {
            uart_printf("Current gain: %dx (code %d)\r\n",
                        PGA_GetGain(current_gain), current_gain);
        }
    }
    else if (strcmp(token, "AUTO") == 0 || strcmp(token, "auto") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg && (arg[0] == 'o' || arg[0] == 'O')) {
            lcr_config.auto_range = 1;
            uart_printf("Auto-range ON\r\n");
        } else {
            lcr_config.auto_range = 0;
            uart_printf("Auto-range OFF\r\n");
        }
    }
    else if (strcmp(token, "INFO") == 0 || strcmp(token, "info") == 0) {
        uart_printf("========================================\r\n");
        uart_printf(" LCR Meter — Auto-Balancing Bridge\r\n");
        uart_printf(" MCU: STM32G474RE @ %lu MHz\r\n", SYSTEM_CLOCK / 1000000);
        uart_printf(" ADC: %lu MHz, FFT: %d pts\r\n", ADC_SAMPLE_RATE / 1000000, FFT_SIZE);
        uart_printf(" Freq: %lu Hz | Gain: %dx | Mode: %s\r\n",
                    current_test_freq, PGA_GetGain(current_gain),
                    LCR_GetModeString(lcr_config.mode));
        uart_printf(" Auto-range: %s\r\n",
                    lcr_config.auto_range ? "ON" : "OFF");
        uart_printf("========================================\r\n");
    }
    else if (strcmp(token, "HELP") == 0 || strcmp(token, "help") == 0) {
        uart_printf("Commands:\r\n");
        uart_printf("  MEAS [freq]  — measure impedance\r\n");
        uart_printf("  FREQ [hz]    — set/get frequency (100,1k,10k,100k)\r\n");
        uart_printf("  MODE [Z/R/C/L/A] — set measurement mode\r\n");
        uart_printf("  GAIN [0-7]   — set manual PGA gain\r\n");
        uart_printf("  AUTO [on/off] — toggle auto-ranging\r\n");
        uart_printf("  INFO         — show status\r\n");
        uart_printf("  HELP         — this message\r\n");
    }
    else {
        uart_printf("Unknown command. Type HELP.\r\n");
    }
}

/* UART RX interrupt callback — received one character */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2) {
        uint8_t ch;
        HAL_UART_Receive(&huart2, &ch, 1, 0);

        if (ch == '\r' || ch == '\n') {
            if (uart_rx_idx > 0) {
                uart_rx_buf[uart_rx_idx] = '\0';
                uart_rx_ready = 1;
                uart_rx_idx = 0;
            }
        } else if (uart_rx_idx < sizeof(uart_rx_buf) - 1) {
            uart_rx_buf[uart_rx_idx++] = ch;
            /* Echo */
            HAL_UART_Transmit(&huart2, &ch, 1, 1);
        }

        __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
    }
}

/* ==================== Main ==================== */
int main(void)
{
    /* HAL init */
    HAL_Init();

    /* System clock: HSI16 → PLL → 144MHz */
    SystemClock_Config();

    /* Initialize peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM6_Init();
    MX_DAC1_Init();
    MX_ADC1_Init();
    MX_ADC2_Init();
    MX_TIM2_Init();
    MX_USART2_UART_Init();

    /* Initialize DSP (Hann window) */
    DSP_Init();

    /* Initialize LCR measurement engine */
    LCR_Init();
    lcr_config.test_frequency = FREQ_1KHZ;
    lcr_config.mode = MODE_AUTO;
    lcr_config.auto_range = 1;
    lcr_config.averaging = 4;
    LCR_Configure(&lcr_config);

    /* Start sine wave output */
    DAC_Sine_Start();

    /* Boot banner */
    uart_printf("\r\n");
    uart_printf("╔══════════════════════════════════════╗\r\n");
    uart_printf("║     LCR Meter — Impedance Analyzer  ║\r\n");
    uart_printf("║     STM32G474RE @ 144 MHz HSI       ║\r\n");
    uart_printf("║     AD8231 PGA + ADG1609 MUX        ║\r\n");
    uart_printf("║     Type HELP for commands          ║\r\n");
    uart_printf("╚══════════════════════════════════════╝\r\n");
    uart_printf("Ready. Default: 1kHz, auto-range.\r\n\r\n");

    while (1)
    {
        /* Process UART commands */
        if (uart_rx_ready) {
            ParseCommand(uart_rx_buf);
            uart_rx_ready = 0;
        }
    }
}
