#include "dac_sine.h"
#include <math.h>

/* 12-bit sine table centered at mid-scale (2048) */
const uint16_t sine_table[SINE_TABLE_SIZE] = {
    2048, 2098, 2148, 2198, 2248, 2298, 2348, 2398,
    2447, 2496, 2545, 2594, 2642, 2690, 2737, 2784,
    2831, 2877, 2923, 2968, 3013, 3057, 3100, 3143,
    3185, 3226, 3267, 3307, 3346, 3385, 3423, 3460,
    3496, 3532, 3566, 3600, 3633, 3665, 3696, 3726,
    3755, 3783, 3810, 3836, 3862, 3886, 3909, 3931,
    3952, 3972, 3991, 4009, 4026, 4041, 4056, 4069,
    4081, 4092, 4102, 4110, 4118, 4124, 4129, 4133,
    4136, 4137, 4137, 4136, 4134, 4130, 4126, 4120,
    4112, 4104, 4095, 4084, 4072, 4059, 4045, 4030,
    4013, 3996, 3977, 3958, 3937, 3915, 3892, 3868,
    3844, 3818, 3791, 3763, 3734, 3705, 3674, 3643,
    3610, 3577, 3543, 3508, 3472, 3436, 3399, 3361,
    3322, 3283, 3243, 3202, 3161, 3119, 3077, 3034,
    2991, 2947, 2903, 2858, 2813, 2768, 2722, 2676,
    2630, 2583, 2537, 2490, 2443, 2396, 2349, 2302,
    2255, 2208, 2161, 2114, 2067, 2021, 1974, 1928,
    1882, 1837, 1791, 1747, 1702, 1658, 1615, 1572,
    1529, 1487, 1446, 1405, 1365, 1325, 1286, 1248,
    1211, 1174, 1138, 1103, 1069, 1035, 1003, 971,
    941, 911, 882, 854, 828, 802, 777, 754,
    731, 710, 689, 670, 652, 635, 619, 604,
    591, 578, 567, 557, 548, 540, 534, 528,
    524, 521, 519, 518, 518, 520, 523, 527,
    532, 538, 546, 554, 564, 575, 587, 600,
    615, 630, 647, 665, 683, 703, 724, 746,
    769, 793, 818, 844, 871, 898, 927, 956,
    987, 1018, 1050, 1083, 1116, 1150, 1185, 1221,
    1257, 1294, 1331, 1369, 1408, 1447, 1486, 1526,
    1567, 1608, 1649, 1691, 1733, 1775, 1817, 1860,
    1903, 1946, 1989, 2032, 2075, 2118, 2161, 2204,
    2247, 2289, 2331, 2373, 2415, 2456, 2497, 2537
};

/* Configure DAC1 with TIM6 + DMA for sine output */
void DAC_Sine_Init(uint32_t frequency_hz)
{
    /* TIM6 is configured in MX_TIM6_Init() */
    /* DAC1 is configured in MX_DAC1_Init() */
    /* DMA for DAC1 is configured in MX_DMA_Init() */

    /* Set initial frequency */
    DAC_Sine_SetFrequency(frequency_hz);
}

/* Change sine frequency by updating TIM6 period */
void DAC_Sine_SetFrequency(uint32_t frequency_hz)
{
    if (frequency_hz < 10) frequency_hz = 10;
    if (frequency_hz > 200000) frequency_hz = 200000;

    current_test_freq = frequency_hz;

    uint32_t period = DAC_Calc_Period(frequency_hz);

    /* Stop TIM6, update period, restart */
    HAL_TIM_Base_Stop(&htim6);
    __HAL_TIM_SET_AUTORELOAD(&htim6, period);
    __HAL_TIM_SET_COUNTER(&htim6, 0);
    HAL_TIM_Base_Start(&htim6);

    /* Start DAC DMA */
    HAL_DAC_Start_DMA(&hdac1, SINE_DAC_CHANNEL,
                      (uint32_t*)sine_table, SINE_TABLE_SIZE,
                      DAC_ALIGN_12B_R);
}

void DAC_Sine_Start(void)
{
    HAL_TIM_Base_Start(&htim6);
    HAL_DAC_Start_DMA(&hdac1, SINE_DAC_CHANNEL,
                      (uint32_t*)sine_table, SINE_TABLE_SIZE,
                      DAC_ALIGN_12B_R);
}

void DAC_Sine_Stop(void)
{
    HAL_DAC_Stop_DMA(&hdac1, SINE_DAC_CHANNEL);
    HAL_TIM_Base_Stop(&htim6);
}
