/**
 * ad8232.c — 双 ADC 采集
 *
 * ADC1 CH8 (PC2) → PPG Pulse Sensor, DMA1_CH1
 * ADC5 CH1 (PA8) → ECG AD8232,       DMA1_CH2
 * TIM2 250Hz TRGO → 同时触发两个 ADC
 *
 * 时钟配置:
 *   SYSCLK = 48MHz, HCLK = 24MHz, APB1 = 24MHz
 *   定时器时钟 = 24MHz
 *   TIM2 = 24MHz / 480 / 200 = 250Hz
 */

#include "ad8232.h"
#include <string.h>

/* ============================================================
 * 外设句柄
 * ============================================================ */
ADC_HandleTypeDef  hadc1;
ADC_HandleTypeDef  hadc5;
DMA_HandleTypeDef  hdma_adc1;
DMA_HandleTypeDef  hdma_adc5;
TIM_HandleTypeDef  htim2;

/* ============================================================
 * DMA 缓冲区 (与参考项目一致)
 * ============================================================ */
uint32_t mini_buffer[MIN_SIZE]      = {0};  // PPG DMA 目标
uint32_t mini_buffer_adc5[MIN_SIZE] = {0};  // ECG DMA 目标
uint32_t buffer[SIZE]               = {0};  // PPG 主缓冲区
uint32_t buffer_adc5[SIZE / 2]     = {0};  // ECG 主缓冲区 (与参考项目 SIZE/2 一致)
uint16_t fullness = 0;

/* ECG 滚动显示缓冲区 */
uint16_t ecg_raw[ECG_DISPLAY_SIZE] = {0};
int16_t  ecg_filtered[ECG_DISPLAY_SIZE] = {0};
volatile uint16_t ecg_write_idx = 0;


/* ============================================================
 * MX_DMA_Init — DMA 基础设施 (与参考项目一致)
 * ============================================================ */
void MX_DMA_Init(void)
{
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* DMA1 Channel1 — ADC1 */
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    /* DMA1 Channel2 — ADC5 */
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    /* ADC 中断 */
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);

    HAL_NVIC_SetPriority(ADC5_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(ADC5_IRQn);
}

/* ============================================================
 * MX_ADC1_Init — PPG Pulse Sensor (PC2, CH8)
 * 与参考项目 ADC1 配置一致
 * ============================================================ */
void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    ADC_MultiModeTypeDef multimode = {0};

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV8;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.GainCompensation      = 0;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIG_T2_TRGO;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests  = ENABLE;
    hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode      = DISABLE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    /* ADC multi-mode: 独立模式 (与参考项目一致) */
    multimode.Mode = ADC_MODE_INDEPENDENT;
    if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK) Error_Handler();

    sConfig.Channel      = ADC_CHANNEL_8;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
    sConfig.SingleDiff   = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
}

/* ============================================================
 * MX_ADC5_Init — ECG AD8232 (PA8, CH1)
 * 与参考项目 ADC5 配置一致
 * ============================================================ */
void MX_ADC5_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc5.Instance                   = ADC5;
    hadc5.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV8;
    hadc5.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc5.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc5.Init.GainCompensation      = 0;
    hadc5.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc5.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    hadc5.Init.LowPowerAutoWait      = DISABLE;
    hadc5.Init.ContinuousConvMode    = DISABLE;
    hadc5.Init.NbrOfConversion       = 1;
    hadc5.Init.DiscontinuousConvMode = DISABLE;
    hadc5.Init.ExternalTrigConv      = ADC_EXTERNALTRIG_T2_TRGO;
    hadc5.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc5.Init.DMAContinuousRequests  = ENABLE;
    hadc5.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    hadc5.Init.OversamplingMode      = DISABLE;
    if (HAL_ADC_Init(&hadc5) != HAL_OK) Error_Handler();

    sConfig.Channel      = ADC_CHANNEL_1;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
    sConfig.SingleDiff   = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc5, &sConfig) != HAL_OK) Error_Handler();
}

/* ============================================================
 * MX_TIM2_Init — 250Hz ADC 触发源
 * TIM2 时钟 = 24MHz (APB1=24MHz, 预分频=1, 不翻倍)
 * PSC=480-1 → 24MHz/480=50kHz
 * ARR=200-1 → 50kHz/200=250Hz
 * ============================================================ */
void MX_TIM2_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 479;       // 48MHz/480=100kHz
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 399;       // 100kHz/400=250Hz
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_ENABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
        Error_Handler();
}

