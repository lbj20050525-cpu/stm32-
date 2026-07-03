#ifndef __AD8232_H
#define __AD8232_H

#include "main.h"

/* ============================================================
 * 外设句柄 (与参考项目一致)
 * ADC1 → PPG Pulse Sensor (PC2, CH8)
 * ADC5 → ECG AD8232        (PA8, CH1)
 * TIM2 → ADC 触发源         (250Hz)
 * DMA1_CH1 → ADC1
 * DMA1_CH2 → ADC5
 * ============================================================ */
extern ADC_HandleTypeDef  hadc1;
extern ADC_HandleTypeDef  hadc5;
extern DMA_HandleTypeDef  hdma_adc1;
extern DMA_HandleTypeDef  hdma_adc5;
extern TIM_HandleTypeDef  htim2;

/* ============================================================
 * DMA 缓冲区 (与参考项目 MIN_SIZE=10 一致)
 * ============================================================ */
#define MIN_SIZE        10      // DMA 每批采样数
#define SIZE            7650    // 主缓冲区 (~30.6s @ 250Hz)
#define BEATS           60      // 最大心跳数

extern uint32_t mini_buffer[MIN_SIZE];          // PPG DMA 目标
extern uint32_t mini_buffer_adc5[MIN_SIZE];     // ECG DMA 目标
extern uint32_t buffer[SIZE];                   // PPG 主缓冲区
extern uint32_t buffer_adc5[SIZE / 2];         // ECG 主缓冲区 (与参考项目一致)
extern uint16_t fullness;                       // 当前累积采样数

/* ============================================================
 * ECG 滚动显示缓冲区 (第二页心跳显示用)
 * ============================================================ */
#define ECG_DISPLAY_SIZE  128   // 一个屏幕宽度的采样点 (250Hz → 0.5s)
extern uint16_t ecg_raw[ECG_DISPLAY_SIZE];     // 原始 ADC 值
extern int16_t  ecg_filtered[ECG_DISPLAY_SIZE]; // 滤波后值
extern volatile uint16_t ecg_write_idx;         // 环形写入索引

/* ============================================================
 * 初始化函数 (与参考项目 MX_xxx_Init 命名一致)
 * ============================================================ */
void MX_DMA_Init(void);
void MX_ADC1_Init(void);
void MX_ADC5_Init(void);
void MX_TIM2_Init(void);

#endif /* __AD8232_H */
