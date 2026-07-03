/**
 * stm32g4xx_it.c 鈥?涓柇鏈嶅姟绋嬪簭
 * 浠庡師濮?Keil 椤圭洰绉绘锛屾彁渚?DMA/ADC/TIM/UART 涓柇澶勭悊
 *
 * 娉ㄦ剰: SysTick/SVC/PendSV/HardFault 绛夌郴缁熷紓甯哥敱 RT-Thread 鍐呮牳鎻愪緵锛屼笉鑳介噸澶嶅畾涔? */

#include "main.h"
#include "hardware/ad8232.h"
#include <rtconfig.h>
#include <rtthread.h>

/* 澶栭儴鍙ユ焺澹版槑 */
extern DMA_HandleTypeDef hdma_adc1;
extern DMA_HandleTypeDef hdma_adc5;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc5;
extern TIM_HandleTypeDef htim6;
extern TIM_HandleTypeDef htim7;
extern UART_HandleTypeDef huart1;

/* ============================================================
 * DMA1 CH1 鈥?ADC1 (PPG Pulse Sensor)
 * ============================================================ */
void DMA1_Channel1_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_DMA_IRQHandler(&hdma_adc1);
    rt_interrupt_leave();
}

/* ============================================================
 * DMA1 CH2 鈥?ADC5 (ECG AD8232)
 * ============================================================ */
void DMA1_Channel2_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_DMA_IRQHandler(&hdma_adc5);
    rt_interrupt_leave();
}

/* ============================================================
 * ADC1/ADC2 涓柇
 * ============================================================ */
void ADC1_2_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_ADC_IRQHandler(&hadc1);
    rt_interrupt_leave();
}

/* ============================================================
 * ADC5 涓柇
 * ============================================================ */
void ADC5_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_ADC_IRQHandler(&hadc5);
    rt_interrupt_leave();
}

/* ============================================================
 * TIM6 鈥?30s 蹇冪巼鍛ㄦ湡澶勭悊
 * ============================================================ */
void TIM6_DAC_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_TIM_IRQHandler(&htim6);
    rt_interrupt_leave();
}

/* ============================================================
 * TIM7 鈥?5s 琛€鍘嬪懆鏈熷鐞? * ============================================================ */
void TIM7_DAC_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_TIM_IRQHandler(&htim7);
    rt_interrupt_leave();
}

/* ============================================================
 * USART1 鈥?HC-05 钃濈墮鎺ユ敹涓柇
 * 閫氳繃 HAL_UART_IRQHandler 鈫?HAL_UART_RxCpltCallback 鍥炶皟
 * ============================================================ */
#ifndef BSP_USING_UART1
void USART1_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_UART_IRQHandler(&huart1);
    rt_interrupt_leave();
}
#endif
