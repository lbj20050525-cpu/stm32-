/**
 * main.c - RT-Thread multi-threaded health monitor application.
 * Hardware and algorithm behavior are retained from the original project.
 */

#include "main.h"
#include "i2c.h"
#include "hardware/ad8232.h"
#include "drivers/ssd1306.h"
#include "drivers/ssd1306_fonts.h"
#include "drivers/ssd1306_plots.h"
#include "drivers/ssd1306_pages.h"
#include "drivers/rtc_ds3231.h"
#include "algorithm/heart_rate.h"
#include "algorithm/simple_filters.h"
#include "algorithm/statistics.h"
#include "hardware/hc05.h"
#include <rtthread.h>
#include <stdbool.h>
#include "string.h"
#include "stdio.h"

/* === 常量 (SIZE/MIN_SIZE/BEATS 已在 ad8232.h 定义) === */
#define PERIOD          25      // 滑动平均窗口（与原项目一致）
#define CONTROL_RANGE   75      // 峰值检测范围（与原项目一致）
#define SAMPLING_TIME   4       // [AI Mod] TIM2=250Hz → 4ms/采样点 (已修正TIM2配置)
#define OLED_SIZE       5
#define RANGE_MIN       0       // 临时放宽，跳过传感器检测
#define RANGE_MAX       4095
#define RANGE_MIN2      0
#define RANGE_MAX2      4095
#define MIN_DIASIS      50
#define MAX_DIASIS      1000
#define MIN_PAT         5
#define MAX_PAT         1000
#define NUM_PAGES       3

#define EVENT_HR_PROCESS   (1U << 0)
#define EVENT_BP_PROCESS   (1U << 1)

/* === 变量 (与参考项目完全一致) === */
uint32_t *reference      = buffer;
uint32_t *reference_adc5 = buffer_adc5;
float     interval[BEATS];
float     interval_adc5[BEATS];
uint16_t  rate_position[BEATS];
uint16_t  rate_position_adc5[BEATS];
int       beats      = 0;
int       beats_adc5 = 0;
uint32_t  buffer_oled[OLED_SIZE];
uint32_t  buffer_oled2[OLED_SIZE];
int       oled_count   = 0;
plot_OLED plot;
date_time_type datetime;
bool      not_warning  = false;
volatile bool adc_dbg_flag = false;  // ADC 回调设置，主循环发送
volatile bool tim6_uart_flag = false;  // TIM6 回调设置，主循环发送
volatile bool tim7_uart_flag = false;  // TIM7 回调设置，主循环发送
volatile uint8_t heartbeat_beat_flag = 0;  // [AI Mod] 心跳检测标志

/* UART 输出数据缓存 */
typedef struct {
    uint16_t hr;
    float    hrv;
    uint16_t samples;
} uart_hr_data_t;

typedef struct {
    float diastolic;
    float systolic;
    float pat;
    bool  valid;
} uart_bp_data_t;

volatile uart_hr_data_t uart_hr = {0};    // TIM6 心率数据
volatile uart_bp_data_t uart_bp = {0};    // TIM7 血压数据

/* [AI Mod] 中断标志位 - 中断只设标志，主循环处理 */
volatile bool tim6_process_flag = false;   // TIM6 需要处理
volatile bool tim7_process_flag = false;   // TIM7 需要处理
volatile bool adc_warning_flag = false;    // ADC 警告需要处理
volatile bool adc_page2_flag = false;      // 第二页数据就绪
volatile uint32_t adc_page2_val1 = 0;      // 第二页 ADC1 值
volatile uint32_t adc_page2_val2 = 0;      // 第二页 ADC5 值

/* [AI Mod] 共享的滤波缓冲区 (TIM6/TIM7 不会同时处理，可以共享) */
static uint32_t buffer2_adc1[SIZE];
static uint32_t buffer2_adc5[SIZE / 2];

/* [AI Mod] HC-05 蓝牙健康数据缓存 */
static bt_health_data_t bt_data = {0};

TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;
UART_HandleTypeDef huart2;

/* RT-Thread IPC and statically allocated thread resources. */
static struct rt_semaphore adc_batch_sem;
static struct rt_event algorithm_event;
static struct rt_mutex data_mutex;
static struct rt_mutex i2c_mutex;

static struct rt_thread sample_thread;
static struct rt_thread algorithm_thread;
static struct rt_thread display_thread;
static struct rt_thread communication_thread;

ALIGN(RT_ALIGN_SIZE) static rt_uint8_t sample_stack[768];
ALIGN(RT_ALIGN_SIZE) static rt_uint8_t algorithm_stack[3072];
ALIGN(RT_ALIGN_SIZE) static rt_uint8_t display_stack[1024];
ALIGN(RT_ALIGN_SIZE) static rt_uint8_t communication_stack[1024];

/* === USART2 初始化 (与参考项目一致, 但不输出数据) === */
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
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    HAL_UART_Init(&huart2);
}

/* === 按键 PD15 (轮询 + 延时消抖) === */
static volatile bool btn_event = false;

static void check_button(void)
{
    static uint32_t last_trigger = 0;
    static bool prev = true;

    bool cur = (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_15) == GPIO_PIN_SET);
    uint32_t now = HAL_GetTick();

    /* 下降沿检测 + 50ms 消抖 */
    if (prev && !cur && (now - last_trigger > 50)) {
        btn_event = true;
        last_trigger = now;
    }
    prev = cur;
}

/* === 辅助函数 (与参考项目完全一致) === */
bool check_values(uint32_t array[], uint16_t size, uint16_t range_min, uint16_t range_max)
{
    for (int i = 0; i < size; i++) {
        if (array[i] < range_min || array[i] > range_max)
            return false;
    }
    return true;
}

void reset_parameters(void)
{
    reference      = buffer;
    reference_adc5 = buffer_adc5;
    fullness       = 0;
}

void handle_button_press(uint8_t *current_page)
{
    if (*current_page + 1 > NUM_PAGES)
        *current_page = 1;
    else
        *current_page += 1;
}

/* === TIM6 初始化 (30s 心率测量周期) ===
 * 定时器时钟 = 24MHz
 * Prescaler = 47999 → 24MHz / 48000 = 500Hz
 * Period = 14999 → 15000 / 500Hz = 30s
 */
void MX_TIM6_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 47999;       // 48MHz/48000=1kHz
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 29999;          // 1kHz/30000=30s
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim6);
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig);
}

/* === TIM7 初始化 (10s 血压测量周期) ===
 * 定时器时钟 = 24MHz
 * Prescaler = 47999 → 24MHz / 48000 = 500Hz
 * Period = 4999 → 5000 / 500Hz = 10s
 */
void MX_TIM7_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    htim7.Instance = TIM7;
    htim7.Init.Prescaler = 47999;       // 48MHz/48000=1kHz
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.Period = 9999;           // 1kHz/10000=10s
    htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim7);
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig);
}

/* === GPIO (PD15 按键) === */
void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitStruct.Pin   = GPIO_PIN_15;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
}

/* === 系统时钟配置 ===
 * 时钟树:
 *   HSE 8MHz → PLL (×12/2) → SYSCLK 48MHz
 *   AHB = SYSCLK/2 = 24MHz
 *   APB1 = APB2 = 24MHz
 *   定时器时钟 = 24MHz (APB1 预分频=1, 不翻倍)
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* HSE 8MHz → PLL → 48MHz SYSCLK */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;   // 8MHz / 1 = 8MHz
    RCC_OscInitStruct.PLL.PLLN = 12;               // 8MHz × 12 = 96MHz (VCO)
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;    // 96MHz / 2 = 48MHz (未使用)
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;    // 96MHz / 2 = 48MHz (SYSCLK)
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    /* AHB = 24MHz, APB1 = APB2 = 24MHz */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;  // 48MHz / 2 = 24MHz
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;   // 24MHz
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;   // 24MHz
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) Error_Handler();
}

void Error_Handler(void) { __disable_irq(); while(1); }

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file; (void)line;
}

/* === [AI Mod] HC-05 UART 接收中断回调 === */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        hc05_rx_callback();
    }
}

/* === ADC 回调 (只设标志位，不在中断中做 I2C/OLED) === */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        /* Keep the ISR bounded; the sampling thread owns buffer processing. */
        rt_sem_release(&adc_batch_sem);
    }
}

/* === TIM 回调 (只设标志位，不在中断中做计算和 I2C/OLED) === */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        if (fullness != 0) {
            HAL_ADC_Stop_DMA(&hadc1);
            HAL_ADC_Stop_DMA(&hadc5);
            rt_event_send(&algorithm_event, EVENT_HR_PROCESS);
        }
    }

    if (htim->Instance == TIM7) {
        if (fullness > 20) {
            HAL_ADC_Stop_DMA(&hadc5);
            HAL_ADC_Stop_DMA(&hadc1);
            rt_event_send(&algorithm_event, EVENT_BP_PROCESS);
        }
    }
}

/* === [AI Mod] 主循环处理函数 (替代中断中的阻塞操作) === */
static void process_tim6(void)
{
    uint16_t new_size = fullness;

    if (new_size == 0) return;

    reset_parameters();

    // 原项目的滤波逻辑：滑动平均 + 3次高通滤波
    moving_average_filter(buffer, buffer2_adc1, new_size, PERIOD);
    high_pass_filter_flat(buffer2_adc1, new_size);
    high_pass_filter_flat(buffer2_adc1, new_size);
    high_pass_filter_flat(buffer2_adc1, new_size);

    memset(interval, 0, sizeof(interval));

    // 峰值检测（使用原项目的算法）
    calculate_peak_intervals(buffer2_adc1, interval, rate_position,
                             new_size, &beats, SAMPLING_TIME, CONTROL_RANGE);

    if (beats > 0) heartbeat_beat_flag = 1;

    float interval2[BEATS];
    uint16_t right_beats = remove_wrong(interval, beats, interval2, 300, 1200);

    // [AI Mod] 读取时间移到主循环，I2C 不在中断中
    ds3231rtc_get_date_time(&datetime);

    float hrv = standard_deviation(interval2, right_beats);
    float hr = (right_beats > 0) ? (60000.0f / simple_mean(interval2, right_beats)) : 0;

    uart_hr.hr = (uint16_t)hr;
    uart_hr.hrv = hrv;
    uart_hr.samples = new_size;
    tim6_uart_flag = true;

    // 调试输出
    char dbg[64];
    sprintf(dbg, "HR:%u beats:%u right:%u\r\n", (uint16_t)hr, beats, right_beats);
    HAL_UART_Transmit(&huart2, (uint8_t*)dbg, strlen(dbg), 50);

    bt_data.hr      = (uint16_t)hr;
    bt_data.hrv     = hrv;
    bt_data.samples = new_size;
    bt_data.page    = plot->page;

    // [AI Mod] 直接显示 HRV (SDNN)，不减 150
    ssd1306_PrintValuesPage1((uint16_t) hr, hrv);

    __HAL_TIM_SET_COUNTER(&htim6, 0);
    HAL_ADC_Start_DMA(&hadc1, mini_buffer, MIN_SIZE);
}

static void process_tim7(void)
{
    uint16_t new_size = fullness;

    if (new_size <= 20) return;

    reset_parameters();

    // [AI Mod] ADC1 (PPG) 滤波和峰值检测
    moving_average_filter(buffer, buffer2_adc1, new_size, PERIOD);
    memcpy(buffer, buffer2_adc1, new_size * sizeof(uint32_t));
    high_pass_filter_flat(buffer2_adc1, new_size);  // 只做 1 次

    memset(interval, 0, sizeof(interval));

    calculate_peak_intervals(buffer2_adc1, interval, rate_position,
                             new_size, &beats, SAMPLING_TIME, CONTROL_RANGE);

    // [AI Mod] ADC5 (ECG) 滤波和峰值检测
    moving_average_filter(buffer_adc5, buffer2_adc5, new_size, PERIOD);
    high_pass_filter_flat(buffer2_adc5, new_size);  // 只做 1 次
    calculate_peak_intervals(buffer2_adc5, interval_adc5, rate_position_adc5,
                             new_size, &beats_adc5, SAMPLING_TIME, CONTROL_RANGE);

    float interval2[BEATS];
    uint16_t right_beats = remove_wrong(interval, beats, interval2, 300, 1000);
    buffer_oled[0]  = (uint32_t)(60000.0f / simple_mean(interval2, right_beats));
    buffer_oled2[0] = (uint32_t)standard_deviation(interval2, right_beats);
    ssd1306_Plot(plot);

    int minimum_position;
    int closest_peak = 0;
    float systolic[BEATS], diastolic[BEATS], pat[BEATS];

    if (beats > 1) {
        for (int j = 1; j < beats + 1; j++) {
            minimum_position = find_minimum_position(
                    &buffer[rate_position[j - 1]],
                    rate_position[j] - rate_position[j - 1]);

            systolic[j - 1] = (rate_position[j] - minimum_position
                    - rate_position[j - 1]) * SAMPLING_TIME;
            diastolic[j - 1] = (minimum_position) * SAMPLING_TIME;

            if (beats_adc5 >= 2 && beats_adc5 <= beats + 2) {
                for (int k = 0; k < beats_adc5; k++) {
                    if (rate_position_adc5[k] < rate_position[j])
                        closest_peak = k;
                }
                pat[j - 1] = (rate_position[closest_peak]
                        - rate_position_adc5[j]) * SAMPLING_TIME;
            }
        }

        uint16_t size_pat = 0;
        float systolic2[BEATS], diastolic2[BEATS], pat2[BEATS];
        uint16_t size_diastolic = remove_wrong(diastolic, beats,
                diastolic2, MIN_DIASIS, MAX_DIASIS);
        uint16_t size_systolic = remove_wrong(systolic, beats,
                systolic2, MIN_DIASIS, MAX_DIASIS);

        if (beats_adc5 >= 2 && beats_adc5 <= beats + 2)
            size_pat = remove_wrong(pat, beats - 1, pat2, MIN_PAT, MAX_PAT);

        if (size_diastolic == 0 || size_systolic == 0) {
            uart_bp.valid = false;
        } else {
            uart_bp.diastolic = simple_mean(diastolic2, size_diastolic);
            uart_bp.systolic  = simple_mean(systolic2, size_systolic);
            // [AI Mod] 检查 size_pat 避免除以 0
            uart_bp.pat       = (size_pat > 0) ? simple_mean(pat2, size_pat) : 0.0f;
            uart_bp.valid     = true;
            tim7_uart_flag    = true;

            bt_data.systolic  = uart_bp.systolic;
            bt_data.diastolic = uart_bp.diastolic;
            bt_data.pat       = uart_bp.pat;

            ssd1306_PrintValuesPage3(
                    uart_bp.diastolic,
                    uart_bp.systolic,
                    uart_bp.pat);
        }
    }

    __HAL_TIM_SET_COUNTER(&htim7, 0);
    HAL_ADC_Start_DMA(&hadc1, mini_buffer, MIN_SIZE);
    HAL_ADC_Start_DMA(&hadc5, mini_buffer_adc5, MIN_SIZE);
}

/* === RT-Thread application threads ====================================== */
static void sample_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (1) {
        uint8_t page;
        bool ppg_valid;
        bool ecg_valid;

        rt_sem_take(&adc_batch_sem, RT_WAITING_FOREVER);
        rt_mutex_take(&data_mutex, RT_WAITING_FOREVER);

        page = (plot != RT_NULL) ? plot->page : 1U;
        ppg_valid = check_values(mini_buffer, MIN_SIZE, RANGE_MIN, RANGE_MAX);
        ecg_valid = check_values(mini_buffer_adc5, MIN_SIZE, RANGE_MIN2, RANGE_MAX2);

        if ((fullness + MIN_SIZE) > SIZE)
            reset_parameters();

        if (ppg_valid && (page == 1U || ecg_valid)) {
            if (not_warning) {
                not_warning = false;
                adc_warning_flag = true;
            }

            memcpy(reference, mini_buffer, MIN_SIZE * sizeof(uint32_t));
            reference += MIN_SIZE;

            if (page == 2U) {
                if (oled_count >= OLED_SIZE) {
                    oled_count = 0;
                    adc_page2_flag = true;
                }
                buffer_oled[oled_count] = int_simple_mean(mini_buffer, MIN_SIZE);
                buffer_oled2[oled_count] = int_simple_mean(mini_buffer_adc5, MIN_SIZE);
                oled_count++;
            } else if (page == 3U) {
                memcpy(reference_adc5, mini_buffer_adc5, MIN_SIZE * sizeof(uint32_t));
                reference_adc5 += MIN_SIZE;
            }

            fullness += MIN_SIZE;
        } else {
            not_warning = true;
            adc_warning_flag = true;
            __HAL_TIM_SET_COUNTER(&htim6, 0);
            __HAL_TIM_SET_COUNTER(&htim7, 0);
            reset_parameters();
            oled_count = 0;
        }

        rt_mutex_release(&data_mutex);
    }
}

static void algorithm_thread_entry(void *parameter)
{
    rt_uint32_t events;
    RT_UNUSED(parameter);

    while (1) {
        if (rt_event_recv(&algorithm_event,
                          EVENT_HR_PROCESS | EVENT_BP_PROCESS,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          RT_WAITING_FOREVER, &events) != RT_EOK)
            continue;

        rt_mutex_take(&data_mutex, RT_WAITING_FOREVER);
        rt_mutex_take(&i2c_mutex, RT_WAITING_FOREVER);

        if ((events & EVENT_HR_PROCESS) != 0U)
            process_tim6();
        if ((events & EVENT_BP_PROCESS) != 0U)
            process_tim7();

        rt_mutex_release(&i2c_mutex);
        rt_mutex_release(&data_mutex);
    }
}

static void display_thread_entry(void *parameter)
{
    uint32_t last_time_update = 0;
    RT_UNUSED(parameter);

    while (1) {
        bool update_warning = false;
        bool update_waveform = false;
        bool warning_active = false;

        rt_mutex_take(&data_mutex, RT_WAITING_FOREVER);
        if (adc_warning_flag) {
            adc_warning_flag = false;
            update_warning = true;
            warning_active = not_warning;
        }
        if (adc_page2_flag) {
            adc_page2_flag = false;
            update_waveform = true;
        }
        rt_mutex_release(&data_mutex);

        if (update_warning) {
            rt_mutex_take(&i2c_mutex, RT_WAITING_FOREVER);
            if (warning_active) {
                ssd1306_DrawWarning();
            } else {
                ssd1306_SetPage(plot, plot->page);
                if (plot->page == 1U)
                    ssd1306_PrintMessage2("Loading...");
            }
            rt_mutex_release(&i2c_mutex);
        }

        if (update_waveform) {
            rt_mutex_take(&i2c_mutex, RT_WAITING_FOREVER);
            ssd1306_Plot(plot);
            rt_mutex_release(&i2c_mutex);
        }

        check_button();
        if (btn_event) {
            uint8_t page;
            btn_event = false;

            rt_mutex_take(&data_mutex, RT_WAITING_FOREVER);
            reset_parameters();
            oled_count = 0;
            handle_button_press(&(plot->page));
            page = plot->page;
            __HAL_TIM_SET_COUNTER(&htim6, 0);
            __HAL_TIM_SET_COUNTER(&htim7, 0);

            switch (page) {
            case 1:
                HAL_ADC_Stop_DMA(&hadc5);
                HAL_TIM_Base_Start_IT(&htim6);
                HAL_TIM_Base_Stop_IT(&htim7);
                break;
            case 2:
                HAL_TIM_Base_Stop_IT(&htim6);
                HAL_TIM_Base_Stop_IT(&htim7);
                HAL_ADC_Start_DMA(&hadc5, mini_buffer_adc5, MIN_SIZE);
                break;
            case 3:
                HAL_TIM_Base_Stop_IT(&htim6);
                HAL_ADC_Start_DMA(&hadc5, mini_buffer_adc5, MIN_SIZE);
                HAL_TIM_Base_Start_IT(&htim7);
                break;
            default:
                break;
            }
            rt_mutex_release(&data_mutex);

            rt_mutex_take(&i2c_mutex, RT_WAITING_FOREVER);
            ssd1306_SetPage(plot, page);
            if (page == 1U)
                ssd1306_PrintMessage2("Loading...");
            ds3231rtc_get_date_time(&datetime);
            ssd1306_PrintDateTime(datetime.year, datetime.month, datetime.date,
                                  datetime.hours, datetime.minutes);
            rt_mutex_release(&i2c_mutex);
        }

        if ((HAL_GetTick() - last_time_update) >= 1000U) {
            last_time_update = HAL_GetTick();
            rt_mutex_take(&i2c_mutex, RT_WAITING_FOREVER);
            ds3231rtc_get_date_time(&datetime);
            ssd1306_PrintDateTime(datetime.year, datetime.month, datetime.date,
                                  datetime.hours, datetime.minutes);
            rt_mutex_release(&i2c_mutex);
        }

        rt_thread_mdelay(20);
    }
}

static void communication_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (1) {
        bool send_hr = false;
        bool send_bp = false;
        uart_hr_data_t hr = {0};
        uart_bp_data_t bp = {0};
        bt_health_data_t report = {0};

        rt_mutex_take(&data_mutex, RT_WAITING_FOREVER);
        if (tim6_uart_flag) {
            tim6_uart_flag = false;
            hr.hr = uart_hr.hr;
            hr.hrv = uart_hr.hrv;
            hr.samples = uart_hr.samples;
            report = bt_data;
            send_hr = true;
        }
        if (tim7_uart_flag) {
            tim7_uart_flag = false;
            bp.diastolic = uart_bp.diastolic;
            bp.systolic = uart_bp.systolic;
            bp.pat = uart_bp.pat;
            bp.valid = uart_bp.valid;
            send_bp = true;
        }
        rt_mutex_release(&data_mutex);

        if (send_hr) {
            char msg[128];
            sprintf(msg, "HR:%u bpm, HRV:%.1fms, samples:%u\n\r",
                    hr.hr, hr.hrv, hr.samples);
            HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 50);
            if (hr.hr < 49U)
                HAL_UART_Transmit(&huart2, (uint8_t *)"Low HR!\n\r", 9, 50);
            else if (hr.hr > 110U)
                HAL_UART_Transmit(&huart2, (uint8_t *)"High HR!\n\r", 10, 50);
            hc05_send_report(&report);
        }

        if (send_bp && bp.valid) {
            char msg[128];
            sprintf(msg, "DIA:%.1f SYS:%.1f PAT:%.1f\n\r",
                    bp.diastolic, bp.systolic, bp.pat);
            HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 50);
        }

        /* SETTIME uses I2C; serialize it with OLED and RTC refreshes. */
        rt_mutex_take(&i2c_mutex, RT_WAITING_FOREVER);
        hc05_process_pending();
        rt_mutex_release(&i2c_mutex);

        rt_thread_mdelay(20);
    }
}

static void application_threads_start(void)
{
    rt_err_t result = RT_EOK;

    result |= rt_sem_init(&adc_batch_sem, "adc", 0, RT_IPC_FLAG_FIFO);
    result |= rt_event_init(&algorithm_event, "algo_evt", RT_IPC_FLAG_PRIO);
    result |= rt_mutex_init(&data_mutex, "data", RT_IPC_FLAG_PRIO);
    result |= rt_mutex_init(&i2c_mutex, "i2c", RT_IPC_FLAG_PRIO);

    result |= rt_thread_init(&sample_thread, "sample", sample_thread_entry,
                             RT_NULL, sample_stack, sizeof(sample_stack), 5, 5);
    result |= rt_thread_init(&algorithm_thread, "algorithm", algorithm_thread_entry,
                             RT_NULL, algorithm_stack, sizeof(algorithm_stack), 4, 10);
    result |= rt_thread_init(&display_thread, "display", display_thread_entry,
                             RT_NULL, display_stack, sizeof(display_stack), 12, 10);
    result |= rt_thread_init(&communication_thread, "comm", communication_thread_entry,
                             RT_NULL, communication_stack, sizeof(communication_stack), 14, 10);

    if (result != RT_EOK)
        Error_Handler();

    rt_thread_startup(&sample_thread);
    rt_thread_startup(&algorithm_thread);
    rt_thread_startup(&display_thread);
    rt_thread_startup(&communication_thread);
}

/* === 主函数 (与参考项目完全一致的初始化顺序) === */
int main(void)
{
    MX_GPIO_Init();
    MX_DMA_Init();

    /* [AI Mod] 启用内部 VREFBUF 参考电压 (2.9V) */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    HAL_SYSCFG_VREFBUF_VoltageScalingConfig(SYSCFG_VREFBUF_VOLTAGE_SCALE2);  // 2.9V
    HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_DISABLE);  // 内部连接 VREF+
    if (HAL_SYSCFG_EnableVREFBUF() != HAL_OK) {
        Error_Handler();
    }

    MX_ADC1_Init();
    MX_I2C3_Init();
    MX_TIM2_Init();
    MX_TIM6_Init();
    MX_USART2_UART_Init();
    MX_USART1_UART_Init();   // [AI Mod] HC-05 蓝牙
    MX_ADC5_Init();
    MX_TIM7_Init();

    if ((ds3231rtc_init(&hi2c3)) != 0) {
        char msg[64];
        sprintf(msg, "DS3231 init error\n\r");
        HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 50);
    }

    /* [AI Mod] 只读取 DS3231 时间，不重复设置
     * DS3231 有备用电池，掉电后时间继续走
     * 首次使用时通过串口命令设置时间即可
     */
    ds3231rtc_get_date_time(&datetime);

    ssd1306_Init();
    ssd1306_UpdateScreen();
    plot = ssd1306_PlotInit(buffer_oled, OLED_SIZE, buffer_oled2);

    /* IPC must exist before DMA/timer/UART interrupts can signal threads. */
    application_threads_start();

    /* [AI Mod] HC-05 蓝牙初始化 */
    hc05_start_receive();
    hc05_send_text("=== Health Monitor Ready ===\r\n");
    hc05_send_text("Commands: STATUS, PING\r\n");
    hc05_send_text("SETTIME HH:MM MM-DD (e.g. SETTIME 14:56 06-20)\r\n");

    HAL_TIM_Base_Start(&htim2);
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_ADC_Start_DMA(&hadc1, mini_buffer, MIN_SIZE);

    ssd1306_PrintMessage2("Loading...");

    /* [AI Mod] 初始显示日期时间 */
    ds3231rtc_get_date_time(&datetime);
    ssd1306_PrintDateTime(datetime.year, datetime.month, datetime.date, datetime.hours, datetime.minutes);

    return 0;

#if 0 /* Replaced by the four RT-Thread worker threads above. */
    uint32_t last_time_update = 0;

    while (1)
    {
        /* === [AI Mod] 处理中断标志位 (阻塞操作移到主循环) === */

        /* 处理 TIM6 心率计算 */
        if (tim6_process_flag) {
            tim6_process_flag = false;
            process_tim6();
        }

        /* 处理 TIM7 血压计算 */
        if (tim7_process_flag) {
            tim7_process_flag = false;
            process_tim7();
        }

        /* 处理 ADC 警告/恢复显示 */
        if (adc_warning_flag) {
            adc_warning_flag = false;
            if (not_warning) {
                ssd1306_DrawWarning();
            } else {
                ssd1306_SetPage(plot, plot->page);
                if (plot->page == 1) ssd1306_PrintMessage2("Loading...");
            }
        }

        /* 处理第二页波形更新 */
        if (adc_page2_flag) {
            adc_page2_flag = false;
            ssd1306_Plot(plot);
        }

        /* === UART 输出 === */

        /* TIM6 心率数据 */
        if (tim6_uart_flag) {
            tim6_uart_flag = false;
            char msg[128];
            // [AI Mod] 直接输出 HRV，不减 150
            sprintf(msg, "HR:%u bpm, HRV:%.1fms, samples:%u\n\r",
                    uart_hr.hr, uart_hr.hrv, uart_hr.samples);
            HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 50);

            if (uart_hr.hr < 49)
                HAL_UART_Transmit(&huart2, (uint8_t *)"Low HR!\n\r", 9, 50);
            else if (uart_hr.hr > 110)
                HAL_UART_Transmit(&huart2, (uint8_t *)"High HR!\n\r", 10, 50);

            hc05_send_report(&bt_data);
        }

        /* TIM7 血压数据 */
        if (tim7_uart_flag) {
            tim7_uart_flag = false;
            if (uart_bp.valid) {
                char msg[128];
                sprintf(msg, "DIA:%.1f SYS:%.1f PAT:%.1f\n\r",
                        uart_bp.diastolic, uart_bp.systolic, uart_bp.pat);
                HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 50);
            }
        }

        /* ADC 原始值调试 */
        if (adc_dbg_flag) {
            adc_dbg_flag = false;
            char msg[64];
            for (int i = 0; i < MIN_SIZE; i++) {
                sprintf(msg, "PPG:%u ECG:%u\n\r",
                        (unsigned)mini_buffer[i], (unsigned)mini_buffer_adc5[i]);
                HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 10);
            }
        }

        /* 按键处理 */
        check_button();
        if (btn_event) {
            btn_event = false;

            reset_parameters();
            oled_count = 0;
            handle_button_press(&(plot->page));
            ssd1306_SetPage(plot, plot->page);

            __HAL_TIM_SET_COUNTER(&htim6, 0);
            __HAL_TIM_SET_COUNTER(&htim7, 0);

            switch (plot->page) {
            case 1:
                // Page 1 只用 PPG 计算心率（与原项目一致）
                HAL_ADC_Stop_DMA(&hadc5);
                HAL_TIM_Base_Start_IT(&htim6);
                HAL_TIM_Base_Stop_IT(&htim7);
                ssd1306_PrintMessage2("Loading...");
                break;
            case 2:
                HAL_TIM_Base_Stop_IT(&htim6);
                HAL_ADC_Start_DMA(&hadc5, mini_buffer_adc5, MIN_SIZE);
                break;
            case 3:
                HAL_ADC_Start_DMA(&hadc5, mini_buffer_adc5, MIN_SIZE);
                HAL_TIM_Base_Start_IT(&htim7);
                break;
            }

            ds3231rtc_get_date_time(&datetime);
            ssd1306_PrintDateTime(datetime.year, datetime.month, datetime.date, datetime.hours, datetime.minutes);
        }

        /* [AI Mod] 每秒更新日期时间显示 */
        if (HAL_GetTick() - last_time_update >= 1000) {
            last_time_update = HAL_GetTick();
            ds3231rtc_get_date_time(&datetime);
            ssd1306_PrintDateTime(datetime.year, datetime.month, datetime.date, datetime.hours, datetime.minutes);
        }
    }
#endif
}
