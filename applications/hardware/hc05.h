/**
 * hc05.h — HC-05 蓝牙模块驱动 + 健康分析
 *
 * 功能:
 *   1. USART1 初始化 (PA9=TX, PA10=RX, 9600 baud)
 *   2. 健康状态分析 (HR/HRV/压力/信号质量)
 *   3. 蓝牙报告发送 (文本行协议)
 *   4. 手机端指令解析 (STATUS/PING/SETTIME)
 */

#ifndef __HC05_H
#define __HC05_H

#include "main.h"
#include <stdbool.h>

/* ============================================================
 * UART1 句柄
 * ============================================================ */
extern UART_HandleTypeDef huart1;

void MX_USART1_UART_Init(void);
void hc05_start_receive(void);   // 启动中断接收
void hc05_rx_callback(void);     // UART 接收中断回调 (在 HAL_UART_RxCpltCallback 中调用)
bool hc05_process_pending(void); // 在通信线程中解析已接收的命令

/* ============================================================
 * 健康数据结构体 (从 main.c 传入)
 * ============================================================ */
typedef struct {
    uint16_t hr;         // 心率 bpm
    float    hrv;        // HRV (SDNN) ms
    float    systolic;   // 收缩期时间 ms
    float    diastolic;  // 舒张期时间 ms
    float    pat;        // 脉搏到达时间 ms
    uint16_t samples;    // 采样点数
    uint8_t  page;       // 当前 OLED 页
} bt_health_data_t;

/* ============================================================
 * 健康状态码 (位掩码, 可组合)
 * ============================================================ */
#define HEALTH_OK           0x00
#define HEALTH_HR_LOW       0x01   // 心动过缓 <55 bpm
#define HEALTH_HR_HIGH      0x02   // 心动过速 >100 bpm
#define HEALTH_HRV_LOW      0x04   // HRV 偏低 <20ms (自主神经调节弱)
#define HEALTH_HRV_HIGH     0x08   // HRV 偏高 >80ms (可能心律不齐)
#define HEALTH_STRESS_HIGH  0x10   // 压力过高 (>70/100)
#define HEALTH_SIGNAL_BAD   0x20   // 信号质量差 (采样点不足)
#define HEALTH_DATA_INVALID 0x40   // 数据无效

/* ============================================================
 * 核心函数
 * ============================================================ */

/**
 * 健康状态分析 — 返回状态码 (位掩码)
 * 综合判断 HR, HRV, 信号质量
 */
uint8_t hc05_analyze_health(bt_health_data_t *data);

/**
 * 压力评分 — 0~100 (越高越紧张)
 * 基于 HRV + HR 的综合评估
 */
uint8_t hc05_calc_stress_score(bt_health_data_t *data);

/**
 * 综合健康评分 — 0~100 (越高越健康)
 * 基础分 100, 各异常项扣分
 */
uint8_t hc05_calc_health_score(uint8_t status, uint8_t stress_score);

/**
 * 信号质量评估 — 0~100
 * 基于采样点数: <100 → 0, >700 → 100
 */
uint8_t hc05_signal_quality(uint16_t samples);

/**
 * 健康状态文字描述
 */
const char* hc05_status_message(uint8_t status);

/**
 * 健康建议 — 根据状态码和压力等级生成针对性建议
 */
const char* hc05_health_tip(uint8_t status, uint8_t stress_score);

/**
 * 发送完整蓝牙健康报告
 */
void hc05_send_report(bt_health_data_t *data);

/**
 * 发送纯文本到蓝牙
 */
void hc05_send_text(const char *text);

/**
 * 解析手机端指令 (STATUS/PING/SETTIME)
 */
void hc05_parse_command(const char *cmd);

#endif /* __HC05_H */
