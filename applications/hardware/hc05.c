/**
 * hc05.c — HC-05 蓝牙模块驱动 + 健康分析
 *
 * 硬件: USART1 (PA9=TX, PA10=RX), 9600 baud, 8N1
 * 协议: 文本行协议, 每 30s 发送健康报告
 * 双向: 手机可发 STATUS/PING/SETTIME 指令
 */

#include "hc05.h"
#include "drivers/rtc_ds3231.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ============================================================
 * UART1 句柄 + 接收缓冲区
 * ============================================================ */
UART_HandleTypeDef huart1;

static uint8_t bt_rx_byte;                 // 单字节接收缓冲
static char    bt_cmd_buf[64];             // 命令累积缓冲
static uint8_t bt_cmd_idx = 0;            // 命令缓冲索引
static char    bt_pending_cmd[64];
static volatile bool bt_command_ready = false;

/* 缓存最新数据 (供 STATUS 指令查询) */
static bt_health_data_t last_bt_data = {0};

/* ============================================================
 * USART1 初始化 (PA9=TX, PA10=RX, 9600 baud, 8N1)
 * ============================================================ */
void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 9600;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    HAL_UART_Init(&huart1);
}

/* 启动中断接收 (在 main 初始化后调用) */
void hc05_start_receive(void)
{
    HAL_UART_Receive_IT(&huart1, &bt_rx_byte, 1);
}

/* ============================================================
 * UART 接收中断回调 (累积字节, 换行时解析命令)
 * ============================================================ */
void hc05_rx_callback(void)
{
    if (bt_rx_byte == '\n' || bt_rx_byte == '\r') {
        if (bt_cmd_idx > 0) {
            if (!bt_command_ready) {
                memcpy(bt_pending_cmd, bt_cmd_buf, bt_cmd_idx);
                bt_pending_cmd[bt_cmd_idx] = '\0';
                bt_command_ready = true;
            }
            /* Drop a complete second line if the first is not consumed yet. */
            bt_cmd_idx = 0;
        }
    } else if (bt_cmd_idx < sizeof(bt_cmd_buf) - 1) {
        bt_cmd_buf[bt_cmd_idx++] = bt_rx_byte;
    }
    HAL_UART_Receive_IT(&huart1, &bt_rx_byte, 1);  // 继续接收下一字节
}

/* Parse commands in thread context. SETTIME may access I2C and must never run
 * inside USART1_IRQHandler. The communication thread calls this periodically. */
bool hc05_process_pending(void)
{
    char command[64];
    uint32_t primask;

    if (!bt_command_ready)
        return false;

    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(command, bt_pending_cmd, sizeof(command));
    bt_command_ready = false;
    if (primask == 0U)
        __enable_irq();

    command[sizeof(command) - 1] = '\0';
    hc05_parse_command(command);
    return true;
}

/* ============================================================
 * 健康状态分析
 * ============================================================ */
uint8_t hc05_analyze_health(bt_health_data_t *data)
{
    uint8_t status = HEALTH_OK;

    /* 数据有效性 */
    if (data->samples == 0 || data->hr == 0)
        return HEALTH_DATA_INVALID;

    /* 信号质量 */
    if (data->samples < 150)
        status |= HEALTH_SIGNAL_BAD;

    /* 心率判断 */
    if (data->hr < 55)
        status |= HEALTH_HR_LOW;
    else if (data->hr > 100)
        status |= HEALTH_HR_HIGH;

    /* HRV 判断 (直接使用 SDNN 值, 越高越好, 但过高可能异常)
     * 正常人静息 SDNN 约 30-100ms */
    if (data->hrv < 30.0f)
        status |= HEALTH_HRV_LOW;       // 低 HRV = 压力大/疲劳
    else if (data->hrv > 200.0f)
        status |= HEALTH_HRV_HIGH;      // 过高 HRV = 可能心律不齐

    /* 压力判断 (基于 HRV + HR 综合) */
    uint8_t stress = hc05_calc_stress_score(data);
    if (stress > 70)
        status |= HEALTH_STRESS_HIGH;

    return status;
}

/* ============================================================
 * 压力评分 (0~100, 越高越紧张)
 *
 * 基于:
 *   - HRV (SDNN): 低 HRV = 高压力 (权重最大)
 *   - HR: 高心率 = 高压力
 * ============================================================ */
uint8_t hc05_calc_stress_score(bt_health_data_t *data)
{
    if (data->hr == 0)
        return 0;

    float score = 0.0f;

    /* === 维度1: HRV/SDNN (满分40, 权重最大) ===
     * HRV 越低 → 压力越大
     * 正常人静息 SDNN 约 30-100ms */
    if      (data->hrv < 20.0f)  score += 40.0f;   // 极低, 严重疲劳
    else if (data->hrv < 30.0f)  score += 33.0f;   // 偏低
    else if (data->hrv < 40.0f)  score += 26.0f;
    else if (data->hrv < 50.0f)  score += 20.0f;
    else if (data->hrv < 60.0f)  score += 14.0f;
    else if (data->hrv < 80.0f)  score += 8.0f;
    else if (data->hrv < 100.0f) score += 3.0f;
    /* hrv >= 100 → 0分, 很放松 */

    /* === 维度2: 心率 (满分25) ===
     * 静息心率正常 60~100bpm */
    if      (data->hr > 110)   score += 25.0f;   // 明显偏高
    else if (data->hr > 100)   score += 20.0f;
    else if (data->hr > 90)    score += 15.0f;
    else if (data->hr > 80)    score += 10.0f;
    else if (data->hr > 70)    score += 5.0f;
    /* hr <= 70 → 0分 */

    /* === 维度3: 收缩期时间 SYS (满分20) ===
     * SYS 越短 → 收缩越快 → 可能血压偏高 */
    if (data->systolic > 0) {
        if      (data->systolic < 200.0f) score += 20.0f;
        else if (data->systolic < 250.0f) score += 15.0f;
        else if (data->systolic < 300.0f) score += 10.0f;
        else if (data->systolic < 350.0f) score += 5.0f;
        /* >= 350 → 0分 */
    }

    /* === 维度4: PAT 脉搏到达时间 (满分15) ===
     * PAT 越短 → 脉搏波传导越快 → 血压可能越高 */
    if (data->pat > 0) {
        if      (data->pat < 120.0f)  score += 15.0f;
        else if (data->pat < 160.0f)  score += 12.0f;
        else if (data->pat < 200.0f)  score += 8.0f;
        else if (data->pat < 250.0f)  score += 4.0f;
        /* >= 250 → 0分 */
    }

    /* 上限 100 */
    if (score > 100.0f) score = 100.0f;
    return (uint8_t)score;
}

/* ============================================================
 * 综合健康评分 (0~100, 越高越健康)
 * ============================================================ */
uint8_t hc05_calc_health_score(uint8_t status, uint8_t stress_score)
{
    int score = 100;

    if (status & HEALTH_HR_LOW)       score -= 15;
    if (status & HEALTH_HR_HIGH)      score -= 15;
    if (status & HEALTH_HRV_LOW)      score -= 20;
    if (status & HEALTH_HRV_HIGH)     score -= 10;
    if (status & HEALTH_STRESS_HIGH)  score -= 15;
    if (status & HEALTH_SIGNAL_BAD)   score -= 10;
    if (status & HEALTH_DATA_INVALID) score -= 40;

    /* 压力分 >50 时额外扣分 */
    if (stress_score > 50)
        score -= (int)(stress_score - 50) / 5;

    if (score < 0) score = 0;
    return (uint8_t)score;
}

/* ============================================================
 * 信号质量 (0~100)
 * ============================================================ */
uint8_t hc05_signal_quality(uint16_t samples)
{
    if (samples < 100) return 0;
    if (samples > 700) return 100;
    return (uint8_t)((uint32_t)(samples - 100) * 100 / 600);
}

/* ============================================================
 * 健康状态文字描述
 * ============================================================ */
const char* hc05_status_message(uint8_t status)
{
    if (status & HEALTH_DATA_INVALID) return "No Data";
    if (status == HEALTH_OK)          return "OK";

    /* 优先级: 心率异常 > HRV异常 > 压力 > 信号 */
    if (status & HEALTH_HR_LOW)       return "Bradycardia";
    if (status & HEALTH_HR_HIGH)      return "Tachycardia";
    if (status & HEALTH_HRV_LOW)      return "Low HRV";
    if (status & HEALTH_HRV_HIGH)     return "High HRV";
    if (status & HEALTH_STRESS_HIGH)  return "High Stress";
    if (status & HEALTH_SIGNAL_BAD)   return "Poor Signal";
    return "Unknown";
}

/* ============================================================
 * 健康建议 (根据状态码组合生成针对性建议)
 * ============================================================ */
const char* hc05_health_tip(uint8_t status, uint8_t stress_score)
{
    if (status & HEALTH_DATA_INVALID)
        return "No valid data. Check sensor connection.";

    if (status & HEALTH_SIGNAL_BAD)
        return "Sensor signal is weak. Reposition the sensor for better contact.";

    /* 组合状态: 心率 + HRV 同时异常 */
    if ((status & HEALTH_HR_HIGH) && (status & HEALTH_HRV_LOW))
        return "Elevated HR with low HRV detected. Consider resting and deep breathing.";

    if ((status & HEALTH_HR_LOW) && (status & HEALTH_HRV_LOW))
        return "Low HR and HRV. If you feel dizzy, please sit down and rest.";

    /* 单项异常 */
    if (status & HEALTH_HR_HIGH)
        return "Heart rate is elevated. Try slow deep breathing: 4s in, 6s out.";

    if (status & HEALTH_HR_LOW)
        return "Heart rate is below normal. If persistent, consider medical advice.";

    if (status & HEALTH_HRV_LOW)
        return "Low HRV indicates stress or fatigue. Try deep breathing and rest.";

    if (status & HEALTH_HRV_HIGH)
        return "HRV is unusually high. If you feel palpitations, seek medical advice.";

    if (status & HEALTH_STRESS_HIGH)
        return "High stress detected. Take a 5-min break: walk, stretch, breathe.";

    /* 压力偏高但未达告警 */
    if (stress_score > 50)
        return "Moderate stress level. Consider a short relaxation break.";

    /* 一切正常 */
    return "Everything looks good. Keep up the healthy lifestyle!";
}

/* ============================================================
 * 发送文本到蓝牙
 * ============================================================ */
void hc05_send_text(const char *text)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)text, strlen(text), 100);
}

/* ============================================================
 * 发送完整蓝牙健康报告
 * ============================================================ */
void hc05_send_report(bt_health_data_t *data)
{
    char msg[256];

    /* 缓存数据 (供 STATUS 指令查询) */
    memcpy(&last_bt_data, data, sizeof(bt_health_data_t));

    /* 分析健康状态 */
    uint8_t status      = hc05_analyze_health(data);
    uint8_t stress      = hc05_calc_stress_score(data);
    uint8_t health_score = hc05_calc_health_score(status, stress);
    uint8_t signal      = hc05_signal_quality(data->samples);

    hc05_send_text("=== Health Report ===\r\n");

    /* HR */
    const char *hr_tag = "Normal";
    if (data->hr < 55)       hr_tag = "Low";
    else if (data->hr > 100) hr_tag = "High";
    sprintf(msg, "HR: %u bpm [%s]\r\n", data->hr, hr_tag);
    hc05_send_text(msg);

    /* HRV/SDNN (越高越好, 但过高可能异常)
     * 正常人静息 SDNN 约 30-100ms */
    const char *hrv_tag = "Normal";
    if (data->hrv < 30.0f)       hrv_tag = "Low";        // 不好
    else if (data->hrv > 200.0f) hrv_tag = "Very High";  // 可能异常
    else if (data->hrv > 100.0f) hrv_tag = "Excellent";  // 很好
    sprintf(msg, "HRV: %.1fms [%s]\r\n", data->hrv, hrv_tag);
    hc05_send_text(msg);

    /* 血压指标 (仅当有效时) */
    if (data->systolic > 0 && data->diastolic > 0) {
        sprintf(msg, "SYS: %.0fms | DIA: %.0fms", data->systolic, data->diastolic);
        hc05_send_text(msg);
        if (data->pat > 0) {
            sprintf(msg, " | PAT: %.0fms", data->pat);
            hc05_send_text(msg);
        }
        hc05_send_text("\r\n");
    }

    /* 压力 + 健康分 */
    const char *stress_tag = "Relaxed";
    if (stress > 70)      stress_tag = "High";
    else if (stress > 45) stress_tag = "Normal";
    else if (stress > 20) stress_tag = "Mild";
    sprintf(msg, "Stress: %u/100 [%s]\r\n", stress, stress_tag);
    hc05_send_text(msg);

    sprintf(msg, "Health Score: %u/100\r\n", health_score);
    hc05_send_text(msg);

    /* 信号质量 */
    sprintf(msg, "Signal: %u%%\r\n", signal);
    hc05_send_text(msg);

    /* 状态 + 建议 */
    sprintf(msg, "Status: %s\r\n", hc05_status_message(status));
    hc05_send_text(msg);

    sprintf(msg, "Tip: %s\r\n", hc05_health_tip(status, stress));
    hc05_send_text(msg);

    /* 告警行 (异常时额外提示) */
    if (status & HEALTH_HR_HIGH)
        hc05_send_text("!!! ALERT: High heart rate detected !!!\r\n");
    if (status & HEALTH_HR_LOW)
        hc05_send_text("!!! ALERT: Low heart rate detected !!!\r\n");
    if (status & HEALTH_HRV_LOW)
        hc05_send_text("!!! ALERT: Low HRV - consider relaxation !!!\r\n");
    if (status & HEALTH_STRESS_HIGH)
        hc05_send_text("!!! ALERT: Stress level is high !!!\r\n");

    hc05_send_text("====================\r\n");
}

/* ============================================================
 * 手机端指令解析
 * ============================================================ */
void hc05_parse_command(const char *cmd)
{
    char msg[128];

    if (strcmp(cmd, "STATUS") == 0) {
        /* 立即发送当前健康数据 */
        hc05_send_report(&last_bt_data);

    } else if (strcmp(cmd, "PING") == 0) {
        hc05_send_text("PONG\r\n");

    } else if (strncmp(cmd, "SETTIME ", 8) == 0) {
        /* [AI Mod] 设置时间命令: SETTIME HH:MM MM-DD
         * 示例: SETTIME 14:56 06-20
         */
        const char *p = cmd + 8;
        /* 手动解析 HH:MM MM-DD */
        if (strlen(p) >= 11 && p[2] == ':' && p[5] == ' ' && p[8] == '-') {
            uint8_t hours = (p[0] - '0') * 10 + (p[1] - '0');
            uint8_t minutes = (p[3] - '0') * 10 + (p[4] - '0');
            uint8_t month = (p[6] - '0') * 10 + (p[7] - '0');
            uint8_t date = (p[9] - '0') * 10 + (p[10] - '0');

            if (hours < 24 && minutes < 60 && month >= 1 && month <= 12 && date >= 1 && date <= 31) {
                extern date_time_type datetime;
                datetime.hours = hours;
                datetime.minutes = minutes;
                datetime.seconds = 0;
                datetime.month = month;
                datetime.date = date;
                datetime.year = 26;

                if (ds3231rtc_set_date_time(&datetime) == 0) {
                    sprintf(msg, "OK: Time set to %02d:%02d %02d-%02d\r\n", hours, minutes, month, date);
                    hc05_send_text(msg);
                } else {
                    hc05_send_text("ERR: DS3231 write failed\r\n");
                }
            } else {
                hc05_send_text("ERR: Invalid time values\r\n");
            }
        } else {
            hc05_send_text("ERR: Format: SETTIME HH:MM MM-DD\r\n");
        }

    } else {
        sprintf(msg, "ERR: Unknown command '%s'\r\n", cmd);
        hc05_send_text(msg);
    }
}
