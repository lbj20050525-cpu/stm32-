/**
 * hrv.c — HRV 心率变异性分析
 *
 * 时域指标: SDNN, RMSSD, pNN50
 * 压力评估: 综合 SDNN + RMSSD + pNN50 + 平均心率 → 0-100 压力分
 */

#include "hrv.h"

static uint16_t rr_buf[HRV_RR_BUF_SIZE];
static uint16_t rr_idx   = 0;
static uint16_t rr_count = 0;

void hrv_init(void)
{
    rr_idx   = 0;
    rr_count = 0;
    memset(rr_buf, 0, sizeof(rr_buf));
}

void hrv_add_rr(uint16_t rr_ms)
{
    if (rr_ms < 300 || rr_ms > 2000) return;
    rr_buf[rr_idx] = rr_ms;
    rr_idx = (rr_idx + 1) % HRV_RR_BUF_SIZE;
    if (rr_count < HRV_RR_BUF_SIZE) rr_count++;
}

/**
 * 环形缓冲索引辅助: 获取第 i 个最旧元素的下标
 * rr_idx 指向下一次写入位置, 即最旧元素在 rr_idx - rr_count
 */
static uint16_t hrv_get_idx(uint16_t i)
{
    return (rr_idx - rr_count + i + HRV_RR_BUF_SIZE) % HRV_RR_BUF_SIZE;
}

void hrv_calculate(hrv_result_t *result)
{
    memset(result, 0, sizeof(hrv_result_t));

    if (rr_count < 10) {
        result->valid = 0;
        return;
    }

    uint16_t n = rr_count;
    result->rr_count = n;

    /* 均值 (统一使用环形索引) */
    float sum = 0;
    for (uint16_t i = 0; i < n; i++) sum += (float)rr_buf[hrv_get_idx(i)];
    float mean_rr = sum / n;
    result->mean_hr = 60000.0f / mean_rr;

    /* SDNN (统一使用环形索引) */
    float var = 0;
    for (uint16_t i = 0; i < n; i++) {
        float d = (float)rr_buf[hrv_get_idx(i)] - mean_rr;
        var += d * d;
    }
    result->sdnn = sqrtf(var / n);

    /* RMSSD (相邻差均方根, 按时间顺序的连续对) */
    float sum_sq = 0;
    uint16_t diff_count = 0;
    for (uint16_t i = 1; i < n; i++) {
        int16_t delta = (int16_t)rr_buf[hrv_get_idx(i)] - (int16_t)rr_buf[hrv_get_idx(i - 1)];
        sum_sq += (float)(delta * delta);
        diff_count++;
    }
    if (diff_count > 0)
        result->rmssd = sqrtf(sum_sq / diff_count);

    /* pNN50 (相邻差 >50ms 的百分比) */
    uint16_t nn50_count = 0;
    for (uint16_t i = 1; i < n; i++) {
        int16_t delta = (int16_t)rr_buf[hrv_get_idx(i)] - (int16_t)rr_buf[hrv_get_idx(i - 1)];
        if (ABS(delta) > 50) nn50_count++;
    }
    if (diff_count > 0)
        result->pnn50 = (float)nn50_count / diff_count * 100.0f;

    result->valid = 1;
}

uint8_t hrv_get_stress_score(hrv_result_t *r)
{
    if (!r->valid) return 0;

    float score = 0;

    if (r->sdnn < 20)       score += 35.0f;
    else if (r->sdnn < 35)  score += 25.0f;
    else if (r->sdnn < 50)  score += 15.0f;
    else if (r->sdnn < 70)  score += 5.0f;

    if (r->rmssd < 15)      score += 30.0f;
    else if (r->rmssd < 25)  score += 20.0f;
    else if (r->rmssd < 40)  score += 10.0f;
    else if (r->rmssd < 60)  score += 3.0f;

    if (r->pnn50 < 5)       score += 20.0f;
    else if (r->pnn50 < 15)  score += 13.0f;
    else if (r->pnn50 < 30)  score += 6.0f;

    if (r->mean_hr > 95)     score += 15.0f;
    else if (r->mean_hr > 85) score += 10.0f;
    else if (r->mean_hr > 75) score += 5.0f;

    return (uint8_t)CLAMP(score, 0, 100);
}

stress_level_t hrv_get_stress_level(uint8_t score)
{
    if (score < 25) return STRESS_RELAXED;
    if (score < 50) return STRESS_NORMAL;
    if (score < 75) return STRESS_TENSE;
    return STRESS_HIGH;
}

const char *hrv_stress_name(stress_level_t level)
{
    switch (level) {
        case STRESS_RELAXED: return "Relaxed";
        case STRESS_NORMAL:  return "Normal";
        case STRESS_TENSE:   return "Tense";
        case STRESS_HIGH:    return "High Stress";
        default:             return "Unknown";
    }
}
