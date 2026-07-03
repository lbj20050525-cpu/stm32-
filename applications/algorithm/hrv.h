#ifndef __HRV_H
#define __HRV_H

#include "main.h"

#define HRV_RR_BUF_SIZE     128

typedef struct {
    float    sdnn;
    float    rmssd;
    float    pnn50;
    float    mean_hr;
    uint16_t rr_count;
    uint8_t  valid;
} hrv_result_t;

typedef enum {
    STRESS_RELAXED  = 0,
    STRESS_NORMAL   = 1,
    STRESS_TENSE    = 2,
    STRESS_HIGH     = 3
} stress_level_t;

void hrv_init(void);
void hrv_add_rr(uint16_t rr_ms);
void hrv_calculate(hrv_result_t *result);
uint8_t hrv_get_stress_score(hrv_result_t *r);
stress_level_t hrv_get_stress_level(uint8_t score);
const char *hrv_stress_name(stress_level_t level);

#endif
