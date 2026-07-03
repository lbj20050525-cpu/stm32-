#ifndef __MAIN_H
#define __MAIN_H

#include "stm32g4xx_hal.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* ============================================================
 * 函数声明
 * ============================================================ */
void SystemClock_Config(void);
void Error_Handler(void);
void MX_GPIO_Init(void);

/* ============================================================
 * 工具宏
 * ============================================================ */
#define ARRAY_SIZE(arr)   (sizeof(arr) / sizeof((arr)[0]))
#define ABS(x)            ((x) < 0 ? -(x) : (x))
#define MIN(a, b)         ((a) < (b) ? (a) : (b))
#define MAX(a, b)         ((a) > (b) ? (a) : (b))
#define CLAMP(v, lo, hi)  (MIN(MAX((v), (lo)), (hi)))

#endif /* __MAIN_H */
