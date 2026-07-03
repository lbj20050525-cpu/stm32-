#include "statistics.h"
#include <math.h>

// Function to calculate the mean of an array of floats
float simple_mean(float values[], uint16_t size) {
    float sum = 0.0;

    // Calculate the sum of all values in the array
    for (int i = 0; i < size; i++) {
        sum += values[i];
    }
    // Return the mean by dividing the sum by the size of the array
    return sum / size;
}

// Function to calculate the mean of an array of unsigned integers
float int_simple_mean(uint32_t values[], uint16_t size) {
    float sum = 0.0;

    // Calculate the sum of all values in the array
    for (int i = 0; i < size; i++) {
        sum += values[i];
    }
    // Return the mean by dividing the sum by the size of the array
    return sum / size;
}
// Function to calculate the standard deviation of an array of floats (SDNN)
// [AI Mod] 修复: 使用一致的范围过滤，mean 和 std 使用相同的有效值
float standard_deviation(float values[], uint16_t size) {
    if (size == 0) {
        return 0.0;
    }

    // 第一遍: 计算有效范围内的均值
    float sum = 0.0f;
    uint16_t valid_count = 0;
    for (int i = 0; i < size; i++) {
        if (values[i] >= 300 && values[i] <= 2000) {  // 30-200 bpm 范围
            sum += values[i];
            valid_count++;
        }
    }
    if (valid_count == 0) return 0.0f;
    float mean = sum / valid_count;

    // 第二遍: 计算有效范围内的标准差
    float sum_of_squares = 0.0f;
    for (int i = 0; i < size; i++) {
        if (values[i] >= 300 && values[i] <= 2000) {
            float diff = values[i] - mean;
            sum_of_squares += diff * diff;
        }
    }

    return sqrtf(sum_of_squares / valid_count);
}

