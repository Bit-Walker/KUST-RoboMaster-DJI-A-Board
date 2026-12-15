/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_math.h"

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 浮点数限幅
* @param value 输入值
* @param min   下限
* @param max   上限
* @return 限幅后的值
*/
float Math_Clamp(const float value, const float min, const float max) {
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

/**
* @brief 整数限幅
* @param value 输入值
* @param min   下限
* @param max   上限
* @return 限幅后的值
*/
int32_t Math_ClampInt(const int32_t value, const int32_t min, const int32_t max) {
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

/**
* @brief 四舍五入并转换为 int32_t
* @param value 输入值
* @return 取整结果
*/
int32_t Math_Round(const float value) {
    return (int32_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}
