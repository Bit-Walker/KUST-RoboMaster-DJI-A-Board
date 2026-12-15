#ifndef USER_MATH_H
#define USER_MATH_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"

/* 函数声明 ------------------------------------------------------------------*/
float Math_Clamp(float value, float min, float max);
int32_t Math_ClampInt(int32_t value, int32_t min, int32_t max);
int32_t Math_Round(float value);

#endif // USER_MATH_H
