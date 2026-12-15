#ifndef USER_TRAPEZOID_H
#define USER_TRAPEZOID_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"

/* 宏定义 --------------------------------------------------------------------*/
#define TRAP_LIMIT_EPS    (1e-6f)   /* 最小有效值 */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 梯形速度曲线跟踪器
* @note  通过 Trap_Plan 设置目标位置，并在固定周期内调用 Trap_Update 获取平滑的位置设定值。
*/
typedef struct {
    float v_max;                /* 最大速度约束 单位：位置单位/秒 */
    float a_max;                /* 最大加速度约束 单位：位置单位/秒² */
    volatile float target_pos;  /* 目标位置 */
    float pos;                  /* 规划位置 */
    float vel;                  /* 规划速度 */
    float acc;                  /* 规划加速度 */
} TRAP_Profile;

/* 函数声明 ------------------------------------------------------------------*/
void Trap_Init(TRAP_Profile *tp, float start_pos, float v_max, float a_max);
void Trap_Plan(TRAP_Profile *tp, float target_pos);
float Trap_Update(TRAP_Profile *tp, float dt);

#endif // USER_TRAPEZOID_H
