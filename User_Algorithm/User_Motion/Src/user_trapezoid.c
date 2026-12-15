/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_trapezoid.h"
#include "../../user_math.h"
#include <math.h>
#include <string.h>

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 根据刹车曲线计算期望速度
* @param error 目标位置与当前位置之差
* @param v_max 最大速度约束
* @param a_max 最大加速度约束
* @return 期望速度，方向指向目标
*/
static float Trap_Desired_Velocity(const float error, const float v_max, const float a_max) {
    const float braking_speed = sqrtf(2.0f * a_max * fabsf(error));
    const float speed = Math_Clamp(braking_speed, 0.0f, v_max);
    return error >= 0.0f ? speed : -speed;
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化梯形速度跟踪器
* @param tp         跟踪器结构体指针
* @param start_pos  初始位置
* @param v_max      最大速度约束 单位：位置单位/秒
* @param a_max      最大加速度约束 单位：位置单位/秒²
* @note  速度或加速度约束不大于 0 时取 TRAP_LIMIT_EPS 作为下限，避免规划器停滞。
*/
void Trap_Init(TRAP_Profile *tp, const float start_pos, const float v_max, const float a_max) {
    memset(tp, 0, sizeof(TRAP_Profile));

    tp->v_max = (v_max > TRAP_LIMIT_EPS) ? v_max : TRAP_LIMIT_EPS;
    tp->a_max = (a_max > TRAP_LIMIT_EPS) ? a_max : TRAP_LIMIT_EPS;
    tp->target_pos = start_pos;
    tp->pos = start_pos;
}

/**
* @brief 设置新的目标位置
* @param tp          跟踪器结构体指针
* @param target_pos  目标位置
* @note  可在主循环或中断中调用，跟踪器会在后续 Trap_Update 中按速度和加速度约束平滑逼近目标。
*/
void Trap_Plan(TRAP_Profile *tp, const float target_pos) {
    tp->target_pos = target_pos;
}

/**
* @brief 按时间步长推进梯形速度规划
* @param tp 跟踪器结构体指针
* @param dt 采样周期 单位：秒，必须大于 0
* @return 规划后的当前位置设定值
* @note  dt 不大于 0 时直接返回当前位置，不更新状态。
*/
float Trap_Update(TRAP_Profile *tp, const float dt) {
    if (!(dt > 0.0f)) {
        return tp->pos;
    }

    const float a = tp->a_max;
    const float target = tp->target_pos;
    const float error = target - tp->pos;

    // 期望速度
    const float v_desired = Trap_Desired_Velocity(error, tp->v_max, a);

    // 当前速度按加速度约束逼近期望速度
    const float dv = Math_Clamp(v_desired - tp->vel, -a * dt, a * dt);
    const float vel_new = Math_Clamp(tp->vel + dv, -tp->v_max, tp->v_max);

    // 积分得到新位置
    const float pos_new = tp->pos + vel_new * dt;

    // 越过目标位置时吸附到目标并停止
    if ((error >= 0.0f && pos_new >= target) ||
        (error < 0.0f && pos_new <= target)) {
        tp->pos = target;
        tp->vel = 0.0f;
        tp->acc = 0.0f;
        return tp->pos;
    }

    tp->acc = (vel_new - tp->vel) / dt;
    tp->vel = vel_new;
    tp->pos = pos_new;
    return tp->pos;
}
