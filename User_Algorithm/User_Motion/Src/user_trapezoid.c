/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_trapezoid.h"
#include <string.h>

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 对称限幅到 [-limit, limit]
* @param value 待限幅值
* @param limit 限幅边界
* @return 限幅后的值
*/
static inline float Trap_Clamp(const float value, const float limit) {
    if (value >  limit) return  limit;
    if (value < -limit) return -limit;
    return value;
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化梯形速度跟踪器
* @param tp         跟踪器结构体指针
* @param start_pos  初始位置
* @param v_max      最大速度约束
* @param a_max      最大加速度约束
*/
void Trap_Init(TRAP_Profile* tp, const float start_pos, const float v_max, const float a_max) {
    memset(tp, 0, sizeof(TRAP_Profile));
    tp->v_max = (v_max > TRAP_EPS) ? v_max : TRAP_EPS;
    tp->a_max = (a_max > TRAP_EPS) ? a_max : TRAP_EPS;
    tp->target_pos = start_pos;
    tp->pos        = start_pos;
}

/**
* @brief 刷新目标设定值
* @param tp          跟踪器结构体指针
* @param target_pos  新目标设定值
*/
void Trap_Plan(TRAP_Profile* tp, const float target_pos) {
    tp->target_pos = target_pos;
}

/**
* @brief 按步长推进跟踪器并采样
* @param tp 跟踪器结构体指针
* @param dt 步长 单位：秒
* @return   当前位置设定值
*/
float Trap_Update(TRAP_Profile* tp, const float dt) {
    if (dt < TRAP_EPS) {
        return tp->pos;
    }

    const float a = tp->a_max;
    const float target = tp->target_pos;
    const float d = target - tp->pos;

    float v_cmd = Trap_Clamp(sqrtf(2.0f * a * fabsf(d)), tp->v_max);
    v_cmd = (d >= 0.0f) ? v_cmd : -v_cmd;

    /* 当前速度按加速度上限逼近期望速度 */
    const float dv_max = a * dt;
    const float dv = Trap_Clamp(v_cmd - tp->vel, dv_max);
    tp->vel += dv;

    /* 速度限幅 */
    tp->vel = Trap_Clamp(tp->vel, tp->v_max);

    /* 积分出位置 */
    const float pos_new = tp->pos + tp->vel * dt;

    /* 若越过目标位置, 吸附到目标位置 */
    if ((d >= 0.0f && pos_new >= target) ||
        (d <  0.0f && pos_new <= target)) {
        tp->pos = target;
        tp->vel = 0.0f;
        tp->acc = 0.0f;
        return tp->pos;
    }

    tp->acc = dv / dt;
    tp->pos = pos_new;
    return tp->pos;
}
