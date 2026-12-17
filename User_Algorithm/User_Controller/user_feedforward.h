#ifndef USER_FEEDFORWARD_H
#define USER_FEEDFORWARD_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "user_controller.h"

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 前馈计算函数类型
* @param target 目标值
* @return 前馈输出值
*/
typedef float (*Feedforward_Callback)(float target);

/**
* @brief 前馈控制器结构体
*/
typedef struct {
    CONTROLLER_INTERFACE_FUNC
    Feedforward_Callback callback;  /* 前馈计算函数 */
    float max_out;                  /* 最大输出限幅 */
    float set;                      /* 目标值 */
    float out;                      /* 前馈输出 */
} Feedforward_Controller;

/* 函数声明 ------------------------------------------------------------------*/
void Feedforward_Init(Feedforward_Controller *ff, Feedforward_Callback callback, float max_out);

/* 接口函数声明 --------------------------------------------------------------*/
void Feedforward_Set_Target(void *controller, float target);
float Feedforward_Calculate(void *controller, float main_feedback, float sub_feedback);
float Feedforward_Get_Output(void *controller);
void Feedforward_Set_MaxOut(void *controller, float max_out);
float Feedforward_Get_MaxOut(void *controller);

#endif // USER_FEEDFORWARD_H
