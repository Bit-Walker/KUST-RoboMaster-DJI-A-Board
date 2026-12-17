/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_feedforward.h"
#include "../../user_math.h"
#include <string.h>

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化前馈控制器
* @param ff       前馈控制器结构体指针
* @param callback 前馈计算函数
* @param max_out  最大输出限幅
*/
void Feedforward_Init(Feedforward_Controller *ff, const Feedforward_Callback callback, const float max_out) {
    memset(ff, 0, sizeof(Feedforward_Controller));

    // 绑定接口函数
    ff->Set_Target = Feedforward_Set_Target;
    ff->Calculate  = Feedforward_Calculate;
    ff->Get_Output = Feedforward_Get_Output;
    ff->Set_MaxOut = Feedforward_Set_MaxOut;
    ff->Get_MaxOut = Feedforward_Get_MaxOut;

    ff->callback = callback;
    ff->max_out  = max_out;
}

/* 接口函数实现 --------------------------------------------------------------*/

/**
* @brief 设定前馈控制器目标值
* @param controller 控制器结构体指针
* @param target     目标值
*/
void Feedforward_Set_Target(void *controller, const float target) {
    Feedforward_Controller *ff = (Feedforward_Controller*)controller;
    ff->set = target;
}

/**
* @brief 计算前馈输出
* @param controller    控制器结构体指针
* @param main_feedback 接口定义参数，在该模块中无实际意义
* @param sub_feedback  接口定义参数，在该模块中无实际意义
* @return 前馈输出值
*/
float Feedforward_Calculate(void *controller, const float main_feedback, const float sub_feedback) {
    (void)main_feedback;
    (void)sub_feedback;

    Feedforward_Controller *ff = (Feedforward_Controller*)controller;

    const float out = ff->callback(ff->set);
    ff->out = Math_Clamp(out, -ff->max_out, ff->max_out);
    return ff->out;
}

/**
* @brief 获取前馈输出
* @param controller 控制器结构体指针
* @return 前馈输出值
*/
float Feedforward_Get_Output(void *controller) {
    const Feedforward_Controller *ff = (Feedforward_Controller*)controller;
    return ff->out;
}

/**
* @brief 设置前馈最大输出限幅
* @param controller 控制器结构体指针
* @param max_out    最大输出限幅值
*/
void Feedforward_Set_MaxOut(void *controller, const float max_out) {
    Feedforward_Controller *ff = (Feedforward_Controller*)controller;
    ff->max_out = max_out;
}

/**
* @brief 获取前馈最大输出限幅
* @param controller 控制器结构体指针
* @return 最大输出限幅值
*/
float Feedforward_Get_MaxOut(void *controller) {
    const Feedforward_Controller *ff = (Feedforward_Controller*)controller;
    return ff->max_out;
}
