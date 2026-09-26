#ifndef USER_BSP_H
#define USER_BSP_H

/* 包含头文件 ----------------------------------------------------------------*/
#include "main.h"
#include "../../SEGGER_RTT/SEGGER_RTT.h"

/* 全局注册表 ----------------------------------------------------------------*/
#define MAX_LOOP_EVENT 32
void LOOP_EVENT_Handle(void);
typedef void (*LOOP_Event)(void);
extern LOOP_Event loop_event[MAX_LOOP_EVENT];
extern uint8_t loop_event_num;

/* SysTick 系统滴答定时器回调函数表 ------------------------------------------------------------*/
#include "../../User_Architect/user_systick.h"

/* JScope ------------------------------------------------------------------*/
#include "../../SEGGER_RTT/user_JScope_Transmit.h"
extern CCMRAM JScope_Transmit_t jscope_transmit;
extern CCMRAM uint8_t JScope_RTT_UpBuffer[BUFFER_SIZE_UP];

/* 接口定义 ------------------------------------------------------------------*/

// 调试串口
#include "../../User_Drives/User_Peripheral/user_uart.h"
extern UART_DRIVES user_debug_uart;
extern UART_DRIVES user_uart_3;

// 状态灯
#include "../../User_Drives/User_Basic/user_led.h"
extern LED_DRIVES user_red_led;
extern LED_DRIVES user_green_led;

// can 总线
#include "../../User_Drives/User_Peripheral/user_can.h"
extern CAN_DRIVES user_can_1;
extern CAN_DRIVES user_can_2;
void user_can_2_callback(void * user_can);

// 蜂鸣器
#include "../../User_Drives/User_Basic/user_buzzer.h"
extern BUZZER_DRIVES user_buzzer_1;

// 启动音乐
#include "../../User_Application/user_startup_music.h"
extern STARTUP_MUSIC_DRIVES user_startup_music;
extern SysTick_Task user_startup_music_task;

// LED 闪烁
extern SysTick_Task LED_Blink_Task;
void LED_Blink_Callback(void *arg);

// 大疆电机
#include "../../User_Drives/User_Motor/user_dji_motor.h"
extern DJI_MOTOR_DRIVES user_top_motor;
extern DJI_MOTOR_DRIVES user_bottom_motor;
extern DJI_MOTOR_DRIVES user_left_motor;
extern DJI_MOTOR_DRIVES user_right_motor;

extern DJI_MOTOR_DRIVES user_pedal_motor;

// PWM 输出
#include "../../User_Drives/User_Peripheral/user_pwm.h"
extern PWM_DRIVES user_pwm_1;
extern PWM_DRIVES user_pwm_2;
extern PWM_DRIVES user_pwm_3;
extern PWM_DRIVES user_pwm_4;

// PID 控制器
#include "../../User_Algorithm/User_Controller/user_pid.h"
extern PID_Controller user_pid_1;

#endif // USER_BSP_H
