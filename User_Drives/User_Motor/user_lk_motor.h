#ifndef USER_LK_MOTOR_H
#define USER_LK_MOTOR_H
#include "main.h"
#ifdef HAL_CAN_MODULE_ENABLED

/* 包含头文件 ----------------------------------------------------------------*/
#include "user_motor.h"
#include "../../Core/Inc/bsp_config.h"
#include "../User_Peripheral/user_can.h"

/* 宏定义 --------------------------------------------------------------------*/
#define LK_MOTOR_EXECUTE_PERIOD        (  2  )   /* 控制指令发送周期 单位：ms */

#define LK_MOTOR_CTRL_ID_BASE          (0x140)   /* 控制帧标识符基址 */
#define LK_MOTOR_FDB_ID_BASE           (0x180)   /* 反馈帧标识符基址 */
#define LK_MOTOR_ID_MIN                (1)       /* 电机 ID 最小值 */
#define LK_MOTOR_ID_MAX                (32)      /* 电机 ID 最大值 */

#define LK_MOTOR_IQ_MAX                (2048)    /* 转矩电流控制值范围 -2048 ~ 2048 */

#define LK_MOTOR_RPM_TO_DPS            (6.0f)                          /* rpm -> dps：1 rpm = 6 °/s */
#define LK_MOTOR_SPEED_TO_LSB          (LK_MOTOR_RPM_TO_DPS * 100.0f)  /* rpm -> 0.01dps/LSB */
#define LK_MOTOR_ANGLE_TO_LSB          (100.0f)                        /* 0.01°/LSB */
#define LK_MOTOR_COUNT_LIMIT           (2.0e9f)                        /* int32 控制值安全限幅，避免转换溢出 */

#define LK_MOTOR_DEFAULT_MAX_SPEED     (60.0f)   /* 位置控制默认最大转速 单位：rpm */

/* 指令码 --------------------------------------------------------------------*/
#define LK_CMD_MOTOR_OFF               (0x80)    /* 电机关闭，清除圈数和控制指令 */
#define LK_CMD_MOTOR_STOP              (0x81)    /* 电机停止，不清除状态 */
#define LK_CMD_MOTOR_RUN               (0x88)    /* 电机运行 */
#define LK_CMD_READ_STATUS1            (0x9A)    /* 读取电机状态 1 和错误标志 */
#define LK_CMD_CLEAR_ERROR             (0x9B)    /* 清除电机错误标志 */
#define LK_CMD_READ_STATUS2            (0x9C)    /* 读取电机状态 2 */
#define LK_CMD_TORQUE_CONTROL          (0xA1)    /* 转矩闭环控制 */
#define LK_CMD_SPEED_CONTROL           (0xA2)    /* 速度闭环控制 */
#define LK_CMD_MULTI_ANGLE_CONTROL     (0xA4)    /* 多圈位置闭环控制 */
#define LK_CMD_SINGLE_ANGLE_CONTROL    (0xA6)    /* 单圈位置闭环控制 */

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 电机系列
*/
typedef enum {
    LK_MG,  /* MG 系列 */
    LK_MF,  /* MF 系列 */
} Lk_Motor_Type;

/**
* @brief 编码器位数
*/
typedef enum {
    LK_Encoder_14bit,  /* 14 位编码器 */
    LK_Encoder_15bit,  /* 15 位编码器 */
    LK_Encoder_16bit,  /* 16 位编码器 */
    LK_Encoder_18bit,  /* 18 位编码器 */
} Lk_Encoder_Bits;

/**
* @brief 控制模式
*/
typedef enum {
    LK_Torque_current,   /* 转矩电流闭环控制 单位：mA */
    LK_Rotor_speed,      /* 速度闭环控制 单位：rpm（输出轴） */
    LK_Multi_angle,      /* 多圈位置闭环控制 单位：度（输出轴） */
    LK_Single_angle,     /* 单圈位置闭环控制 单位：度（输出轴，自动劣弧优化） */
} Lk_Control_Mode;

/**
* @brief 电机错误标志
*/
typedef struct {
    uint8_t low_voltage;     /* 低压保护 */
    uint8_t high_voltage;    /* 高压保护 */
    uint8_t driver_overtemp; /* 驱动过温 */
    uint8_t motor_overtemp;  /* 电机过温 */
    uint8_t overcurrent;     /* 电机过流 */
    uint8_t short_circuit;   /* 电机短路 */
    uint8_t stall;           /* 电机堵转 */
    uint8_t input_timeout;   /* 输入信号丢失超时 */
} Lk_Motor_Error;

/**
* @brief 瓴控电机驱动结构体
*/
typedef struct {
    MOTOR_DRIVES_INTERFACE_FUNC
    CAN_DRIVES *can;                       /* CAN 总线驱动结构体指针 */
    Lk_Motor_Type motor_type;              /* 电机系列 */
    float gear_ratio;                      /* 减速比 */
    Lk_Control_Mode control_mode;          /* 控制模式 */
    uint8_t id;                            /* 电机 ID (1 ~ 32) */
    uint16_t ctrl_id;                      /* 控制帧标识符 0x140 + ID */
    uint16_t fdb_id;                       /* 反馈帧标识符 0x180 + ID */
    Lk_Encoder_Bits encoder_bits;          /* 编码器位数 */
    uint32_t encoder_resolution;           /* 状态 2 编码器值的单圈范围 */
    volatile float target;                 /* 目标值 */
    volatile float max_speed;              /* 位置控制模式下的最大转速 单位：rpm（输出轴） */
    volatile float rotor_angle_offset;     /* 角度零点偏移量 单位：度 */
    volatile uint8_t encoder_synced;       /* 编码器是否已完成首次同步 */
    volatile uint16_t rotor_angle;         /* 编码器位置原始值 */
    volatile float total_angle;            /* 多圈角度 单位：度（输出轴） */
    volatile int16_t rotor_speed;          /* 电机转速 单位：dps */
    volatile int16_t torque_current;       /* 转矩电流原始值 */
    volatile int8_t temperature;           /* 温度 单位：摄氏度 */
    volatile float voltage;                /* 母线电压 单位：V */
    volatile float bus_current;            /* 母线电流 单位：A */
    volatile uint8_t motor_state;          /* 电机状态 0x00:开启 0x10:关闭 */
    volatile Lk_Motor_Error error;         /* 错误标志 */
} LK_MOTOR_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void LK_Motor_Init(LK_MOTOR_DRIVES *lk_motor, CAN_DRIVES *user_can, uint8_t id, float rotor_angle_offset,
                   float gear_ratio, Lk_Motor_Type motor_type, Lk_Control_Mode mode, Lk_Encoder_Bits encoder_bits);

/* 接口函数声明 --------------------------------------------------------------*/
void LK_Motor_Set_State(void *motor, float value);
void LK_Motor_Set_Power_Limit(void *motor, float power_limit);
void LK_Motor_Set_Rotor_Angle_Offset(void *motor, float angle);
float LK_Motor_Get_Power_Limit(void *motor);
float LK_Motor_Get_Speed(void *motor);
float LK_Motor_Get_Angle(void *motor);
float LK_Motor_Get_Current(void *motor);

/* 扩展函数声明 --------------------------------------------------------------*/
void LK_Motor_Set_Max_Speed(LK_MOTOR_DRIVES *motor, float max_speed);
void LK_Motor_Run(const LK_MOTOR_DRIVES *motor);
void LK_Motor_Stop(const LK_MOTOR_DRIVES *motor);
void LK_Motor_Off(const LK_MOTOR_DRIVES *motor);
void LK_Motor_Clear_Error(const LK_MOTOR_DRIVES *motor);
void LK_Motor_Read_Status(const LK_MOTOR_DRIVES *motor);

#endif /* HAL_CAN_MODULE_ENABLED */
#endif // USER_LK_MOTOR_H
