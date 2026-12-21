#include "../../Core/Inc/bsp.h"
#ifdef HAL_CAN_MODULE_ENABLED
/* 包含头文件 ----------------------------------------------------------------*/
#include <string.h>
#include "../user_lk_motor.h"
#include "../../../User_Architect/user_codec.h"
#include "../../../User_Algorithm/user_math.h"
#include "../../../User_Algorithm/user_coord.h"

/* 私有变量 ------------------------------------------------------------------*/
static LK_MOTOR_DRIVES* motor_drives[LK_MOTOR_NUM];
static uint8_t motor_num = 0;
static SysTick_Task execute_tasks[CAN_NUM];
static uint8_t execute_task_num = 0;

/* 私有函数声明 --------------------------------------------------------------*/
static void LK_Motor_Handle(void* user_can);
static void LK_Motor_Execute(void* user_can);

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 获取电机转矩电流分辨率
* @param motor 瓴控电机驱动结构体指针
* @return 转矩电流分辨率 单位：A/LSB
*/
static float LK_Motor_Current_Per_LSB(const LK_MOTOR_DRIVES *motor) {
    return (motor->motor_type == LK_MG ? 66.0f : 33.0f) / 4096.0f;
}

/**
* @brief 将位置控制的最大转速转换为协议控制值
* @param max_speed_rpm 最大转速 单位：rpm
* @return maxSpeed 控制值，单位：dps
*/
static uint16_t LK_Motor_Max_Speed_To_Control(const float max_speed_rpm, const float gear_ratio) {
    const float max_speed_dps = Math_Clamp(max_speed_rpm * gear_ratio * LK_MOTOR_RPM_TO_DPS, 1.0f, (float)UINT16_MAX);
    return (uint16_t)Math_Round(max_speed_dps);
}

/**
* @brief 发送单字节指令帧
* @param motor   瓴控电机驱动结构体指针
* @param command 指令码
*/
static void LK_Motor_Send_Command(const LK_MOTOR_DRIVES *motor, const uint8_t command) {
    uint8_t frame[8] = {0};
    frame[0] = command;
    CAN_Send(motor->can, motor->ctrl_id, frame, 8);
}

/**
* @brief 解析状态 1 格式的反馈帧
* @param motor 瓴控电机驱动结构体指针
* @param data  反馈帧数据段
*/
static void LK_Motor_Parse_Status1(LK_MOTOR_DRIVES *motor, const uint8_t *data) {
    CODEC codec;
    Codec_Init(&codec, (uint8_t*)data, Little_Endian);
    Codec_Decode_Skip(&codec, 8);
    motor->temperature = Codec_Decode_Int8(&codec);
    motor->voltage     = (float)Codec_Decode_Int16(&codec) * 0.01f;
    motor->bus_current = (float)Codec_Decode_Int16(&codec) * 0.01f;
    motor->motor_state = Codec_Decode_Uint8(&codec);
    // 错误标志从高位到低位依次解码
    motor->error.input_timeout   = Codec_Decode_Unsigned(&codec, 1);
    motor->error.stall           = Codec_Decode_Unsigned(&codec, 1);
    motor->error.short_circuit   = Codec_Decode_Unsigned(&codec, 1);
    motor->error.overcurrent     = Codec_Decode_Unsigned(&codec, 1);
    motor->error.motor_overtemp  = Codec_Decode_Unsigned(&codec, 1);
    motor->error.driver_overtemp = Codec_Decode_Unsigned(&codec, 1);
    motor->error.high_voltage    = Codec_Decode_Unsigned(&codec, 1);
    motor->error.low_voltage     = Codec_Decode_Unsigned(&codec, 1);
}

/**
* @brief 解析状态 2 格式的反馈帧
* @param motor 瓴控电机驱动结构体指针
* @param data  反馈帧数据段
* @note  0x9C 以及 0xA1 ~ 0xA8 控制指令的回复帧均为此格式：
*        DATA[1] 温度, DATA[2..3] 转矩电流 iq, DATA[4..5] 转速, DATA[6..7] 编码器位置
*/
static void LK_Motor_Parse_Status2(LK_MOTOR_DRIVES *motor, const uint8_t *data) {
    const uint16_t last_rotor_angle = motor->rotor_angle;

    CODEC codec;
    Codec_Init(&codec, (uint8_t*)data, Little_Endian);
    Codec_Decode_Skip(&codec, 8);
    motor->temperature    = Codec_Decode_Int8(&codec);
    motor->torque_current = Codec_Decode_Int16(&codec);
    motor->rotor_speed    = Codec_Decode_Int16(&codec);
    motor->rotor_angle    = Codec_Decode_Uint16(&codec);

    const int32_t resolution = (int32_t)motor->encoder_resolution;
    // 状态 2 编码器为输出轴编码器：一圈对应输出轴 360°
    const float angle_per_count = 360.0f / (float)resolution;

    if (!motor->encoder_synced) {
        motor->encoder_synced = 1;
        // 首次反馈以编码器当前绝对角度初始化多圈角度
        motor->total_angle = (float)motor->rotor_angle * angle_per_count + motor->rotor_angle_offset;
    } else {
        int32_t delta_angle = (int32_t)motor->rotor_angle - (int32_t)last_rotor_angle;

        if (delta_angle > resolution / 2) {
            delta_angle -= resolution;
        } else if (delta_angle < -resolution / 2) {
            delta_angle += resolution;
        }

        motor->total_angle += (float)delta_angle * angle_per_count;
    }
}

/**
* @brief 处理电机反馈数据
* @param user_can CAN 总线驱动结构体指针
* @note  会在初始化时自动注册到 CAN 总线接收回调函数表
*/
static void LK_Motor_Handle(void* user_can) {
    const CAN_DRIVES *can = (CAN_DRIVES*)user_can;

    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        LK_MOTOR_DRIVES *motor = motor_drives[motor_index];

        if (motor->can->hcan != can->hcan)
            continue;

        // V2.35 协议回复帧标识符与指令帧相同，V2.36 协议回复帧标识符为 0x180 + ID
        if (can->rx_msg.StdId != motor->ctrl_id && can->rx_msg.StdId != motor->fdb_id)
            continue;

        const uint8_t *data = can->rx_msg.Data;

        switch (data[0]) {
            case LK_CMD_READ_STATUS1:
            case LK_CMD_CLEAR_ERROR:
                LK_Motor_Parse_Status1(motor, data);
                break;

            case LK_CMD_READ_STATUS2:
            case LK_CMD_TORQUE_CONTROL:
            case LK_CMD_SPEED_CONTROL:
            case LK_CMD_MULTI_ANGLE_CONTROL:
            case LK_CMD_SINGLE_ANGLE_CONTROL:
                LK_Motor_Parse_Status2(motor, data);
                break;

            default:
                break;
        }

        break;
    }
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化瓴控电机
* @param lk_motor            瓴控电机驱动结构体指针
* @param user_can            CAN 总线结构体指针
* @param id                  电机 ID (1 ~ 32)
* @param rotor_angle_offset  电机零点偏移量 单位：角度
* @param gear_ratio          减速比
* @param motor_type          电机系列
* @param mode                控制模式
* @param encoder_bits        编码器位数
* @note  电机上电后默认处于开启状态，若之前被 0x80 指令关闭，需调用 LK_Motor_Run 重新开启
*/
void LK_Motor_Init(LK_MOTOR_DRIVES *lk_motor, CAN_DRIVES* user_can, const uint8_t id, const float rotor_angle_offset,
                   const float gear_ratio, const Lk_Motor_Type motor_type, const Lk_Control_Mode mode, const Lk_Encoder_Bits encoder_bits) {

    memset(lk_motor, 0, sizeof(LK_MOTOR_DRIVES));

    // 绑定接口
    lk_motor->Set_Motor_State = LK_Motor_Set_State;
    lk_motor->Set_Power_Limit = LK_Motor_Set_Power_Limit;
    lk_motor->Set_Rotor_Angle_Offset = LK_Motor_Set_Rotor_Angle_Offset;
    lk_motor->Get_Power_Limit = LK_Motor_Get_Power_Limit;
    lk_motor->Get_Motor_Speed = LK_Motor_Get_Speed;
    lk_motor->Get_Motor_Angle = LK_Motor_Get_Angle;
    lk_motor->Get_Motor_Current = LK_Motor_Get_Current;

    lk_motor->can = user_can;
    lk_motor->id = id;
    lk_motor->motor_type = motor_type;
    lk_motor->gear_ratio = gear_ratio;
    lk_motor->control_mode = mode;
    lk_motor->ctrl_id = LK_MOTOR_CTRL_ID_BASE + id;
    lk_motor->fdb_id = LK_MOTOR_FDB_ID_BASE + id;
    lk_motor->rotor_angle_offset = rotor_angle_offset;
    lk_motor->max_speed = LK_MOTOR_DEFAULT_MAX_SPEED;

    lk_motor->encoder_bits = encoder_bits;
    switch (encoder_bits) {
        case LK_Encoder_14bit:
            lk_motor->encoder_resolution = 16384;
            break;
        case LK_Encoder_15bit:
            lk_motor->encoder_resolution = 32768;
            break;
        case LK_Encoder_16bit:
        case LK_Encoder_18bit:
        default:
            lk_motor->encoder_resolution = 65536;
            break;
    }

    uint8_t is_callback_register = 0;
    uint8_t is_motor_register = 0;
    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        const LK_MOTOR_DRIVES *motor = motor_drives[motor_index];
        if (motor->can->hcan == user_can->hcan)
            is_callback_register = 1;
        if (motor == lk_motor)
            is_motor_register = 1;
    }

    if (is_motor_register == 0 && motor_num < LK_MOTOR_NUM) {
        motor_drives[motor_num] = lk_motor;
        motor_num++;
    }

    if (is_callback_register == 0) {
        CAN_RegisterCallback(user_can, LK_Motor_Handle);

        if (execute_task_num < CAN_NUM) {
            SysTick_Task *task = &execute_tasks[execute_task_num++];
            SysTick_InitTask(task, user_can, 100, LK_MOTOR_EXECUTE_PERIOD, Task_REPEAT, LK_Motor_Execute);
            SysTick_StartTask(task);
        }
    }
}

/**
* @brief 执行电机控制指令
* @param user_can CAN 总线驱动结构体指针
* @note
*/
static void LK_Motor_Execute(void* user_can) {
    CAN_DRIVES *can = (CAN_DRIVES*)user_can;

    for (uint8_t motor_index = 0; motor_index < motor_num; motor_index++) {
        const LK_MOTOR_DRIVES *motor = motor_drives[motor_index];
        if (motor->can != can)
            continue;

        uint8_t frame[8] = {0};
        uint8_t send = 1;
        CODEC codec;
        Codec_Init(&codec, frame, Little_Endian);

        // 单圈位置控制需要先获得当前角度才能做劣弧优化，未同步前先读取状态 2
        if (motor->control_mode == LK_Single_angle && !motor->encoder_synced) {
            Codec_Encode_Uint8(&codec, LK_CMD_READ_STATUS2);
            CAN_Send(can, motor->ctrl_id, frame, 8);
            continue;
        }

        switch (motor->control_mode) {
            case LK_Torque_current: {
                const float iq_control = Math_Clamp(
                    motor->target / (LK_Motor_Current_Per_LSB(motor) * 1000.0f),
                    -(float)LK_MOTOR_IQ_MAX, (float)LK_MOTOR_IQ_MAX);

                Codec_Encode_Uint8(&codec, LK_CMD_TORQUE_CONTROL);
                Codec_Decode_Skip(&codec, 24);
                Codec_Encode_Int16(&codec, (int16_t)Math_Round(iq_control));
                break;
            }

            case LK_Rotor_speed: {
                const float speed_control = Math_Clamp(
                    motor->target * motor->gear_ratio * LK_MOTOR_SPEED_TO_LSB,
                    -LK_MOTOR_COUNT_LIMIT, LK_MOTOR_COUNT_LIMIT);

                Codec_Encode_Uint8(&codec, LK_CMD_SPEED_CONTROL);
                Codec_Decode_Skip(&codec, 24);
                Codec_Encode_Int32(&codec, Math_Round(speed_control));
                break;
            }

            case LK_Multi_angle: {
                const uint16_t max_speed = LK_Motor_Max_Speed_To_Control(motor->max_speed, motor->gear_ratio);
                const float motor_target = motor->target - motor->rotor_angle_offset;
                const float angle_control = Math_Clamp(
                    motor_target * motor->gear_ratio * LK_MOTOR_ANGLE_TO_LSB,
                    -LK_MOTOR_COUNT_LIMIT, LK_MOTOR_COUNT_LIMIT);

                Codec_Encode_Uint8(&codec, LK_CMD_MULTI_ANGLE_CONTROL);
                Codec_Decode_Skip(&codec, 8);
                Codec_Encode_Uint16(&codec, max_speed);
                Codec_Encode_Int32(&codec, Math_Round(angle_control));
                break;
            }

            case LK_Single_angle: {
                const float motor_target = motor->target - motor->rotor_angle_offset;

                // 劣弧优化
                const float angle_delta = Math_WrapAngleDeg(motor->target - motor->total_angle);
                float target_angle = Math_WrapAngleDeg(motor_target);
                if (target_angle < 0.0f) target_angle += 360.0f;
                const uint16_t max_speed = LK_Motor_Max_Speed_To_Control(motor->max_speed, motor->gear_ratio);

                Codec_Encode_Uint8(&codec, LK_CMD_SINGLE_ANGLE_CONTROL);
                Codec_Encode_Uint8(&codec, angle_delta >= 0.0f ? 0 : 1);
                Codec_Encode_Uint16(&codec, max_speed);
                Codec_Encode_Uint32(&codec, (uint32_t)Math_Round(
                    target_angle * motor->gear_ratio * LK_MOTOR_ANGLE_TO_LSB));
                break;
            }

            default:
                send = 0;
                break;
        }

        if (send)
            CAN_Send(can, motor->ctrl_id, frame, 8);
    }
}

/* 接口函数实现 --------------------------------------------------------------*/
/**
* @brief 设置电机运动状态
* @param motor 电机驱动结构体指针
* @param value 目标值
*/
void LK_Motor_Set_State(void* motor, const float value) {
    LK_MOTOR_DRIVES *lk_motor = (LK_MOTOR_DRIVES*)motor;
    lk_motor->target = value;
}

/**
* @brief 设置电机功率上限，瓴控电机不使用，函数留空
* @param motor       瓴控电机驱动结构体指针
* @param power_limit 功率上限 单位：W
*/
void LK_Motor_Set_Power_Limit(void* motor, const float power_limit) {
    (void)motor;
    (void)power_limit;
}

/**
* @brief 获取电机功率上限，瓴控电机不使用，函数留空
* @param motor 瓴控电机驱动结构体指针
* @return 0
*/
float LK_Motor_Get_Power_Limit(void* motor) {
    (void)motor;
    return 0.0f;
}

/**
* @brief 设置电机转子角度零点偏移
* @param motor 电机驱动结构体指针
* @param angle 零点偏移角度 单位：度
*/
void LK_Motor_Set_Rotor_Angle_Offset(void* motor, const float angle) {
    LK_MOTOR_DRIVES *lk_motor = (LK_MOTOR_DRIVES*)motor;
    const float offset_delta = angle - lk_motor->rotor_angle_offset;
    lk_motor->rotor_angle_offset = angle;

    if (lk_motor->encoder_synced)
        lk_motor->total_angle += offset_delta;
}

/**
* @brief 获取电机转速
* @param motor 电机驱动结构体指针
* @return 电机转速 单位：rpm
*/
float LK_Motor_Get_Speed(void* motor) {
    const LK_MOTOR_DRIVES *lk_motor = (LK_MOTOR_DRIVES*)motor;
    return (float)lk_motor->rotor_speed / (LK_MOTOR_RPM_TO_DPS * lk_motor->gear_ratio);
}

/**
* @brief 获取电机多圈角度
* @param motor 电机驱动结构体指针
* @return 电机多圈角度 单位：度
*/
float LK_Motor_Get_Angle(void* motor) {
    const LK_MOTOR_DRIVES *lk_motor = (LK_MOTOR_DRIVES*)motor;
    return lk_motor->total_angle;
}

/**
* @brief 获取电机转矩电流
* @param motor 电机驱动结构体指针
* @return 电机转矩电流 单位：mA
*/
float LK_Motor_Get_Current(void* motor) {
    const LK_MOTOR_DRIVES *lk_motor = (LK_MOTOR_DRIVES*)motor;
    return (float)lk_motor->torque_current * LK_Motor_Current_Per_LSB(lk_motor) * 1000.0f;
}

/* 扩展函数实现 --------------------------------------------------------------*/
/**
* @brief 设置位置控制模式下的最大转速
* @param motor     瓴控电机驱动结构体指针
* @param max_speed 最大转速 单位：rpm
*/
void LK_Motor_Set_Max_Speed(LK_MOTOR_DRIVES *motor, const float max_speed) {
    motor->max_speed = max_speed;
}

/**
* @brief 电机运行
* @param motor 瓴控电机驱动结构体指针
*/
void LK_Motor_Run(const LK_MOTOR_DRIVES *motor) {
    LK_Motor_Send_Command(motor, LK_CMD_MOTOR_RUN);
}

/**
* @brief 电机停止
* @param motor 瓴控电机驱动结构体指针
*/
void LK_Motor_Stop(const LK_MOTOR_DRIVES *motor) {
    LK_Motor_Send_Command(motor, LK_CMD_MOTOR_STOP);
}

/**
* @brief 电机关闭
* @param motor 瓴控电机驱动结构体指针
*/
void LK_Motor_Off(const LK_MOTOR_DRIVES *motor) {
    LK_Motor_Send_Command(motor, LK_CMD_MOTOR_OFF);
}

/**
* @brief 清除电机错误标志
* @param motor 瓴控电机驱动结构体指针
*/
void LK_Motor_Clear_Error(const LK_MOTOR_DRIVES *motor) {
    LK_Motor_Send_Command(motor, LK_CMD_CLEAR_ERROR);
}

/**
* @brief 读取电机状态
* @param motor 瓴控电机驱动结构体指针
* @note  温度、母线电压、母线电流、电机状态、错误标志。
*        反馈为异步更新，数据会在 CAN 接收回调中写入结构体
*/
void LK_Motor_Read_Status(const LK_MOTOR_DRIVES *motor) {
    LK_Motor_Send_Command(motor, LK_CMD_READ_STATUS1);
}

#endif /* HAL_CAN_MODULE_ENABLED */
