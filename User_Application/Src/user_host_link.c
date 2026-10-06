#include "../../Core/Inc/bsp.h"
#include "../user_host_link.h"

#define TELEMETRY_PERIOD_MS 10U
#define COMMAND_TIMEOUT_MS 300U
#define TELEMETRY_FIELDS 17U

/* All fields are single-word values on Cortex-M4. The main-loop snapshot is
 * copied under a short interrupt mask so one CSV row uses one SysTick sample. */
static volatile int32_t telemetry[TELEMETRY_FIELDS];
static volatile uint8_t telemetry_ready;
static volatile int32_t yaw_count;
static volatile int32_t current_offsets[4];
static volatile int32_t pwm_percent[4] = {50, 50, 50, 50};
static volatile uint32_t command_at_ms;
static volatile uint8_t command_seen;
static volatile uint8_t initialized;

static int32_t clamp_i32(int32_t value, int32_t low, int32_t high) {
    return value < low ? low : (value > high ? high : value);
}

/* Keep angle in 0.01 degrees without float precision loss or an out-of-range
 * float-to-int cast. The transmitted signed word wraps modulo 2^32; the host
 * reconstructs the small difference between successive 100 Hz samples. */
static int32_t motor_centidegrees(const DJI_MOTOR_DRIVES *motor) {
    const int64_t centidegrees = (int64_t)motor->total_angle * 36000LL / 8191LL;
    const uint32_t wrapped = (uint32_t)centidegrees;
    return wrapped <= 0x7FFFFFFFU ? (int32_t)wrapped
                                  : (int32_t)((int64_t)wrapped - 0x100000000LL);
}

void HostLink_Init(void) {
    initialized = 1;
}

/* Called at 1 kHz. No printf, scanf, heap allocation or UART queue work here. */
void HostLink_Tick(void) {
    if (!initialized) return;

    const uint32_t now = HAL_GetTick();
    if (now % TELEMETRY_PERIOD_MS == 0U) {
        telemetry[0] = (int32_t)now;
        telemetry[1] = yaw_count;
        telemetry[2] = motor_centidegrees(&user_top_motor);
        telemetry[3] = (int32_t)(100.0f * DJI_Motor_Get_Speed(&user_top_motor));
        telemetry[4] = (int32_t)(100.0f * DJI_Motor_Get_Current(&user_top_motor));
        telemetry[5] = motor_centidegrees(&user_bottom_motor);
        telemetry[6] = (int32_t)(100.0f * DJI_Motor_Get_Speed(&user_bottom_motor));
        telemetry[7] = (int32_t)(100.0f * DJI_Motor_Get_Current(&user_bottom_motor));
        telemetry[8] = motor_centidegrees(&user_left_motor);
        telemetry[9] = (int32_t)(100.0f * DJI_Motor_Get_Speed(&user_left_motor));
        telemetry[10] = (int32_t)(100.0f * DJI_Motor_Get_Current(&user_left_motor));
        telemetry[11] = motor_centidegrees(&user_right_motor);
        telemetry[12] = (int32_t)(100.0f * DJI_Motor_Get_Speed(&user_right_motor));
        telemetry[13] = (int32_t)(100.0f * DJI_Motor_Get_Current(&user_right_motor));
        telemetry[14] = motor_centidegrees(&user_pedal_motor);
        telemetry[15] = (int32_t)(100.0f * DJI_Motor_Get_Speed(&user_pedal_motor));
        telemetry[16] = (int32_t)(100.0f * DJI_Motor_Get_Current(&user_pedal_motor));
        telemetry_ready = 1;
    }

    /* Preserve the existing 1350-unit pretension ramp and motor directions.
     * Loss of host refresh removes only the additive command. */
    static float pretension = 0.0f;
    if (pretension < 1350.0f) pretension += 1.0f;
    const uint8_t fresh = command_seen && (uint32_t)(now - command_at_ms) <= COMMAND_TIMEOUT_MS;
    const float top = fresh ? (float)current_offsets[0] : 0.0f;
    const float bottom = fresh ? (float)current_offsets[1] : 0.0f;
    const float left = fresh ? (float)current_offsets[2] : 0.0f;
    const float right = fresh ? (float)current_offsets[3] : 0.0f;
    DJI_Motor_Set_State(&user_top_motor, -(pretension + top));
    DJI_Motor_Set_State(&user_bottom_motor, -(pretension + bottom));
    DJI_Motor_Set_State(&user_left_motor, pretension + left);
    DJI_Motor_Set_State(&user_right_motor, -(pretension + right));
    PWM_Set_Duty(&user_pwm_1, fresh ? (float)pwm_percent[0] / 100.0f : 0.5f);
    PWM_Set_Duty(&user_pwm_2, fresh ? (float)pwm_percent[1] / 100.0f : 0.5f);
    PWM_Set_Duty(&user_pwm_3, fresh ? (float)pwm_percent[2] / 100.0f : 0.5f);
    PWM_Set_Duty(&user_pwm_4, fresh ? (float)pwm_percent[3] / 100.0f : 0.5f);

    HAL_GPIO_WritePin(GPIOI, GPIO_PIN_6, yaw_count > 420 ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOI, GPIO_PIN_7, yaw_count < -420 ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* Called from the main loop. A partial command is retained until newline.
 * Only a fully parsed 8-value command refreshes the MCU watchdog. */
void HostLink_Poll(void) {
    if (!initialized) return;
    int32_t incoming_yaw;
    if (UART_Scanf(&user_uart_3, "%d", &incoming_yaw) == 1) {
        yaw_count = incoming_yaw;
    }

    int32_t command[8];
    for (uint8_t n = 0; n < 4; n++) {
        const int32_t parsed = UART_ScanfLine(&user_debug_uart,
            "%d,%d,%d,%d,%d,%d,%d,%d",
            &command[0], &command[1], &command[2], &command[3],
            &command[4], &command[5], &command[6], &command[7]);
        if (parsed < 0) break;
        if (parsed != 8) continue;
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        for (uint8_t i = 0; i < 4; i++) {
            current_offsets[i] = clamp_i32(command[i], -8000, 8000);
            pwm_percent[i] = clamp_i32(command[i + 4], 0, 100);
        }
        command_at_ms = HAL_GetTick();
        command_seen = 1;
        __set_PRIMASK(mask);
    }

    if (!telemetry_ready) return;
    int32_t sample[TELEMETRY_FIELDS];
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!telemetry_ready) {
        __set_PRIMASK(mask);
        return;
    }
    for (uint8_t i = 0; i < TELEMETRY_FIELDS; i++) sample[i] = telemetry[i];
    telemetry_ready = 0;
    __set_PRIMASK(mask);

    UART_Printf(&user_debug_uart,
        "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
        sample[0], sample[1], sample[2], sample[3], sample[4], sample[5],
        sample[6], sample[7], sample[8], sample[9], sample[10], sample[11],
        sample[12], sample[13], sample[14], sample[15], sample[16]);
}
