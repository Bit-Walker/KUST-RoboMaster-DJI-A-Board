#ifndef HOST_LINK_TEST
#include "../../Core/Inc/bsp.h"
#endif
#include "../user_host_link.h"
#include "../user_host_control.h"
#include "../user_host_protocol.h"
#include "../user_host_motion.h"
#include <stdio.h>

#define COMMAND_TIMEOUT_MS 300U

/* A single latest-snapshot slot. The main loop copies it under a short
 * interrupt mask so each binary frame describes one SysTick sample. */
static volatile uint8_t telemetry[HOST_WIRE_TELEMETRY_PAYLOAD];
static volatile uint8_t telemetry_ready;
static uint32_t sample_sequence;
static volatile int32_t yaw_count;
static volatile int32_t current_offsets[4];
static volatile int32_t pedal_current;
static volatile int32_t pwm_percent[4] = {50, 50, 50, 50};
static volatile uint32_t command_at_ms;
static volatile uint8_t command_seen;
static volatile uint8_t initialized;
static volatile uint32_t accepted_sequence, accepted_host_time;
static HostWire_Parser command_parser;
static HostMotionGuard motion_guard;

static int32_t clamp_i32(int32_t value, int32_t low, int32_t high) {
    return value < low ? low : (value > high ? high : value);
}

void HostLink_Init(void) {
    initialized = 1;
}

/* Called at 1 kHz. No printf, scanf, heap allocation or UART queue work here. */
void HostLink_Tick(void) {
    if (!initialized) return;

    const uint32_t now = HAL_GetTick();
    const uint8_t lease_fresh = command_seen && (uint32_t)(now - command_at_ms) <= COMMAND_TIMEOUT_MS;
    const DJI_MOTOR_DRIVES *motors[5]={&user_top_motor,&user_bottom_motor,&user_left_motor,&user_right_motor,&user_pedal_motor};
    int32_t angles[4];
    uint8_t powered = pedal_current != 0;
    for (unsigned i=0;i<4;i++) {
        angles[i] = motors[i]->total_angle;
        powered |= current_offsets[i] != -HOST_PRETENSION_CURRENT;
    }
    const uint8_t motion_fault = HostMotion_Update(&motion_guard, now, angles, lease_fresh && powered);
    const uint8_t fresh = lease_fresh && !motion_fault;
    if (now % HOST_TELEMETRY_PERIOD_MS == 0U) {
        uint8_t sample[HOST_WIRE_TELEMETRY_PAYLOAD];
        HostWire_Put32(sample, ++sample_sequence);
        HostWire_Put32(sample+4,now);HostWire_Put32(sample+8,(uint32_t)yaw_count);
        for (unsigned i=0;i<5;i++) {
            uint8_t *p=sample+12+9*i;
            HostWire_Put32(p,(uint32_t)motors[i]->total_angle);
            HostWire_Put16(p+4,(uint16_t)motors[i]->rotor_speed);
            HostWire_Put16(p+6,(uint16_t)motors[i]->torque_current);
            p[8]=motors[i]->temperate;
        }
        HostWire_Put32(sample+57,accepted_sequence);HostWire_Put32(sample+61,accepted_host_time);
        HostWire_Put32(sample+65,command_at_ms);
        HostWire_Put16(sample+69,(uint16_t)((command_seen?2U:0U)|
            (fresh?1U:0U)|(motion_fault?4U:0U)|HOST_CAP_ROPE_CURRENT_LIMIT|HOST_CAP_MOTION_WINDOW_GUARD));
        for (unsigned i=0;i<HOST_WIRE_TELEMETRY_PAYLOAD;i++) telemetry[i]=sample[i];
        telemetry_ready = 1;
    }

    /* A missing/expired host command disables ALL motor current, including
     * rope pretension. Fresh commands restore pretension with the normal ramp. */
    static uint32_t ramp_started_ms;
    static uint8_t ramp_active;
    if (!fresh) ramp_active = 0;
    else if (!ramp_active) {
        ramp_started_ms = now;
        ramp_active = 1;
    }
    const uint32_t elapsed_ms = (uint32_t)(now - ramp_started_ms);
    const float resume_scale = !fresh ? 0.0f : elapsed_ms >= HOST_CURRENT_RAMP_MS ? 1.0f
        : (float)elapsed_ms / (float)HOST_CURRENT_RAMP_MS;
    const float pretension = (float)HOST_PRETENSION_CURRENT * resume_scale;
    /* Ramp additive rope currents with the reference tension too. Otherwise
     * a valid steady-state loosening offset could reverse a rope during resume. */
    const float top = fresh ? (float)current_offsets[0] * resume_scale : 0.0f;
    const float bottom = fresh ? (float)current_offsets[1] * resume_scale : 0.0f;
    const float left = fresh ? (float)current_offsets[2] * resume_scale : 0.0f;
    const float right = fresh ? (float)current_offsets[3] * resume_scale : 0.0f;
    DJI_Motor_Set_State(&user_top_motor, fresh ? HostControl_LimitRopeCurrent(-(int32_t)(pretension + top)) : 0);
    DJI_Motor_Set_State(&user_bottom_motor, fresh ? HostControl_LimitRopeCurrent(-(int32_t)(pretension + bottom)) : 0);
    DJI_Motor_Set_State(&user_left_motor, fresh ? HostControl_LimitRopeCurrent((int32_t)(pretension + left)) : 0);
    DJI_Motor_Set_State(&user_right_motor, fresh ? HostControl_LimitRopeCurrent(-(int32_t)(pretension + right)) : 0);
    DJI_Motor_Set_State(&user_pedal_motor, fresh ? HostControl_LimitCurrent(pedal_current) : 0);
    PWM_Set_Duty(&user_pwm_1, fresh ? (float)pwm_percent[0] / 100.0f : 0.5f);
    PWM_Set_Duty(&user_pwm_2, fresh ? (float)pwm_percent[1] / 100.0f : 0.5f);
    PWM_Set_Duty(&user_pwm_3, fresh ? (float)pwm_percent[2] / 100.0f : 0.5f);
    PWM_Set_Duty(&user_pwm_4, fresh ? (float)pwm_percent[3] / 100.0f : 0.5f);

    HAL_GPIO_WritePin(GPIOI, GPIO_PIN_6, yaw_count > 800 ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOI, GPIO_PIN_7, yaw_count < -800 ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* Called from the main loop. CRC-valid, range-valid newer commands alone
 * refresh the watchdog. A host restart may rebase its sequence after expiry.
 * No clock synchronization or scheduled future commands are assumed. */
void HostLink_Poll(void) {
    if (!initialized) return;
#if HOST_IMU_LINE_DELIMITED
    /* Preserve partial IMU numbers; drain complete lines to the latest one.
     * Bound this work so a noisy sensor cannot starve host commands. */
    for (unsigned n = 0; n < 8; n++) {
        char line[32], trailing;
        int incoming_yaw;
        const int32_t length = UART_ReadLine(&user_uart_3, line, sizeof(line));
        if (length < 0) break;
        if (length > 0 && sscanf(line, "%d %c", &incoming_yaw, &trailing) == 1)
            yaw_count = incoming_yaw;
    }
#else
    int32_t incoming_yaw;
    if (UART_Scanf(&user_uart_3, "%d", &incoming_yaw) == 1)
        yaw_count = incoming_yaw;
#endif

    int32_t command[9];uint32_t sequence, host_time;
    uint8_t incoming[128];
    const uint16_t received=UART_ReadBytes(&user_debug_uart,incoming,sizeof(incoming));
    for (uint16_t n=0;n<received;n++) {
        if (!HostWire_Feed(&command_parser,incoming[n],command,&sequence,&host_time)) continue;
        const uint32_t now=HAL_GetTick();
        const uint32_t distance=sequence-accepted_sequence;
        if (command_seen && (uint32_t)(now-command_at_ms)<=COMMAND_TIMEOUT_MS &&
            (distance==0U || distance>=0x80000000U)) continue;
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        for (uint8_t i = 0; i < 4; i++) {
            current_offsets[i] = HostControl_LimitCurrent(command[i]);
            pwm_percent[i] = clamp_i32(command[i + 4], 0, 100);
        }
        pedal_current = HostControl_LimitCurrent(command[8]);
        command_at_ms = HAL_GetTick();
        accepted_sequence=sequence;accepted_host_time=host_time;
        command_seen = 1;
        __set_PRIMASK(mask);
    }

    /* One queued sample at most, plus an active DMA. Preserve latest pending
     * snapshot instead of building a growing queue of old telemetry. */
    if (!telemetry_ready || UART_TxPending(&user_debug_uart)) return;
    uint8_t sample[HOST_WIRE_TELEMETRY_PAYLOAD];
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!telemetry_ready) {
        __set_PRIMASK(mask);
        return;
    }
    for (uint8_t i = 0; i < HOST_WIRE_TELEMETRY_PAYLOAD; i++) sample[i] = telemetry[i];
    telemetry_ready = 0;
    __set_PRIMASK(mask);

    uint8_t frame[HOST_WIRE_TELEMETRY_SIZE];
    HostWire_Encode(frame,HOST_WIRE_TELEMETRY,sample,sizeof(sample));
    UART_Send_Data(&user_debug_uart,(const char*)frame,sizeof(frame));
}
