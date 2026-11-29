/* Standalone host test of the real command parser, current output and watchdog.
 * gcc this file plus User_Application/Src/user_host_control.c; no device I/O. */
#include <assert.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define HOST_LINK_TEST
#ifndef HOST_IMU_LINE_DELIMITED
#define HOST_IMU_LINE_DELIMITED 1
#endif
#include "../../User_Application/user_host_protocol.h"
typedef struct { int32_t total_angle; int16_t rotor_speed,torque_current; uint8_t temperate; float target; } DJI_MOTOR_DRIVES;
static DJI_MOTOR_DRIVES user_top_motor, user_bottom_motor, user_left_motor, user_right_motor, user_pedal_motor;
static int user_uart_3, user_debug_uart, user_pwm_1, user_pwm_2, user_pwm_3, user_pwm_4;
static float duties[4];
static uint32_t now_ms;
static uint8_t pending[HOST_WIRE_COMMAND_SIZE];
static uint16_t pending_length;
static uint8_t last_telemetry[HOST_WIRE_TELEMETRY_SIZE];
#define GPIOI 0
#define GPIO_PIN_6 6
#define GPIO_PIN_7 7
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
static uint32_t HAL_GetTick(void) { return now_ms; }
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t value) { (void)value; }
static void DJI_Motor_Set_State(DJI_MOTOR_DRIVES *m, float target) { m->target = target; }
static void PWM_Set_Duty(int *p, float duty) {
    int i = p == &user_pwm_1 ? 0 : p == &user_pwm_2 ? 1 : p == &user_pwm_3 ? 2 : 3;
    duties[i] = duty;
}
static void HAL_GPIO_WritePin(int port, int pin, int value) { (void)port; (void)pin; (void)value; }
#if HOST_IMU_LINE_DELIMITED
static char imu_text[128];
static int32_t UART_ReadLine(int *uart, char *buffer, uint16_t capacity) {
    (void)uart;
    char *end = strchr(imu_text, '\n');
    if (!end) return -1;
    size_t length = (size_t)(end - imu_text);
    const size_t consumed = length + 1;
    if (length >= capacity) length = 0;
    memcpy(buffer, imu_text, length); buffer[length] = '\0';
    memmove(imu_text, imu_text + consumed, strlen(imu_text + consumed) + 1);
    return (int32_t)length;
}
#else
static int UART_Scanf(int *uart, const char *format, ...) { (void)uart; (void)format; return 0; }
#endif
static uint16_t UART_ReadBytes(int *uart, uint8_t *buffer, uint16_t capacity) {
    (void)uart;
    uint16_t length=pending_length<capacity?pending_length:capacity;
    memcpy(buffer,pending,length);pending_length-=length;
    memmove(pending,pending+length,pending_length);return length;
}
static uint16_t UART_TxPending(const int *uart) { (void)uart; return 0; }
static void UART_Send_Data(int *uart, const char *data, uint16_t length) {
    (void)uart;
    assert(length==sizeof(last_telemetry));memcpy(last_telemetry,data,length);
}
#include "../../User_Application/Src/user_host_link.c"

static uint32_t next_sequence;
static void prepare(uint32_t sequence, uint32_t host_time, const int32_t command[9]) {
    uint8_t payload[HOST_WIRE_COMMAND_PAYLOAD];
    HostWire_Put32(payload,sequence);HostWire_Put32(payload+4,host_time);
    for (unsigned i=0;i<4;i++) { HostWire_Put16(payload+8+2*i,(uint16_t)command[i]);payload[16+i]=(uint8_t)command[4+i]; }
    HostWire_Put16(payload+20,(uint16_t)command[8]);
    HostWire_Encode(pending,HOST_WIRE_COMMAND,payload,sizeof(payload));pending_length=sizeof(pending);
}
static void send(const char *line) {
    int32_t values[9]={0};int valid=HostControl_ParseLine(line,values);
    prepare(++next_sequence,now_ms+1000,values);
    if (!valid) pending[28]^=1;
    HostLink_Poll();HostLink_Tick();
}

static void check_motion_guard(void) {
    HostMotionGuard guard = {0}; int32_t angles[4] = {0};
    /* Tiny high-rate oscillations must not accumulate absolute path length. */
    for (uint32_t t=0;t<2000;t++) {
        angles[0]=(t%2)?100:-100;
        assert(!HostMotion_Update(&guard,t,angles,1));
    }
    memset(&guard,0,sizeof(guard));
    for (uint32_t t=0;t<300;t++) {
        angles[0]=(int32_t)t*40;
        if (HostMotion_Update(&guard,t,angles,1)) break;
    }
    assert(guard.fault);
    for (uint32_t t=1000;t<1300;t++) assert(HostMotion_Update(&guard,t,angles,0));
    assert(!HostMotion_Update(&guard,1300,angles,0));
    assert(!HostMotion_Update(&guard,1301,angles,1));
    /* Signed accumulator and millisecond wrap remain small displacements. */
    memset(&guard,0,sizeof(guard)); angles[0]=INT32_MAX-10;
    assert(!HostMotion_Update(&guard,0xfffffff0U,angles,1));
    angles[0]=INT32_MIN+20;
    assert(!HostMotion_Update(&guard,20,angles,1));
}

int main(void) {
    check_motion_guard();
    HostLink_Init();
#if HOST_IMU_LINE_DELIMITED
    strcpy(imu_text, "12"); HostLink_Poll(); assert(yaw_count == 0);
    strcat(imu_text, "34\n"); HostLink_Poll(); assert(yaw_count == 1234);
    strcpy(imu_text, "1250\n1300\n"); HostLink_Poll(); assert(yaw_count == 1300);
    strcpy(imu_text, "700oops\n"); HostLink_Poll(); assert(yaw_count == 1300);
    yaw_count = 0;
#endif
    int32_t parsed[9] = {123};
    assert(HostControl_ParseLine("1,2,3,4,50,50,50,50", parsed) == 8 && parsed[8] == 0);
    assert(HostControl_ParseLine("1,2,3,4,50,50,50,50,-13653", parsed) == 9 && parsed[8] == -13653);
    const char *invalid[] = {"1,2,3", "1,2,3,4,50,50,50,50,", "1,2,3,4,50,50,50,50,bad",
        "1,2,3,4,50,50,50,50,0,1", "2147483648,2,3,4,50,50,50,50", "1,2,3,4,50,50,50,50x"};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
        assert(HostControl_ParseLine(invalid[i], parsed) == 0);
    assert(HostControl_LimitCurrent(30000) == 13653);
    assert(HostControl_LimitCurrent(-30000) == -13653);
    assert(HostControl_LimitRopeCurrent(30000) == HOST_ROPE_CURRENT_LIMIT);
    assert(HostControl_LimitRopeCurrent(-30000) == -HOST_ROPE_CURRENT_LIMIT);
    assert(HOST_ROPE_CURRENT_LIMIT*3.0/16384.0*0.741/0.0155 <= 70.0);

    HostLink_Init();
    for (now_ms = 0; now_ms <= 1400; ++now_ms) HostLink_Tick();
    assert(user_top_motor.target == 0 && user_bottom_motor.target == 0);
    assert(user_left_motor.target == 0 && user_right_motor.target == 0 && user_pedal_motor.target == 0);
    for (unsigned i = 0; i < 4; ++i) assert(duties[i] == 0.5f);
    send("0,0,0,0,50,50,50,50,0");
    assert(user_top_motor.target == 0 && user_left_motor.target == 0);
    const uint32_t ramp_begin = now_ms;
    for (++now_ms; now_ms <= ramp_begin + HOST_CURRENT_RAMP_MS; ++now_ms) {
        if (now_ms % 100 == 0) send("0,0,0,0,50,50,50,50,0");
        else HostLink_Tick();
        if (now_ms == ramp_begin + 1500) assert(user_left_motor.target == 675);
        if (now_ms == ramp_begin + 2999) assert(user_left_motor.target < 1350);
        if (now_ms == ramp_begin + 3000) assert(user_left_motor.target == 1350);
    }
    send("30000,-30000,30000,-30000,10,20,30,40,30000");
    assert(user_top_motor.target == -HOST_ROPE_CURRENT_LIMIT && user_left_motor.target == HOST_ROPE_CURRENT_LIMIT);
    assert(user_bottom_motor.target == HOST_ROPE_CURRENT_LIMIT && user_right_motor.target == HOST_ROPE_CURRENT_LIMIT);
    assert(user_pedal_motor.target == 13653);
    assert(duties[3] == 0.4f);
    now_ms += 100;
    send("0,0,0,0,50,50,50,50,-30000");
    assert(user_pedal_motor.target == -13653);
    const uint32_t last_command = command_at_ms;
    send("0,0,0,0,50,50,50,50,bad");
    assert(command_at_ms == last_command && user_pedal_motor.target == -13653);
    now_ms = last_command + 300;
    HostLink_Tick();
    assert(user_pedal_motor.target == -13653);
    now_ms++;
    HostLink_Tick();
    assert(user_pedal_motor.target == 0 && duties[0] == 0.5f);
    assert(user_top_motor.target == 0 && user_bottom_motor.target == 0);
    assert(user_left_motor.target == 0 && user_right_motor.target == 0);
    for (unsigned i = 0; i < 4; ++i) assert(duties[i] == 0.5f);
    send("0,0,0,0,50,50,50,50,-5000");
    assert(user_pedal_motor.target == -5000);
    assert(user_top_motor.target == 0 && user_left_motor.target == 0);
    send("0,0,0,0,50,50,50,50");
    assert(user_pedal_motor.target == 0);
    now_ms += 301;
    HostLink_Tick();
    assert(user_top_motor.target == 0 && user_left_motor.target == 0);
    /* A normal haptic loosening offset remains a tightening (or zero) total
     * current while pretension restarts; it must not unwind the rope. */
    send("-1100,-1100,-1100,-1100,50,50,50,50,0");
    assert(user_top_motor.target <= 0 && user_bottom_motor.target <= 0);
    assert(user_left_motor.target >= 0 && user_right_motor.target <= 0);
    assert(user_left_motor.target < 2);
    now_ms = (now_ms / 10 + 1) * 10;
    HostLink_Tick(); HostLink_Poll();
    assert(last_telemetry[0]==0xa5 && last_telemetry[1]==0x5a);
    assert(HostWire_Get16(last_telemetry+4)==HOST_WIRE_TELEMETRY_PAYLOAD);
    assert(HostWire_Get16(last_telemetry+77)==HostWire_Crc(last_telemetry+2,75));
    assert(HostWire_Get32(last_telemetry+63)==accepted_sequence);
    /* Duplicate/out-of-order commands must not extend the watchdog. */
    uint32_t saved=command_at_ms;int32_t neutral[9]={0,0,0,0,50,50,50,50,0};
    now_ms++;
    prepare(accepted_sequence,123,neutral);HostLink_Poll();assert(command_at_ms==saved);
    prepare(accepted_sequence-1,123,neutral);HostLink_Poll();assert(command_at_ms==saved);
    /* A valid command containing PWM >100 is rejected, even with valid CRC. */
    neutral[4]=101;prepare(++next_sequence,123,neutral);HostLink_Poll();assert(command_at_ms==saved);
    neutral[4]=50;
    /* Truncated frames are retained; only the final CRC byte can authorize. */
    prepare(++next_sequence,0xabcdef01,neutral);uint8_t final=pending[29];pending_length=29;
    HostLink_Poll();assert(command_at_ms==saved);
    pending[0]=final;pending_length=1;HostLink_Poll();assert(command_at_ms==now_ms);
    assert(accepted_host_time==0xabcdef01U);
    /* Sequence wrap is forward; a restarted host can rebase only after expiry. */
    accepted_sequence=0xffffffffU;
    now_ms++;prepare(0,5,neutral);HostLink_Poll();assert(accepted_sequence==0);
    now_ms+=301;prepare(1,6,neutral);HostLink_Poll();assert(accepted_sequence==1);
    user_top_motor.total_angle=0x12345678;user_top_motor.rotor_speed=-123;
    user_top_motor.torque_current=-13653;user_top_motor.temperate=37;
    HostLink_Tick();HostLink_Poll();
    printf("TELEMETRY_HEX ");
    for(unsigned i=0;i<sizeof(last_telemetry);i++)printf("%02x",last_telemetry[i]);
    puts("");
    /* Fault disables all current/PWM; fresh commands alone cannot clear it. */
    user_top_motor.total_angle=0; memset(&motion_guard,0,sizeof(motion_guard));
    now_ms++; send("0,0,0,0,10,20,30,40,5000");
    now_ms++; user_top_motor.total_angle=HOST_MOTION_SPAN_COUNTS+1;
    HostLink_Tick();HostLink_Poll();
    assert(motion_guard.fault && user_left_motor.target==0 && user_pedal_motor.target==0);
    assert(duties[0]==0.5f && (HostWire_Get16(last_telemetry+75)&4U));
    now_ms++;send("0,0,0,0,10,20,30,40,5000");
    assert(user_left_motor.target==0 && motion_guard.fault);
    uint32_t cleared_at=now_ms+1;
    for(now_ms=cleared_at;now_ms<=cleared_at+HOST_MOTION_RESET_MS;now_ms++)
        send("-1350,-1350,-1350,-1350,50,50,50,50,0");
    assert(!motion_guard.fault && user_left_motor.target==0);
    puts("HOST_CONTROL_RESULT PASS: CRC16, range/partial/replay/wrap guards, ideal 70 N total rope cap, signed 2.5 A pedal, 300ms timeout ALL currents zero/PWM50, 3s ramp, native telemetry");
    return 0;
}
