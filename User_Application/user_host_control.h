#ifndef USER_HOST_CONTROL_H
#define USER_HOST_CONTROL_H
#include <stdint.h>

/* GM6020 current commands: 16384 counts = 3 A. Clamp final current to 2.5 A. */
#define HOST_MOTOR_CURRENT_LIMIT 13653
/* Ideal rope tension cap includes pretension and additive commands.
 * Keep these mechanical constants in sync with host calibration when changed.
 * This is Kt*I/r, not a measured dynamic tension guarantee. Pedal stays 2.5 A. */
#define HOST_ROPE_TENSION_LIMIT_N 70L
#define HOST_DRUM_RADIUS_TENTH_MM 155L
#define HOST_TORQUE_CONSTANT_MILLI_NM_PER_A 741L
#define HOST_ROPE_CURRENT_LIMIT ((HOST_ROPE_TENSION_LIMIT_N * HOST_DRUM_RADIUS_TENTH_MM * 16384L) / (30L * HOST_TORQUE_CONSTANT_MILLI_NM_PER_A))
#define HOST_PRETENSION_CURRENT 1350
#define HOST_CURRENT_RAMP_MS 3000U
#define HOST_CONTROL_VERSION 2

/* Legacy eight values, or the same eight followed by absolute pedal current. */
int HostControl_ParseLine(const char *line, int32_t command[9]);
int32_t HostControl_LimitCurrent(int32_t current);
int32_t HostControl_LimitRopeCurrent(int32_t current);
#endif
