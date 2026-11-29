#ifndef USER_HOST_LINK_H
#define USER_HOST_LINK_H

/* Transport setting only; all kinematics/haptics/dither stay on the host.
 * 1 ms = 1 kHz snapshots. Native CAN words avoid float/CSV expansion.
 * Override at build time for compatibility (1, 2, 5, 10 ... ms). */
#ifndef HOST_TELEMETRY_PERIOD_MS
#define HOST_TELEMETRY_PERIOD_MS 1U
#endif
#if HOST_TELEMETRY_PERIOD_MS < 1
#error "HOST_TELEMETRY_PERIOD_MS must be at least 1 ms"
#endif

/* Preserve the existing IMU sender contract until its delimiter is confirmed.
 * Set to 1 only for complete newline-terminated integer samples. */
#ifndef HOST_IMU_LINE_DELIMITED
#define HOST_IMU_LINE_DELIMITED 0
#endif

/* SysTick only captures data and applies the last valid command.
 * CRC encoding, parsing and queue allocation run from the main loop. */
void HostLink_Init(void);
void HostLink_Tick(void);
void HostLink_Poll(void);

#endif
