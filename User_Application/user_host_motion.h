#ifndef USER_HOST_MOTION_H
#define USER_HOST_MOTION_H
#include <stdint.h>
#include <string.h>

/* Native encoder counts, no pose/force algorithm on the MCU. A short window
 * watches displacement span, not the sum of absolute oscillation travel.
 * 360 degrees / 250 ms (~97.4 mm with r=15.5 mm) is a broad runaway guard,
 * not a calibrated mechanical travel limit. Startup has a tighter host guard.
 * A fault stays latched until 300 ms of zero output / expired host lease. */
#define HOST_MOTION_WINDOW_MS 250U
#define HOST_MOTION_SAMPLE_MS 10U
#define HOST_MOTION_SPAN_DEG 360L
#define HOST_MOTION_ENCODER_COUNTS_PER_REV 8191L
#define HOST_MOTION_SPAN_COUNTS (HOST_MOTION_SPAN_DEG * HOST_MOTION_ENCODER_COUNTS_PER_REV / 360L)
#define HOST_MOTION_RESET_MS 300U
#define HOST_MOTION_SLOTS 27U

typedef struct {
    uint32_t stamp[HOST_MOTION_SLOTS], last_sample, inactive_since;
    int32_t angle[HOST_MOTION_SLOTS][4];
    uint8_t count, next, fault, inactive;
} HostMotionGuard;

static inline int64_t HostMotion_Delta(int32_t a, int32_t b) {
    uint32_t delta = (uint32_t)a - (uint32_t)b;
    return delta <= 0x7fffffffU ? (int64_t)delta : (int64_t)delta - 0x100000000LL;
}

static inline uint8_t HostMotion_Update(HostMotionGuard *guard, uint32_t now,
                                       const int32_t angle[4], uint8_t armed) {
    if (!armed) {
        guard->count = guard->next = 0;
        if (!guard->inactive) { guard->inactive = 1; guard->inactive_since = now; }
        if ((uint32_t)(now - guard->inactive_since) >= HOST_MOTION_RESET_MS) guard->fault = 0;
        return guard->fault;
    }
    guard->inactive = 0;
    if (guard->fault) return 1;
    for (unsigned channel = 0; channel < 4; ++channel) {
        int64_t low = 0, high = 0;
        for (unsigned i = 0; i < guard->count; ++i) {
            if ((uint32_t)(now - guard->stamp[i]) > HOST_MOTION_WINDOW_MS) continue;
            int64_t delta = HostMotion_Delta(guard->angle[i][channel], angle[channel]);
            if (delta < low) low = delta;
            if (delta > high) high = delta;
        }
        if (high - low > HOST_MOTION_SPAN_COUNTS) { guard->fault = 1; return 1; }
    }
    if (!guard->count || (uint32_t)(now - guard->last_sample) >= HOST_MOTION_SAMPLE_MS) {
        memcpy(guard->angle[guard->next], angle, sizeof(guard->angle[0]));
        guard->stamp[guard->next] = guard->last_sample = now;
        guard->next = (uint8_t)((guard->next + 1U) % HOST_MOTION_SLOTS);
        if (guard->count < HOST_MOTION_SLOTS) ++guard->count;
    }
    return 0;
}
#endif
