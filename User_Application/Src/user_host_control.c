#include "../user_host_control.h"
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>

int32_t HostControl_LimitCurrent(int32_t current) {
    return current < -HOST_MOTOR_CURRENT_LIMIT ? -HOST_MOTOR_CURRENT_LIMIT
         : current > HOST_MOTOR_CURRENT_LIMIT ? HOST_MOTOR_CURRENT_LIMIT : current;
}

int32_t HostControl_LimitRopeCurrent(int32_t current) {
    current = HostControl_LimitCurrent(current);
    return current < -HOST_ROPE_CURRENT_LIMIT ? -HOST_ROPE_CURRENT_LIMIT
         : current > HOST_ROPE_CURRENT_LIMIT ? HOST_ROPE_CURRENT_LIMIT : current;
}

int HostControl_ParseLine(const char *line, int32_t command[9]) {
    int32_t values[9] = {0};
    for (int i = 0; i < 9; ++i) {
        char *end;
        errno = 0;
        const long value = strtol(line, &end, 10);
        if (end == line || errno == ERANGE || value < INT32_MIN || value > INT32_MAX) return 0;
        values[i] = (int32_t)value;
        while (isspace((unsigned char)*end)) ++end;
        if (*end == '\0') {
            const int count = i + 1;
            if (count != 8 && count != 9) return 0;
            for (int j = 0; j < 9; ++j) command[j] = values[j];
            return count;
        }
        if (*end != ',' || i == 8) return 0;
        line = end + 1;
    }
    return 0;
}
