/****************************************************************
* Author: T. LUM and R. MARTIN
* CPEG222 Robot Parade logic, 11/30/26, V1
* Pure logic (no hardware access), so it can be tested on a PC.
* Line position from the five IR sensors, follower gap to speed map, steering.
****************************************************************/
#include "parade.h"
#include "config.h"

static const int32_t irWhite[5] = IR_WHITE_INIT;
static const int32_t irLine[5] = IR_LINE_INIT;
static const int32_t position[5] = {1500, 1000, 0, -1000, -1500};  // 1000 = 16 mm

void Line_Read(const uint16_t *ir, line_t *out) {
    int32_t sum = 0, wsum = 0, maxN = 0;
    uint8_t mask = 0;
    for (int i = 0; i < 5; i++) {
        int32_t n = ((int32_t)ir[i] - irWhite[i]) * 1000 / (irLine[i] - irWhite[i]);
        if (n < 0) {
            n = 0;
        } else if (n > 1000) {
            n = 1000;
        }
        if (n >= IR_ON_LEVEL) {
            mask |= (uint8_t)(1U << i);
        }
        if (n >= IR_NOISE_FLOOR) {
            sum += n;
            wsum += n * position[i];
        }
        if (n > maxN) {
            maxN = n;
        }
    }
    out->mask = mask;
    out->seen = (maxN >= IR_SEEN_LEVEL) ? 1 : 0;
    out->pos = (sum > 0) ? (wsum / sum) : 0;
}

int32_t Gap_Speed(int32_t d) {
    if (d <= GAP_STOP_MM) {
        return 0;
    }
    if (d < GAP_TARGET_MM) {            // stop to cruise
        return (BASE_PCT10 * (d - GAP_STOP_MM)) / (GAP_TARGET_MM - GAP_STOP_MM);
    }
    if (d < GAP_FAR_MM) {               // cruise to catch up
        return BASE_PCT10 + ((MAX_PCT10 - BASE_PCT10) * (d - GAP_TARGET_MM)) / (GAP_FAR_MM - GAP_TARGET_MM);
    }
    return MAX_PCT10;
}

int32_t Pct10_To_Rpm10(int32_t pct10) {
    return (pct10 * FULL_RPM) / 100;    // 1000 tenths of a percent = FULL_RPM x 10
}

int32_t Slew(int32_t cur, int32_t want) {
    if (want > cur + ACCEL_RPM10) {
        return cur + ACCEL_RPM10;
    }
    if (want < cur - DECEL_RPM10) {
        return cur - DECEL_RPM10;
    }
    return want;
}

int32_t Steer(int32_t error, int32_t dError) {
    int32_t c = (STEER_KP * error + STEER_KD * dError) / 100;
    if (c > STEER_MAX) {
        c = STEER_MAX;
    } else if (c < -STEER_MAX) {
        c = -STEER_MAX;
    }
    return c;
}

int32_t Median3(int32_t a, int32_t b, int32_t c) {
    if (a > b) { int32_t t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return (a > b) ? a : b;
}

int32_t Curve_Limit(int32_t want, int32_t error, uint8_t mask, uint8_t follower) {
    int32_t e = (error < 0) ? -error : error;
    int32_t cruise = Pct10_To_Rpm10(BASE_PCT10);
    int32_t out = want;
    if (want <= 0) {
        return want;
    }
    if (follower && (e > CURVE_ERR || (mask & 0x11)) && out > cruise) {
        out = cruise;                   // no catching up in a curve
    }
    out -= (e * CURVE_SLOW) / 100;
    if (out < CURVE_MIN_RPM10) {
        out = (want < CURVE_MIN_RPM10) ? want : CURVE_MIN_RPM10;
    }
    return out;
}
