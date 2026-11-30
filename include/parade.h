#ifndef PARADE_H
#define PARADE_H
#include <stdint.h>

typedef struct {
    int32_t pos;        // line position, 1000 = 16 mm, positive = line to the right
    uint8_t mask;       // bit 0 = IR1 (far right) ... bit 4 = IR5 (far left), on the tape
    uint8_t seen;       // 1 when the line is under the sensors
} line_t;

void Line_Read(const uint16_t *ir, line_t *out);
int32_t Gap_Speed(int32_t dMm);                 // follower speed from the gap, tenths of a percent
int32_t Pct10_To_Rpm10(int32_t pct10);          // tenths of a percent to 0.1 RPM
int32_t Slew(int32_t cur, int32_t want);        // limit speed change per control tick
int32_t Steer(int32_t error, int32_t dError);   // 0.1 RPM differential, positive = turn right
int32_t Curve_Limit(int32_t want, int32_t error, uint8_t mask, uint8_t follower);  // slow down in curves
int32_t Median3(int32_t a, int32_t b, int32_t c);
#endif
