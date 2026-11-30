/****************************************************************
* Robot Parade settings. Everything you might tune is here.
* Speeds are in tenths of a percent of full servo speed (300 = 30.0 %).
****************************************************************/
#ifndef CONFIG_H
#define CONFIG_H

// IR calibration, IR1 = far right ... IR5 = far left (same numbers on every robot for now)
#define IR_WHITE_INIT   {282, 258, 253, 273, 306}
#define IR_LINE_INIT    {3803, 3695, 3669, 3737, 3847}
#define IR_ON_LEVEL     500             // 0 to 1000 scale, sensor is on the tape above this
#define IR_NOISE_FLOOR  100             // ignored in the line position average
#define IR_SEEN_LEVEL   300             // line counts as seen when any sensor is above this

// Speed
#define FULL_RPM        140             // RPM at SPEED_MAX_US
#define BASE_PCT10      300             // 30 percent, lead speed and follower cruise speed
#define MAX_PCT10       400             // follower catch up limit, straights only (curves cap it at BASE_PCT10)
#define ACCEL_RPM10     30              // 0.1 RPM per control tick, speeding up
#define DECEL_RPM10     90              // 0.1 RPM per control tick, slowing down

// Gap to the robot ahead, mm from the sensor to the back of that robot (6 in = 152, 8 in = 203, 10 in = 254)
#define GAP_STOP_MM     152             // at or below this a follower stops
#define GAP_TARGET_MM   203             // follower runs at BASE_PCT10 here
#define GAP_FAR_MM      254             // at or above this a follower runs at MAX_PCT10
#define GO_MM           254             // armed follower starts when the robot ahead is this far or more
#define GO_MAX_MM       900             // ...but not farther than this
#define ECHO_MISS_LOST  4               // missed pings in a row before the sensor counts as lost

// Curves: the robot slows down when the line is off center, and a follower stops catching up
#define CURVE_ERR       400             // |line error| above this (or an outer sensor on) counts as a curve
#define CURVE_SLOW      6               // slower by |error| x 6 / 100, 0.1 RPM
#define CURVE_MIN_RPM10 250             // never slower than this because of a curve

// Steering, 0.1 RPM units: correction = (KP x error + KD x change in error) / 100
#define STEER_MS        20              // control tick
#define STEER_KP        10
#define STEER_KD        200             // tuned in the oval simulation, see Parade_Notes.md
#define STEER_MAX       300             // largest correction, 0.1 RPM
#define LINE_LOST_MS    500             // no line this long stops the robot

#endif
