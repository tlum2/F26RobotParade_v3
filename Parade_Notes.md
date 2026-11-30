# Robot Parade V3 (F26RobotParade_v3)

V2: leader switch is SW1.
V3: curve slow down (CURVE_*), followers do not catch up in a curve, catch-up (40 percent) only on straights.

No IMU. Line follow at 30 percent. Ultrasonic gap keeping. Same code on every robot.

## How to run
1. Set SW1: on = LEAD, off = FOLLOWER. The OLED shows the role.
2. Press UP on every robot (arms it). Followers show the gap on the LED bar, one LED per 50 mm.
3. Press UP again on the lead robot. It goes at 30 percent.
4. Each follower starts when the robot ahead is 10 in or more away (and under 900 mm), then holds the gap.
5. UP while running stops a robot. UP again returns to setup.

## Gap control (follower)
- 6 in (152 mm) or less: stop
- 6 to 8 in: ramp up to 30 percent
- 8 to 10 in: ramp up to 40 percent (catch up)
- over 10 in: 40 percent
- Speed changes are slew limited, so no jerks.
- Echo lost (4 misses in a row, 200 ms): follower keeps following the line at 30 percent and flashes all LEDs.
- Line lost for 0.5 s: robot stops, LEDs alternate, OLED says Lost the line.

## Wiring
HC-SR04: TRIG PE3, ECHO PG1 (same as Demo11). Tape an index card on the back of each robot if the echo is weak.
The sensor must face forward and be level, roughly at the height of the card on the robot ahead.

## Tuning (include/config.h)
STEER_KP, STEER_KD (line steering), BASE_PCT10 and MAX_PCT10 (speeds), GAP_* (distances), IR_WHITE_INIT and IR_LINE_INIT (per robot calibration).

## Check on the first run (not tested on hardware yet)
- Leader alone on the oval first, watch for oscillation. Lower STEER_KP if it wiggles.
- Add a follower, check the gap on straights and curves.
- The sim (tools/sim.c, built with parade.c) used a 150 ms servo lag and +/- 6 percent speed mismatch, 4 robots on a 1.5 m by 1 m stadium oval, tape 25 mm. All robots stayed within 14 mm of the tape and the gaps stayed above 6 in.
