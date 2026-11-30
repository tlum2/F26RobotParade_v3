/****************************************************************
* Author: T. LUM and R. MARTIN
* CPEG222 Robot Parade, 11/30/26
* NucleoF446ZE CMSIS STM32F4xx example F26RobotParade_v3
* Line follower with no IMU for a parade of robots. Every robot runs this same code.
* SW1 on = LEAD, SW1 off = FOLLOWER. Press UP on every robot to arm it, then press UP
* on the lead robot again to start. The lead follows the line at 30 percent. A follower
* waits until the robot ahead is more than 10 in away, then follows the line and holds
* 6 to 10 in behind it using the HC-SR04 (TRIG PE3, ECHO PG1). IR1 = far right ... IR5 = far left.
* LEDs while running: IR sensors. Flashing all LEDs = follower lost the ultrasonic echo
* (it keeps following the line at 30 percent). Alternating LEDs = lost the line, stopped.
* While armed a follower shows the gap on the LED bar, one LED per 2 in.
* UP while running stops the robot, then UP again goes back to setup.
*
* Revision History:
* V1  11/30/26  Initial version. Built from the V30 line follower (no IMU), HCSR04 demo code and V43 OLED code.
* V2  11/30/26  Leader switch moved from SW4 to SW1. Rebuilt as a new folder.
* V3  11/30/26  Followers lost the line in curves. Curve slow down (all robots), no catch-up speed in a curve, catch-up speed (40 percent) only on straights.
****************************************************************/
#include "stm32f4xx.h"
#include "SysClock180MHz.h"
#include "OLED.h"
#include "HCSR04.h"
#include "config.h"
#include "parade.h"
#include <stdint.h>

#define SERVO_PORT      GPIOD
#define SERVO_L_PIN     12              // left servo, TIM4_CH1
#define SERVO_R_PIN     14              // right servo, TIM4_CH3
#define PWM_CLOCK       90000000UL
#define PWM_PERIOD_US   20000           // 50 Hz
#define STOP_US         1500
#define SPEED_MAX_US    220             // max us from the stop pulse
#define LEFT_DIR        1               // 1 = forward above the stop pulse
#define RIGHT_DIR       -1              // mirrored servo
#define FB_PORT         GPIOE
#define FB_L_PIN        13              // left feedback
#define FB_R_PIN        9               // right feedback
#define CAPTURE_CLOCK   180000000UL
#define DUTY_MIN        29              // tenths of a percent, 0 degrees
#define DUTY_MAX        971             // tenths of a percent, 360 degrees
#define IR_COUNT        5
#define UP_BUTTON_PIN   7               // PF7, 0 = pressed
#define SW_PORT         GPIOC           // SW1 to SW4 = PC8 to PC11, pull down, 1 = on
#define SW_SHIFT        8
#define DEADBAND_US     20              // us from 1500 before the servo moves
#define SPEED_WIN_MS    200             // speed loop window
#define KI              3               // centi-us per 0.1 RPM of error, every window
#define I_MAX_US        60              // +/- us
#define MIN_RPM10       50              // below this the wheel stops

enum { S_SETUP, S_ARMED, S_RUN, S_STOPPED, S_LOST };

volatile int32_t angleL = 0, angleR = 0;  // tenths of a degree, 0 to 3599
volatile uint32_t countL = 0, countR = 0; // good feedback cycles
volatile int32_t odoL = 0, odoR = 0;    // tenths of a degree, no wrap
volatile uint32_t msTicks = 0;          // ms since start
volatile uint16_t irValues[IR_COUNT];   // DMA fills these, IR1 to IR5

// LEDs D1, D3, D4+D5, D6, D8
static const uint8_t ledBits[IR_COUNT] = {0x01, 0x04, 0x18, 0x20, 0x80};

void PWM_Output_Init(void);
void Capture_Input_Init(void);
void IR_ADC_Init(void);
void IR_DMA_Init(void);
void Button_LED_Init(void);
void Set_Wheels(int32_t speedL, int32_t speedR);
int32_t Wheel_Pulse(int32_t target10, int32_t integ);
static void Show_Text(const char *l0, const char *l1, const char *l2, const char *l3);
static uint8_t Up_Pressed(void);
static uint8_t Is_Lead(void);

void TIM1_CC_IRQHandler(void) {
    static uint16_t prevRiseL = 0, prevRiseR = 0;  // rising edge of the last cycle
    if (TIM1->SR & TIM_SR_CC4IF) {
        uint16_t rise = TIM1->CCR3;
        uint16_t fall = TIM1->CCR4;
        uint16_t high = fall - rise;
        uint16_t cycle = rise - prevRiseL;
        prevRiseL = rise;
        if (cycle > 1000 && cycle < 1200 && high < cycle) {  // skip a bad cycle, nominal 1099 us
            int32_t duty = ((int32_t)high * 1000) / cycle;  // tenths of a percent
            angleL = ((duty - DUTY_MIN) * 3600) / (DUTY_MAX - DUTY_MIN);
            countL++;
        }
    }
    if (TIM1->SR & TIM_SR_CC2IF) {
        uint16_t rise = TIM1->CCR1;
        uint16_t fall = TIM1->CCR2;
        uint16_t high = fall - rise;
        uint16_t cycle = rise - prevRiseR;
        prevRiseR = rise;
        if (cycle > 1000 && cycle < 1200 && high < cycle) {
            int32_t duty = ((int32_t)high * 1000) / cycle;
            angleR = ((duty - DUTY_MIN) * 3600) / (DUTY_MAX - DUTY_MIN);
            countR++;
        }
    }
}

void SysTick_Handler(void) {
    static int32_t odoLastL = 0, odoLastR = 0;  // angles at the last tick
    static uint8_t odoStarted = 0;
    int32_t step;
    msTicks++;
    if (!odoStarted) {
        if (countL > 0 && countR > 0) {  // start counting when both feedbacks run
            odoStarted = 1;
            odoLastL = angleL;
            odoLastR = angleR;
        }
    } else {                            // add up wheel turn, wrapping at 360 degrees
        step = angleL - odoLastL;
        odoLastL = angleL;
        if (step > 1800) {
            step -= 3600;
        } else if (step < -1800) {
            step += 3600;
        }
        odoL += step;
        step = angleR - odoLastR;
        odoLastR = angleR;
        if (step > 1800) {
            step -= 3600;
        } else if (step < -1800) {
            step += 3600;
        }
        odoR += step;
    }
}

int main(void) {
    uint8_t state = S_SETUP;
    uint8_t lead = 0, shownLead = 2;
    line_t line;
    int32_t error = 0, lastError = 0, dError, corr;
    int32_t baseNow = 0, baseWant;      // 0.1 RPM
    int32_t targetL = 0, targetR = 0;
    int32_t integL = 0, integR = 0;     // 0.01 us, kept between runs
    int32_t sumTL = 0, sumTR = 0, sumCnt = 0;
    int32_t measL, measR, avgTL, avgTR, d;
    int32_t lastOdoL = 0, lastOdoR = 0;
    uint32_t lastCtlMs = 0, lastSpdMs = 0, lineSeenMs = 0;
    uint32_t ledMask;
    int32_t ping, dist = 0;
    int32_t hist[3] = {0, 0, 0};
    uint8_t nHist = 0, missCount = 0, sensorLost = 0;
    uint8_t go = 0;
    uint8_t isLead = 0;
    SystemClock_Config();
    SystemCoreClockUpdate();
    Button_LED_Init();                  // PF7, 0 = pressed, switches, LEDs
    IR_ADC_Init();
    IR_DMA_Init();
    PWM_Output_Init();
    Capture_Input_Init();
    HCSR04_Init();
    SysTick_Config(SystemCoreClock / 1000);  // 1 ms tick
    ADC3->CR2 |= ADC_CR2_SWSTART;
    OLED_Init();
    Set_Wheels(0, 0);

    while (1) {
        // ---- ultrasonic, every pass ----
        ping = HCSR04_Service(msTicks);
        if (ping > 0) {
            if (nHist == 0) {
                hist[0] = hist[1] = hist[2] = ping;
            } else {
                hist[2] = hist[1];
                hist[1] = hist[0];
                hist[0] = ping;
            }
            if (nHist < 3) {
                nHist++;
            }
            dist = Median3(hist[0], hist[1], hist[2]);
            missCount = 0;
            sensorLost = 0;
        } else if (ping < 0) {
            if (missCount < 250) {
                missCount++;
            }
            if (missCount >= ECHO_MISS_LOST) {
                sensorLost = 1;
            }
        }
        Line_Read((const uint16_t *)irValues, &line);

        if (state == S_SETUP) {
            GPIOD->BSRR = (0xFFU << 16);
            lead = Is_Lead();
            if (lead != shownLead) {
                shownLead = lead;
                Show_Text("Robot Parade V3", lead ? "Role: LEAD" : "Role: FOLLOWER",
                          "SW1 on = LEAD", "UP = arm this robot");
                HCSR04_Reset();
            }
            if (Up_Pressed()) {
                state = S_ARMED;
                isLead = lead;
                nHist = 0;
                dist = 0;
                missCount = 0;
                sensorLost = 0;
                go = 0;
                if (lead) {
                    Show_Text("LEAD ARMED", "Press UP again", "to start the parade", "");
                } else {
                    Show_Text("FOLLOWER ARMED", "Waits until the robot", "ahead is over 10 in", "away, then goes");
                }
                HCSR04_Reset();
            }
        } else if (state == S_ARMED) {
            if (isLead) {
                GPIOD->BSRR = (0xFFU << 16) | ((msTicks / 500) & 1 ? 0x81U : 0x18U);  // slow blink
                if (Up_Pressed()) {
                    go = 1;
                }
            } else {
                // gap bar graph: one LED per 50 mm, off when there is no echo
                ledMask = 0;
                if (nHist > 0 && !sensorLost) {
                    int32_t n = dist / 50;
                    if (n > 8) {
                        n = 8;
                    }
                    ledMask = (n >= 8) ? 0xFFU : ((1U << n) - 1U);
                }
                GPIOD->BSRR = (0xFFU << 16) | ledMask;
                if (nHist >= 3 && !sensorLost && dist >= GO_MM && dist <= GO_MAX_MM) {
                    go = 1;
                }
            }
            if (go) {
                state = S_RUN;
                baseNow = 0;
                lastError = 0;
                error = 0;
                sumTL = sumTR = sumCnt = 0;
                lastCtlMs = msTicks;
                lastSpdMs = msTicks;
                lastOdoL = odoL;
                lastOdoR = odoR;
                lineSeenMs = msTicks;
            }
        } else if (state == S_RUN) {
            if (Up_Pressed()) {
                Set_Wheels(0, 0);
                state = S_STOPPED;
                Show_Text("STOPPED", "UP pressed", "UP = back to setup", "");
                HCSR04_Reset();
                continue;
            }
            if (line.seen) {
                lineSeenMs = msTicks;
            } else if ((msTicks - lineSeenMs) > LINE_LOST_MS) {
                Set_Wheels(0, 0);
                state = S_LOST;
                Show_Text("STOPPED", "Lost the line", "UP = back to setup", "");
                HCSR04_Reset();
                continue;
            }
            if ((msTicks - lastCtlMs) >= STEER_MS) {
                lastCtlMs += STEER_MS;
                if (line.seen) {
                    error = line.pos;
                }                       // line lost for a moment: keep steering toward the last error
                dError = error - lastError;
                lastError = error;
                corr = Steer(error, dError);
                if (isLead) {
                    baseWant = Pct10_To_Rpm10(BASE_PCT10);
                } else if (sensorLost) {
                    baseWant = Pct10_To_Rpm10(BASE_PCT10);  // lost the robot ahead, keep following the line
                } else {
                    baseWant = Pct10_To_Rpm10(Gap_Speed(dist));
                }
                baseWant = Curve_Limit(baseWant, error, line.mask, !isLead);
                baseNow = Slew(baseNow, baseWant);
                if (baseNow < MIN_RPM10) {
                    targetL = 0;
                    targetR = 0;
                } else {
                    targetL = baseNow + corr;
                    targetR = baseNow - corr;
                    if (targetL < 0) {
                        targetL = 0;
                    }
                    if (targetR < 0) {
                        targetR = 0;
                    }
                }
                sumTL += targetL;
                sumTR += targetR;
                sumCnt++;
                Set_Wheels(Wheel_Pulse(targetL, integL), Wheel_Pulse(targetR, integR));
            }
            if ((msTicks - lastSpdMs) >= SPEED_WIN_MS) {   // speed loop trims each wheel
                lastSpdMs += SPEED_WIN_MS;
                d = odoL - lastOdoL;
                lastOdoL = odoL;
                if (d < 0) {
                    d = -d;
                }
                measL = (d * 5) / 6;    // 12 tenths of a degree in 200 ms = 1 RPM
                d = odoR - lastOdoR;
                lastOdoR = odoR;
                if (d < 0) {
                    d = -d;
                }
                measR = (d * 5) / 6;
                if (sumCnt > 0) {
                    avgTL = sumTL / sumCnt;
                    avgTR = sumTR / sumCnt;
                    if (avgTL > MIN_RPM10) {
                        integL += KI * (avgTL - measL);
                        if (integL > I_MAX_US * 100) {
                            integL = I_MAX_US * 100;
                        } else if (integL < -I_MAX_US * 100) {
                            integL = -I_MAX_US * 100;
                        }
                    }
                    if (avgTR > MIN_RPM10) {
                        integR += KI * (avgTR - measR);
                        if (integR > I_MAX_US * 100) {
                            integR = I_MAX_US * 100;
                        } else if (integR < -I_MAX_US * 100) {
                            integR = -I_MAX_US * 100;
                        }
                    }
                }
                sumTL = sumTR = sumCnt = 0;
            }
            // LEDs: IR sensors, or flash when a follower lost the ultrasonic echo
            ledMask = 0;
            for (int i = 0; i < IR_COUNT; i++) {
                if (line.mask & (1U << i)) {
                    ledMask |= ledBits[i];
                }
            }
            if (!isLead && sensorLost) {
                ledMask = ((msTicks / 125) & 1) ? 0xFFU : 0x00U;
            }
            GPIOD->BSRR = (0xFFU << 16) | ledMask;
        } else {                        // S_STOPPED or S_LOST
            if (state == S_LOST) {
                GPIOD->BSRR = (0xFFU << 16) | (((msTicks / 125) & 1) ? 0xAAU : 0x55U);
            } else {
                GPIOD->BSRR = (0xFFU << 16);
            }
            if (Up_Pressed()) {
                state = S_SETUP;
                shownLead = 2;          // redraw the setup screen
            }
        }
    }
    return 0;                           // never reached
}

static uint8_t Is_Lead(void) {
    return (SW_PORT->IDR & (1U << (SW_SHIFT + 0))) ? 1 : 0;   // SW1
}

static uint8_t Up_Pressed(void) {
    // one true per press, 40 ms debounce
    static uint8_t last = 0;
    static uint32_t changeMs = 0;
    uint8_t now = (GPIOF->IDR & (1U << UP_BUTTON_PIN)) ? 0 : 1;
    if (now != last && (msTicks - changeMs) > 40) {
        changeMs = msTicks;
        last = now;
        return now;
    }
    return 0;
}

int32_t Wheel_Pulse(int32_t target10, int32_t integ) {
    // Feed forward plus integral, 0 = stop pulse, stays outside the dead band
    int32_t us;
    if (target10 <= 0) {
        return 0;
    }
    us = DEADBAND_US + (target10 * (SPEED_MAX_US - DEADBAND_US)) / (FULL_RPM * 10) + integ / 100;
    if (us < DEADBAND_US + 1) {
        us = DEADBAND_US + 1;
    } else if (us > SPEED_MAX_US) {
        us = SPEED_MAX_US;
    }
    return us;
}

void Set_Wheels(int32_t speedL, int32_t speedR) {
    // us from the stop pulse, positive = forward
    TIM4->CCR1 = STOP_US + LEFT_DIR * speedL;
    TIM4->CCR3 = STOP_US + RIGHT_DIR * speedR;
}

static void Show_Text(const char *l0, const char *l1, const char *l2, const char *l3) {
    OLED_Clear();
    OLED_Print(0, 0, l0);
    OLED_Print(2, 0, l1);
    OLED_Print(3, 0, l2);
    OLED_Print(4, 0, l3);
}

void Button_LED_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOCEN;
    GPIOF->MODER &= ~(0x3U << (UP_BUTTON_PIN * 2));     // PF7 input
    GPIOD->MODER &= ~0x0000FFFFU;                       // PD0 to PD7 outputs (LEDs D1 to D8)
    GPIOD->MODER |=  0x00005555U;
    SW_PORT->MODER &= ~(0xFFU << (SW_SHIFT * 2));       // inputs
    SW_PORT->PUPDR &= ~(0xFFU << (SW_SHIFT * 2));
    SW_PORT->PUPDR |=  (0xAAU << (SW_SHIFT * 2));       // pull down
}

void PWM_Output_Init(void) {
    // 1. Enable GPIOD and TIM4 clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    // 2. Set PD12 and PD14 to alternate function mode (MODER = 10b)
    SERVO_PORT->MODER &= ~((0x3 << (SERVO_R_PIN * 2)) | (0x3 << (SERVO_L_PIN * 2)));
    SERVO_PORT->MODER |=  ((0x2 << (SERVO_R_PIN * 2)) | (0x2 << (SERVO_L_PIN * 2)));
    // 3. Pick AF2 (TIM4) for both pins. Pins 8-15 use AFR[1], so subtract 8
    SERVO_PORT->AFR[1] &= ~((0xF << ((SERVO_R_PIN - 8) * 4)) | (0xF << ((SERVO_L_PIN - 8) * 4)));
    SERVO_PORT->AFR[1] |=  ((0x2 << ((SERVO_R_PIN - 8) * 4)) | (0x2 << ((SERVO_L_PIN - 8) * 4)));
    // 4. Set up TIM4 for PWM output on CH1 (PD12, left) and CH3 (PD14, right)
    TIM4->CR1 &= ~TIM_CR1_CEN;          // off while setting up
    TIM4->PSC = (PWM_CLOCK / 1000000UL) - 1;  // 1 us tick
    TIM4->ARR = PWM_PERIOD_US - 1;      // 20 ms
    TIM4->CCR1 = STOP_US;
    TIM4->CCR3 = STOP_US;
    TIM4->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_OC1M);
    TIM4->CCMR1 |= (6 << TIM_CCMR1_OC1M_Pos);  // PWM mode 1
    TIM4->CCMR1 |= TIM_CCMR1_OC1PE;     // new CCR1 at the next period
    TIM4->CCMR2 &= ~(TIM_CCMR2_CC3S | TIM_CCMR2_OC3M);
    TIM4->CCMR2 |= (6 << TIM_CCMR2_OC3M_Pos);  // PWM mode 1
    TIM4->CCMR2 |= TIM_CCMR2_OC3PE;     // new CCR3 at the next period
    TIM4->CCER |= TIM_CCER_CC1E | TIM_CCER_CC3E;
    TIM4->CR1 |= TIM_CR1_ARPE;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 |= TIM_CR1_CEN;
}

void Capture_Input_Init(void) {
    // 1. Enable GPIOE and TIM1 clocks (TIM1 is on APB2)
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    // 2. Set PE9 and PE13 to alternate function mode (MODER = 10b)
    FB_PORT->MODER &= ~((0x3 << (FB_L_PIN * 2)) | (0x3 << (FB_R_PIN * 2)));
    FB_PORT->MODER |=  ((0x2 << (FB_L_PIN * 2)) | (0x2 << (FB_R_PIN * 2)));
    // 3. Pick AF1 (TIM1) for both pins. Pins 8-15 use AFR[1], so subtract 8
    FB_PORT->AFR[1] &= ~((0xF << ((FB_L_PIN - 8) * 4)) | (0xF << ((FB_R_PIN - 8) * 4)));
    FB_PORT->AFR[1] |=  ((0x1 << ((FB_L_PIN - 8) * 4)) | (0x1 << ((FB_R_PIN - 8) * 4)));
    // 4. Free running timer, 180 MHz / 180 = 1 MHz, so 1 us per tick
    TIM1->PSC = (CAPTURE_CLOCK / 1000000UL) - 1;
    TIM1->ARR = 0xFFFF;                 // 16-bit, wraps
    // 5. Right servo on PE9 (TI1): CH1 captures the rising edge, CH2 captures the falling edge
    TIM1->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_CC2S);
    TIM1->CCMR1 |= TIM_CCMR1_CC1S_0;
    TIM1->CCMR1 |= TIM_CCMR1_CC2S_1;
    TIM1->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC1NP | TIM_CCER_CC2P | TIM_CCER_CC2NP);
    TIM1->CCER |= TIM_CCER_CC2P;        // CH1 rising, CH2 falling
    // 6. Left servo on PE13 (TI3): CH3 captures the rising edge, CH4 captures the falling edge
    TIM1->CCMR2 &= ~(TIM_CCMR2_CC3S | TIM_CCMR2_CC4S);
    TIM1->CCMR2 |= TIM_CCMR2_CC3S_0;
    TIM1->CCMR2 |= TIM_CCMR2_CC4S_1;
    TIM1->CCER &= ~(TIM_CCER_CC3P | TIM_CCER_CC3NP | TIM_CCER_CC4P | TIM_CCER_CC4NP);
    TIM1->CCER |= TIM_CCER_CC4P;        // CH3 rising, CH4 falling
    // 7. Turn on the four capture channels
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    // 8. Interrupt on the falling edge captures, once per feedback cycle for each servo
    TIM1->DIER |= TIM_DIER_CC2IE | TIM_DIER_CC4IE;
    NVIC_SetPriority(TIM1_CC_IRQn, 1);  // Set priority for TIM1 capture/compare
    NVIC_EnableIRQ(TIM1_CC_IRQn);
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    TIM1->CR1 |= TIM_CR1_CEN;
}

void IR_ADC_Init(void) {
    // 1. Enable GPIOA, GPIOC, GPIOF and ADC3 clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOFEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC3EN;
    // 2. Set the five IR pins to analog mode (MODER = 11b)
    GPIOA->MODER &= ~(0x3 << (3 * 2));  // IR1
    GPIOA->MODER |=  (0x3 << (3 * 2));
    GPIOC->MODER &= ~((0x3 << (0 * 2)) | (0x3 << (3 * 2)));  // IR2, IR3
    GPIOC->MODER |=  ((0x3 << (0 * 2)) | (0x3 << (3 * 2)));
    GPIOF->MODER &= ~((0x3 << (3 * 2)) | (0x3 << (5 * 2)));  // IR4, IR5
    GPIOF->MODER |=  ((0x3 << (3 * 2)) | (0x3 << (5 * 2)));
    // 3. ADC clock has to be 36 MHz or less. APB2 is 90 MHz, so divide by 4 to get 22.5 MHz
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;  // PCLK2 / 4 = 22.5 MHz
    // 4. Longest sample time (480 cycles = 111b) on every IR channel
    ADC3->SMPR2 |= (0x7 << (3 * 3)) | (0x7 << (9 * 3));  // channels 3 and 9
    ADC3->SMPR1 |= (0x7 << (0 * 3)) | (0x7 << (3 * 3)) | (0x7 << (5 * 3));  // channels 10, 13 and 15
    // 5. Sequence of 5 conversions: IR1 = ch3, IR2 = ch10, IR3 = ch13, IR4 = ch9, IR5 = ch15
    ADC3->SQR1 = (IR_COUNT - 1) << ADC_SQR1_L_Pos;  // 5 conversions
    ADC3->SQR3 = (3 << 0) | (10 << 5) | (13 << 10) | (9 << 15) | (15 << 20);
    // 6. Scan mode runs the whole sequence, then continuous mode starts it over again
    ADC3->CR1 = ADC_CR1_SCAN;
    // 7. DMA on, DDS keeps the DMA requests coming after every conversion, ADC on
    ADC3->CR2 = ADC_CR2_CONT | ADC_CR2_DMA | ADC_CR2_DDS | ADC_CR2_ADON;
}

void IR_DMA_Init(void) {
    // 1. Enable the DMA2 clock (ADC3 requests are on DMA2 Stream 0 Channel 2)
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    // 2. Turn the stream off and wait until it is really off before changing it
    DMA2_Stream0->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream0->CR & DMA_SxCR_EN);
    // 3. Clear any old Stream 0 flags
    DMA2->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
    // 4. Peripheral address, memory address and how many values to move
    DMA2_Stream0->PAR = (uint32_t)&ADC3->DR;  // read from the ADC3 data register
    DMA2_Stream0->M0AR = (uint32_t)irValues;  // write into irValues[]
    DMA2_Stream0->NDTR = IR_COUNT;      // 5 values, then start over
    // 5. Channel 2, 16-bit both sides, step through memory, circular. DIR = 00 is peripheral to memory
    DMA2_Stream0->CR = (2 << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 |
                       DMA_SxCR_MINC | DMA_SxCR_CIRC;
    // 6. Turn the stream on
    DMA2_Stream0->CR |= DMA_SxCR_EN;
}

