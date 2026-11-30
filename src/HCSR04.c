/****************************************************************
* HCSR04.c  V2 (Robot Parade)
* Original Author: Rick Martin (F26Demo11_Ultrasonic_v3), changed by T. LUM
* Same pins as the demo: TRIG = PE3, ECHO = PG1, TIM7 free running at 1 MHz.
* The wait for the echo is now a small state machine, so the robot keeps steering
* while a ping is in flight. Call HCSR04_Service() on every pass of the main loop.
****************************************************************/
#include "HCSR04.h"
#include "stm32f4xx.h"

#define ECHO_PIN        1               // PG1
#define TRIG_PIN        3               // PE3
#define TIM7_INPUT_HZ   90000000UL
#define TIM7_TICK_HZ    1000000UL
#define PING_MS         50              // time between pings
#define RISE_TIMEOUT_US 20000           // echo should rise soon after the trigger
#define PULSE_MAX_US    12000           // longer than this is no object, about 2 m
#define MIN_MM          20

static uint8_t state = 0;               // 0 idle, 1 waiting for echo high, 2 waiting for echo low
static uint32_t lastPingMs = 0;
static uint16_t t0 = 0;                 // time of the trigger, then the echo rising edge

static void Delay_Us(uint32_t us) {
    uint16_t start = (uint16_t)TIM7->CNT;
    while ((uint16_t)(TIM7->CNT - start) < us) {
    }
}

void HCSR04_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOGEN;
    GPIOE->MODER &= ~(0x3U << (TRIG_PIN * 2));
    GPIOE->MODER |=  (0x1U << (TRIG_PIN * 2));      // TRIG output
    GPIOG->MODER &= ~(0x3U << (ECHO_PIN * 2));      // ECHO input
    RCC->APB1ENR |= RCC_APB1ENR_TIM7EN;
    TIM7->PSC = (uint16_t)((TIM7_INPUT_HZ / TIM7_TICK_HZ) - 1U);
    TIM7->ARR = 0xFFFF;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->CR1 = TIM_CR1_CEN;
}

void HCSR04_Reset(void) {
    state = 0;
}

int32_t HCSR04_Service(uint32_t nowMs) {
    uint8_t echo = (GPIOG->IDR & (1U << ECHO_PIN)) ? 1 : 0;
    uint16_t now = (uint16_t)TIM7->CNT;
    if (state == 0) {
        if ((nowMs - lastPingMs) >= PING_MS && !echo) {
            lastPingMs = nowMs;
            GPIOE->BSRR = (1U << TRIG_PIN);
            Delay_Us(12);
            GPIOE->BSRR = (1U << (TRIG_PIN + 16));
            t0 = (uint16_t)TIM7->CNT;
            state = 1;
        }
    } else if (state == 1) {
        if (echo) {
            t0 = now;
            state = 2;
        } else if ((uint16_t)(now - t0) > RISE_TIMEOUT_US) {
            state = 0;
            return -1;
        }
    } else {
        if (!echo) {
            uint32_t pulse = (uint16_t)(now - t0);
            int32_t mm = (int32_t)((pulse * 343UL) / 2000UL);   // out and back, 343 m/s
            state = 0;
            return (pulse <= PULSE_MAX_US && mm >= MIN_MM) ? mm : -1;
        } else if ((uint16_t)(now - t0) > PULSE_MAX_US) {
            state = 0;
            return -1;
        }
    }
    return 0;
}
