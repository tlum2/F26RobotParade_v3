#ifndef HCSR04_H
#define HCSR04_H
#include <stdint.h>

void HCSR04_Init(void);
void HCSR04_Reset(void);                    // call after anything that blocks, such as the OLED
int32_t HCSR04_Service(uint32_t nowMs);     // call every main loop pass
// Returns the distance in mm when a ping finishes with an echo, -1 when it finishes with no echo, 0 while busy.
#endif
