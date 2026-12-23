#ifndef __DELAY_H
#define __DELAY_H

#include <stdint.h>

#define SYSTEM_TICK_HZ  20000U

void System_Tick_Init(void);
void System_Tick_Update(void);
uint32_t GetTick(void);
void Delay_ms(uint32_t ms);

#endif
