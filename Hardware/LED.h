#ifndef __LED_H
#define __LED_H

#include "stm32f10x.h"

void LED_Init(void);
void LED_ON(void);
void LED_OFF(void);
void LED_SetState(uint8_t On);		//非0=亮，0=灭
void LED_Turn(void);

#endif
