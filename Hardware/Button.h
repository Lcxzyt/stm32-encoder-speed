#ifndef __BUTTON_H
#define __BUTTON_H

#include "stm32f10x.h"

void Button_Init(void);
uint8_t Button_Scan(void);		//在固定周期中调用，按下瞬间返回 1

#endif
