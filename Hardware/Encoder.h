#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

void Encoder_Init(void);
int16_t Encoder_Get_L(void);		//左编码器 TIM3
int16_t Encoder_Get_R(void);		//右编码器 TIM4

#endif
