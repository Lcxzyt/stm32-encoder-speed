#ifndef __CAR_H
#define __CAR_H

#include "stm32f10x.h"

void Car_Init(void);
void Car_Stop(void);
void Go_Ahead(void);
void Go_Back(void);
void Turn_Left(void);
void Turn_Right(void);
void Self_Left(void);
void Self_Right(void);

void Car_SpeedUp(void);				//加速一档
void Car_SpeedDown(void);			//减速一档
void Car_SetSpeed(int16_t speed);	//直接设定目标速度档（蓝牙调参）
int16_t Car_GetSpeed(void);			//获取当前设定目标速度（counts/100ms）

#endif
