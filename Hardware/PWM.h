#ifndef __PWM_H
#define __PWM_H

void PWM_Init(void);
void PWM_SetCompare3(uint16_t Compare);		//左电机 PA2
void PWM_SetCompare4(uint16_t Compare);		//右电机 PA3

#endif
