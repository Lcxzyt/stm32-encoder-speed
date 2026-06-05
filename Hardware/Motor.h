#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

/* ---------- 开环底层（保留） ---------- */
void Motor_Init(void);
void Motor_SetSpeed_L(int8_t Speed);				//左电机 -100~100（直接给 PWM 占空比，开环）
void Motor_SetSpeed_R(int8_t Speed);				//右电机 -100~100
void Motor_SoftStart_L(int8_t TargetSpeed, uint8_t Step);
void Motor_SoftStart_R(int8_t TargetSpeed, uint8_t Step);
void Motor_SoftStart_Update(void);

/* ---------- 速度闭环（编码器 + 增量式 PID） ---------- */
/* 目标 / 实测均以「编码器计数 / 采样周期(100ms)」为单位，实测满速约 1375 */
void   Motor_SetTarget_L(int16_t target);			//设左轮目标速度
void   Motor_SetTarget_R(int16_t target);			//设右轮目标速度
void   Motor_Control_Stop(void);					//停车：清目标、清 PID、PWM 归零
void   Motor_Control_Update(int16_t measL, int16_t measR);	//PID 步进，须在 100ms 中断里调用

void   Motor_PID_SetTunings(float kp, float ki, float kd);	//在线整定（左右同参数）
void   Motor_PID_GetTunings(float *kp, float *ki, float *kd);

int16_t Motor_GetTarget_L(void);					//以下供 OLED/串口观测
int16_t Motor_GetTarget_R(void);
int16_t Motor_GetActual_L(void);					//方向校正后的实测速度（与目标同号）
int16_t Motor_GetActual_R(void);

#endif
