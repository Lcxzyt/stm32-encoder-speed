#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"

/**
  * 增量式 PID 控制器
  * 采样周期固定（本工程 100ms），dt 已折进 Ki/Kd。
  * 输出 Output 本身是累计量（直接当 PWM 占空比用），故天然无积分饱和问题，
  * 只需对累计输出做限幅即可。左右轮各用一个实例。
  *
  *   Δu = Kp·(e_k − e_{k-1}) + Ki·e_k + Kd·(e_k − 2·e_{k-1} + e_{k-2})
  *   u  = u_prev + Δu   （再限幅 ±OutputLimit）
  */
typedef struct
{
	float Kp;			//比例系数
	float Ki;			//积分系数（已含采样周期）
	float Kd;			//微分系数（已含采样周期）

	float LastError;	//e(k-1) 上一次误差
	float PrevError;	//e(k-2) 上上次误差
	float Output;		//累计输出 u（即 PWM 占空比，-100~100）

	float OutputLimit;	//输出限幅（绝对值），本工程取 100
} PID_t;

void  PID_Init(PID_t *pid, float kp, float ki, float kd, float outputLimit);
void  PID_SetTunings(PID_t *pid, float kp, float ki, float kd);		//在线整定
void  PID_Reset(PID_t *pid);										//清历史误差与累计输出
float PID_Calc(PID_t *pid, float setPoint, float actual);			//单步计算，返回累计输出

#endif
