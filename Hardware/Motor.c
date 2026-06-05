#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "PID.h"

/* 电机编号 */
#define MOTOR_L  0
#define MOTOR_R  1
#define MOTOR_NUM 2

/* ---------- 速度闭环参数（实测满速≈1375 counts/100ms，据此配置） ---------- */
#define PID_KP_DEFAULT   0.026f		//比例：实测整定值（升得稳、起步不反踢坠）
#define PID_KI_DEFAULT   0.03f		//积分：消稳态误差
#define PID_KD_DEFAULT   0.01f		//微分：少量阻尼（增量式 Kd 对噪声敏感，只能给小）
#define PID_OUT_LIMIT    100.0f		//输出限幅，对应 PWM ±100

/* 编码器方向符号：让「前进」时实测为正，与正目标同号（负反馈）。
 * 实测：前进时 左编码器 -1375 / 右编码器 +1375 → 左轮翻号、右轮不翻 */
#define ENCODER_SIGN_L  (-1)
#define ENCODER_SIGN_R  (+1)

/* 每个电机的缓启动状态（下标 0=左，1=右）*/
static int8_t  Motor_CurrentSpeed[MOTOR_NUM];
static int8_t  Motor_TargetSpeed[MOTOR_NUM];
static uint8_t Motor_SoftStartStep[MOTOR_NUM];
static uint8_t Motor_SoftStartFlag[MOTOR_NUM];

/* 速度闭环状态 */
static PID_t   Motor_PID[MOTOR_NUM];			//左右轮各一个 PID
static int16_t Motor_Target[MOTOR_NUM];			//目标速度（计数/周期）
static int16_t Motor_Meas[MOTOR_NUM];			//方向校正后的实测（供显示）

/**
  * 函    数：底层——按编号设置某个电机的速度
  * 参    数：id    电机编号（MOTOR_L / MOTOR_R）
  * 参    数：Speed 速度，范围：-100~100
  */
static void Motor_SetSpeedRaw(uint8_t id, int8_t Speed)
{
	Motor_CurrentSpeed[id] = Speed;

	if (id == MOTOR_L)									//左电机：方向 PA4/PA5，PWM CH3
	{
		if (Speed >= 0)
		{
			GPIO_SetBits(GPIOA, GPIO_Pin_4);		//PA4=1
			GPIO_ResetBits(GPIOA, GPIO_Pin_5);		//PA5=0，正转
			PWM_SetCompare3(Speed);
		}
		else
		{
			GPIO_ResetBits(GPIOA, GPIO_Pin_4);		//PA4=0
			GPIO_SetBits(GPIOA, GPIO_Pin_5);		//PA5=1，反转
			PWM_SetCompare3(-Speed);
		}
	}
	else												//右电机：方向 PB12/PB13，PWM CH4（已翻转，与左轮镜像对齐）
	{
		if (Speed >= 0)
		{
			GPIO_ResetBits(GPIOB, GPIO_Pin_12);		//PB12=0
			GPIO_SetBits(GPIOB, GPIO_Pin_13);		//PB13=1，正转
			PWM_SetCompare4(Speed);
		}
		else
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_12);		//PB12=1
			GPIO_ResetBits(GPIOB, GPIO_Pin_13);		//PB13=0，反转
			PWM_SetCompare4(-Speed);
		}
	}
}

/**
  * 函    数：直流电机初始化（左右两个电机 + 底层 PWM + 速度闭环）
  */
void Motor_Init(void)
{
	uint8_t i;

	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);	//方向引脚分布在 GPIOA、GPIOB

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;			//左电机方向 PA4/PA5
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13;		//右电机方向 PB12/PB13
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	PWM_Init();														//初始化两路 PWM

	for (i = 0; i < MOTOR_NUM; i++)
	{
		Motor_CurrentSpeed[i] = 0;
		Motor_TargetSpeed[i] = 0;
		Motor_SoftStartStep[i] = 1;
		Motor_SoftStartFlag[i] = 0;
		Motor_SetSpeedRaw(i, 0);									//上电先停车

		Motor_Target[i] = 0;
		Motor_Meas[i] = 0;
		PID_Init(&Motor_PID[i], PID_KP_DEFAULT, PID_KI_DEFAULT, PID_KD_DEFAULT, PID_OUT_LIMIT);
	}
}

/* ========================== 开环接口 ========================== */

void Motor_SetSpeed_L(int8_t Speed)	{ Motor_SetSpeedRaw(MOTOR_L, Speed); }
void Motor_SetSpeed_R(int8_t Speed)	{ Motor_SetSpeedRaw(MOTOR_R, Speed); }

static void Motor_SoftStart(uint8_t id, int8_t TargetSpeed, uint8_t Step)
{
	if (TargetSpeed > 100)  TargetSpeed = 100;
	if (TargetSpeed < -100) TargetSpeed = -100;
	if (Step == 0)          Step = 1;

	Motor_TargetSpeed[id] = TargetSpeed;
	Motor_SoftStartStep[id] = Step;
	Motor_SoftStartFlag[id] = 1;
}

void Motor_SoftStart_L(int8_t TargetSpeed, uint8_t Step)	{ Motor_SoftStart(MOTOR_L, TargetSpeed, Step); }
void Motor_SoftStart_R(int8_t TargetSpeed, uint8_t Step)	{ Motor_SoftStart(MOTOR_R, TargetSpeed, Step); }

void Motor_SoftStart_Update(void)
{
	uint8_t i;
	int16_t NextSpeed;

	for (i = 0; i < MOTOR_NUM; i++)
	{
		if (Motor_SoftStartFlag[i] == 0) continue;

		if (Motor_CurrentSpeed[i] < Motor_TargetSpeed[i])
		{
			NextSpeed = Motor_CurrentSpeed[i] + Motor_SoftStartStep[i];
			if (NextSpeed >= Motor_TargetSpeed[i]) { NextSpeed = Motor_TargetSpeed[i]; Motor_SoftStartFlag[i] = 0; }
			Motor_SetSpeedRaw(i, NextSpeed);
		}
		else if (Motor_CurrentSpeed[i] > Motor_TargetSpeed[i])
		{
			NextSpeed = Motor_CurrentSpeed[i] - Motor_SoftStartStep[i];
			if (NextSpeed <= Motor_TargetSpeed[i]) { NextSpeed = Motor_TargetSpeed[i]; Motor_SoftStartFlag[i] = 0; }
			Motor_SetSpeedRaw(i, NextSpeed);
		}
		else
		{
			Motor_SoftStartFlag[i] = 0;
		}
	}
}

/* ====================== 速度闭环（增量式 PID） ====================== */

/**
  * 函    数：底层——设某轮目标速度（计数/周期）
  * 说    明：目标换向时清 PID，让输出从 0 重新累加，避免反向起步冲击
  */
static void Motor_SetTarget(uint8_t id, int16_t target)
{
	if ((int32_t)target * Motor_Target[id] < 0)		//新旧目标异号 = 真正换向
	{
		PID_Reset(&Motor_PID[id]);
	}
	Motor_Target[id] = target;
}

void Motor_SetTarget_L(int16_t target)	{ Motor_SetTarget(MOTOR_L, target); }
void Motor_SetTarget_R(int16_t target)	{ Motor_SetTarget(MOTOR_R, target); }

/**
  * 函    数：停车——清目标、清 PID、PWM 归零
  */
void Motor_Control_Stop(void)
{
	uint8_t i;
	for (i = 0; i < MOTOR_NUM; i++)
	{
		Motor_Target[i] = 0;
		PID_Reset(&Motor_PID[i]);
		Motor_SetSpeedRaw(i, 0);
	}
}

/**
  * 函    数：速度闭环步进（须在固定采样周期——100ms 测速中断里调用一次）
  * 参    数：measL/measR  左右编码器本周期增量（原始带符号值）
  * 说    明：目标为 0 的轮子直接停 PWM 并清 PID，避免停车抖动
  */
void Motor_Control_Update(int16_t measL, int16_t measR)
{
	uint8_t i;

	Motor_Meas[MOTOR_L] = (int16_t)(ENCODER_SIGN_L * measL);		//方向校正：让前进为正
	Motor_Meas[MOTOR_R] = (int16_t)(ENCODER_SIGN_R * measR);

	for (i = 0; i < MOTOR_NUM; i++)
	{
		float out;
		int16_t pwm;

		if (Motor_Target[i] == 0)
		{
			PID_Reset(&Motor_PID[i]);
			Motor_SetSpeedRaw(i, 0);
			continue;
		}

		out = PID_Calc(&Motor_PID[i], (float)Motor_Target[i], (float)Motor_Meas[i]);
		pwm = (int16_t)(out >= 0 ? out + 0.5f : out - 0.5f);	//四舍五入到整数 PWM
		if (pwm >  100) pwm =  100;
		if (pwm < -100) pwm = -100;
		Motor_SetSpeedRaw(i, (int8_t)pwm);
	}
}

void Motor_PID_SetTunings(float kp, float ki, float kd)
{
	PID_SetTunings(&Motor_PID[MOTOR_L], kp, ki, kd);
	PID_SetTunings(&Motor_PID[MOTOR_R], kp, ki, kd);
}

void Motor_PID_GetTunings(float *kp, float *ki, float *kd)
{
	if (kp) *kp = Motor_PID[MOTOR_L].Kp;
	if (ki) *ki = Motor_PID[MOTOR_L].Ki;
	if (kd) *kd = Motor_PID[MOTOR_L].Kd;
}

int16_t Motor_GetTarget_L(void)	{ return Motor_Target[MOTOR_L]; }
int16_t Motor_GetTarget_R(void)	{ return Motor_Target[MOTOR_R]; }
int16_t Motor_GetActual_L(void)	{ return Motor_Meas[MOTOR_L]; }
int16_t Motor_GetActual_R(void)	{ return Motor_Meas[MOTOR_R]; }
