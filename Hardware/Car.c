#include "Car.h"
#include "Motor.h"

/* 速度档位参数 —— 单位为「编码器计数/采样周期(100ms)」，实测满速≈1375。
 * 上限留余量（别贴满速，否则上坡/电量低时追不上）；可按需调整。 */
#define CAR_SPEED_MIN   100		//最低目标速度
#define CAR_SPEED_MAX   1200	//最高目标速度（≤ 满速实测，留余量）
#define CAR_SPEED_STEP  100		//每次加减速的步进

static int16_t Car_Speed = 900;	//当前直行目标速度（实测整定，≈65% 满速，转弯内侧用其一半）

/**
  * 函    数：小车初始化（底层即双电机）
  */
void Car_Init(void)
{
	Motor_Init();
}

/**
  * 函    数：获取当前速度档位（用于显示，0~1200 用 int16 返回）
  */
int16_t Car_GetSpeed(void)
{
	return Car_Speed;
}

/**
  * 函    数：加速一档（不改变方向，需由上层重新执行当前动作才生效）
  */
void Car_SpeedUp(void)
{
	Car_Speed += CAR_SPEED_STEP;
	if (Car_Speed > CAR_SPEED_MAX) Car_Speed = CAR_SPEED_MAX;
}

/**
  * 函    数：减速一档
  */
void Car_SpeedDown(void)
{
	Car_Speed -= CAR_SPEED_STEP;
	if (Car_Speed < CAR_SPEED_MIN) Car_Speed = CAR_SPEED_MIN;
}

/**
  * 函    数：直接设定目标速度档（蓝牙 't' 指令调参用），自动限幅
  */
void Car_SetSpeed(int16_t speed)
{
	if (speed > CAR_SPEED_MAX) speed = CAR_SPEED_MAX;
	if (speed < CAR_SPEED_MIN) speed = CAR_SPEED_MIN;
	Car_Speed = speed;
}

/**
  * 函    数：停车（清目标 + 清 PID + PWM 归零）
  */
void Car_Stop(void)
{
	Motor_Control_Stop();
}

/**
  * 函    数：前进（设左右轮目标速度，由 100ms 中断里的 PID 闭环跟踪）
  */
void Go_Ahead(void)
{
	Motor_SetTarget_L(Car_Speed);
	Motor_SetTarget_R(Car_Speed);
}

/**
  * 函    数：后退
  */
void Go_Back(void)
{
	Motor_SetTarget_L(-Car_Speed);
	Motor_SetTarget_R(-Car_Speed);
}

/**
  * 函    数：左转弯（左轮半速、右轮全速，画弧线左拐）
  */
void Turn_Left(void)
{
	Motor_SetTarget_L(Car_Speed / 2);
	Motor_SetTarget_R(Car_Speed);
}

/**
  * 函    数：右转弯（右轮半速、左轮全速）
  */
void Turn_Right(void)
{
	Motor_SetTarget_L(Car_Speed);
	Motor_SetTarget_R(Car_Speed / 2);
}

/**
  * 函    数：原地左转（左轮倒、右轮进，绕中心逆时针）
  */
void Self_Left(void)
{
	Motor_SetTarget_L(-Car_Speed);
	Motor_SetTarget_R(Car_Speed);
}

/**
  * 函    数：原地右转（左轮进、右轮倒）
  */
void Self_Right(void)
{
	Motor_SetTarget_L(Car_Speed);
	Motor_SetTarget_R(-Car_Speed);
}
