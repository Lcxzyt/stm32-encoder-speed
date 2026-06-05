#include "PID.h"

/**
  * 函    数：初始化增量式 PID
  * 参    数：pid          控制器实例
  * 参    数：kp/ki/kd     三个系数
  * 参    数：outputLimit  输出限幅（绝对值），本工程传 100（PWM ±100）
  */
void PID_Init(PID_t *pid, float kp, float ki, float kd, float outputLimit)
{
	pid->Kp = kp;
	pid->Ki = ki;
	pid->Kd = kd;
	pid->OutputLimit = outputLimit;

	pid->LastError = 0.0f;
	pid->PrevError = 0.0f;
	pid->Output = 0.0f;
}

/**
  * 函    数：在线修改三个系数（蓝牙调参），保留累计输出与历史
  */
void PID_SetTunings(PID_t *pid, float kp, float ki, float kd)
{
	pid->Kp = kp;
	pid->Ki = ki;
	pid->Kd = kd;
}

/**
  * 函    数：清历史误差与累计输出
  * 说    明：换向 / 停车时调用，让输出从 0 重新累加，避免上一段的残留
  */
void PID_Reset(PID_t *pid)
{
	pid->LastError = 0.0f;
	pid->PrevError = 0.0f;
	pid->Output = 0.0f;
}

/**
  * 函    数：增量式 PID 单步计算
  * 参    数：pid       控制器实例
  * 参    数：setPoint  目标值（本工程：编码器计数/采样周期）
  * 参    数：actual    实测值（编码器增量，已做方向校正）
  * 返 回 值：限幅后的累计输出（本工程：PWM 占空比 -100~100）
  */
float PID_Calc(PID_t *pid, float setPoint, float actual)
{
	float error = setPoint - actual;			//e(k)

	/* 增量：Δu = Kp·(e_k − e_{k-1}) + Ki·e_k + Kd·(e_k − 2·e_{k-1} + e_{k-2}) */
	float delta = pid->Kp * (error - pid->LastError)
	            + pid->Ki * error
	            + pid->Kd * (error - 2.0f * pid->LastError + pid->PrevError);

	/* 累加到输出，再限幅（增量式天然抗饱和，只需限累计输出） */
	pid->Output += delta;
	if (pid->Output >  pid->OutputLimit) pid->Output =  pid->OutputLimit;
	if (pid->Output < -pid->OutputLimit) pid->Output = -pid->OutputLimit;

	/* 误差移位，供下一拍使用 */
	pid->PrevError = pid->LastError;
	pid->LastError = error;

	return pid->Output;
}
