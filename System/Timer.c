#include "stm32f10x.h"                  // Device header

/**
  * Function: timer interrupt init
  * Timer: TIM1, internal clock
  * 说明：编码器占用了 TIM3/TIM4，故测速周期中断改用高级定时器 TIM1
  *       仅使用更新中断作为时基，不输出 PWM，故无需配置 BDTR/主输出使能
  */
void Timer_Init(void)
{
	/* Enable clock —— TIM1 在 APB2 总线上 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

	/* Select internal clock */
	TIM_InternalClockConfig(TIM1);

	/* Time base init —— 72MHz / 7200 / 1000 = 100ms */
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 1000 - 1;
	TIM_TimeBaseInitStructure.TIM_Prescaler = 7200 - 1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

	/* Interrupt output config */
	TIM_ClearFlag(TIM1, TIM_FLAG_Update);
	TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

	/* NVIC priority group */
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	/* NVIC config —— TIM1 更新中断为 TIM1_UP_IRQn */
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStructure);

	/* Enable TIM1 */
	TIM_Cmd(TIM1, ENABLE);
}
