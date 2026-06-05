#include "stm32f10x.h"                  // Device header

/**
  * 函    数：按钮初始化
  * 引    脚：PB11，上拉输入，按下接 GND（读到 0）
  */
void Button_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);		//开启GPIOB的时钟

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;				//上拉输入
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**
  * 函    数：按钮扫描（非阻塞，下降沿检测）
  * 返 回 值：检测到一次"按下"动作返回 1，否则返回 0
  * 说    明：建议在固定周期中调用（如 100ms 定时中断），
  *           周期间隔本身即可起到消抖作用，按住不放只在按下瞬间返回一次 1
  */
uint8_t Button_Scan(void)
{
	static uint8_t prev = 1;		//上次电平，初始为松开（1）
	uint8_t cur;
	uint8_t pressed = 0;

	cur = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_11);

	if (prev == 1 && cur == 0)		//松开 -> 按下，下降沿
	{
		pressed = 1;
	}
	prev = cur;

	return pressed;
}
