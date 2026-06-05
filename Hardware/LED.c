#include "stm32f10x.h"                  // Device header

/**
  * 函    数：LED 初始化
  * 引    脚：PC13（最小系统板板载 LED，低电平点亮）
  */
void LED_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);		//开启GPIOC的时钟

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);

	GPIO_SetBits(GPIOC, GPIO_Pin_13);							//默认熄灭（PC13=1）
}

/**
  * 函    数：点亮 LED（PC13=0）
  */
void LED_ON(void)
{
	GPIO_ResetBits(GPIOC, GPIO_Pin_13);
}

/**
  * 函    数：熄灭 LED（PC13=1）
  */
void LED_OFF(void)
{
	GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

/**
  * 函    数：按状态设置 LED
  * 参    数：On 非0=亮，0=灭
  */
void LED_SetState(uint8_t On)
{
	if (On)
	{
		LED_ON();
	}
	else
	{
		LED_OFF();
	}
}

/**
  * 函    数：翻转 LED
  */
void LED_Turn(void)
{
	if (GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13) == 0)
	{
		GPIO_SetBits(GPIOC, GPIO_Pin_13);
	}
	else
	{
		GPIO_ResetBits(GPIOC, GPIO_Pin_13);
	}
}
