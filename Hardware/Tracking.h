#ifndef __TRACKING_H
#define __TRACKING_H

#include "stm32f10x.h"

#define TRACK_NUM 4

/* 满偏/丢线时的最大偏差值，与 weight_pos 的最外侧权重保持一致 */
#define TRACK_MAX_ERR 3000

/* 通道与引脚映射（DMA 搬运顺序即数组下标顺序）：
 * [0] = PA0 = ADC_Channel_0 = R2 (最右)
 * [1] = PA1 = ADC_Channel_1 = R1
 * [2] = PB0 = ADC_Channel_8 = L1
 * [3] = PB1 = ADC_Channel_9 = L2 (最左)
 *
 * 注意：原代码第 4 路用 PA3(ADC_Channel_3)，与右电机 PWM(TIM2_CH4)冲突，
 *       此处已改为 PB1(ADC_Channel_9)。
 */

extern volatile uint16_t Tracking_ADValue[TRACK_NUM];

void Tracking_Init(void);
uint16_t Tracking_GetAD(uint8_t ch);
void Tracking_GetAllAD(uint16_t *buf);
void Tracking_GetAllNormalized(uint16_t *buf);
uint16_t Tracking_GetLineStrength(void);
float Tracking_GetError(void);

#endif
