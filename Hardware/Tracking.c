#include "Tracking.h"

/* DMA 目标缓冲区，顺序对应 Tracking.h 中的通道映射 */
volatile uint16_t Tracking_ADValue[TRACK_NUM];

/* 数组下标映射：[0]=PA0/R2, [1]=PA1/R1, [2]=PB0/L1, [3]=PB1/L2 */
static const uint16_t white_val[TRACK_NUM]  = {200, 215, 185, 165};
static const uint16_t black_val[TRACK_NUM]  = {3150, 3343, 2887, 2497};
static const int32_t  weight_pos[TRACK_NUM] = {+TRACK_MAX_ERR, +1000, -1000, -TRACK_MAX_ERR};

static float last_error = 0;

/**
  * 函    数：将单个通道的原始 AD 值按白/黑标定归一化到 0~1000
  * 参    数：ch 通道下标（0~TRACK_NUM-1）
  * 返 回 值：归一化后的值，0=纯白(无线)，1000=纯黑(压线)
  */
static uint16_t Tracking_NormalizeOne(uint8_t ch)
{
    int32_t raw;
    int32_t span;
    int32_t value;

    if (ch >= TRACK_NUM) return 0;

    raw = Tracking_ADValue[ch];
    span = black_val[ch] - white_val[ch];
    if (span <= 0) return 0;

    value = (raw - white_val[ch]) * 1000 / span;
    if (value < 0) value = 0;
    if (value > 1000) value = 1000;

    return (uint16_t)value;
}

/**
  * 函    数：四路模拟红外循迹初始化（ADC1 扫描 + DMA 循环搬运）
  * 参    数：无
  * 返 回 值：无
  * 引    脚：PA0 / PA1 / PB0 / PB1
  */
void Tracking_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    ADC_InitTypeDef  ADC_InitStruct;
    DMA_InitTypeDef  DMA_InitStruct;

    /*开启时钟*/
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_ADC1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);					//ADC 时钟 = 72MHz / 6 = 12MHz（≤14MHz）

    /*GPIO 初始化：模拟输入，断开数字施密特触发器*/
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AIN;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;		//AIN 模式下忽略，仅避免结构体成员未初始化
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;	//PA0, PA1
    GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;	//PB0, PB1
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    /*DMA 初始化：ADC1->DR 循环搬运到 Tracking_ADValue*/
    DMA_DeInit(DMA1_Channel1);							//ADC1 固定走 DMA1 通道1
    DMA_InitStruct.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    DMA_InitStruct.DMA_MemoryBaseAddr     = (uint32_t)Tracking_ADValue;
    DMA_InitStruct.DMA_DIR                = DMA_DIR_PeripheralSRC;
    DMA_InitStruct.DMA_BufferSize         = TRACK_NUM;
    DMA_InitStruct.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    DMA_InitStruct.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    DMA_InitStruct.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    DMA_InitStruct.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    DMA_InitStruct.DMA_Mode               = DMA_Mode_Circular;
    DMA_InitStruct.DMA_Priority           = DMA_Priority_High;
    DMA_InitStruct.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &DMA_InitStruct);
    DMA_Cmd(DMA1_Channel1, ENABLE);

    /*ADC 初始化：独立模式，扫描 + 连续转换*/
    ADC_InitStruct.ADC_Mode               = ADC_Mode_Independent;
    ADC_InitStruct.ADC_ScanConvMode       = ENABLE;
    ADC_InitStruct.ADC_ContinuousConvMode = ENABLE;
    ADC_InitStruct.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    ADC_InitStruct.ADC_DataAlign          = ADC_DataAlign_Right;
    ADC_InitStruct.ADC_NbrOfChannel       = TRACK_NUM;
    ADC_Init(ADC1, &ADC_InitStruct);

    /*规则组通道序列（rank 顺序即 DMA 数组下标顺序）*/
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_239Cycles5);	//PA0 -> [0]
    ADC_RegularChannelConfig(ADC1, ADC_Channel_1, 2, ADC_SampleTime_239Cycles5);	//PA1 -> [1]
    ADC_RegularChannelConfig(ADC1, ADC_Channel_8, 3, ADC_SampleTime_239Cycles5);	//PB0 -> [2]
    ADC_RegularChannelConfig(ADC1, ADC_Channel_9, 4, ADC_SampleTime_239Cycles5);	//PB1 -> [3]

    ADC_DMACmd(ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);

    /*校准*/
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));

    /*软件触发，之后连续转换自动循环*/
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}

/**
  * 函    数：获取单通道原始 AD 值
  */
uint16_t Tracking_GetAD(uint8_t ch)
{
    if (ch >= TRACK_NUM) return 0;
    return Tracking_ADValue[ch];
}

/**
  * 函    数：获取全部原始 AD 值
  */
void Tracking_GetAllAD(uint16_t *buf)
{
    uint8_t i;
    for (i = 0; i < TRACK_NUM; i++) buf[i] = Tracking_ADValue[i];
}

/**
  * 函    数：获取全部归一化值（0~1000）
  */
void Tracking_GetAllNormalized(uint16_t *buf)
{
    uint8_t i;
    for (i = 0; i < TRACK_NUM; i++) buf[i] = Tracking_NormalizeOne(i);
}

/**
  * 函    数：获取循迹线总强度（四路归一化之和，用于判断是否压线/路口）
  */
uint16_t Tracking_GetLineStrength(void)
{
    uint8_t i;
    uint16_t strength = 0;

    for (i = 0; i < TRACK_NUM; i++)
    {
        strength += Tracking_NormalizeOne(i);
    }

    return strength;
}

/**
  * 函    数：获取循迹偏差（加权质心法）
  * 返 回 值：线相对车体中心的位置，范围约 -TRACK_MAX_ERR ~ +TRACK_MAX_ERR
  *           正值=线偏右，负值=线偏左，0=居中；丢线时按上次方向锁满偏
  * 说    明：可直接作为转向 PID 的输入误差
  */
float Tracking_GetError(void)
{
    uint16_t norm[TRACK_NUM];
    int32_t numerator = 0;
    int32_t denominator = 0;
    uint8_t i;

    /*每周期只归一化一次，缓存到 norm[] 供加权与判线复用*/
    for (i = 0; i < TRACK_NUM; i++)
    {
        norm[i] = Tracking_NormalizeOne(i);
        numerator   += norm[i] * weight_pos[i];
        denominator += norm[i];
    }

    /*总强度过低视为丢线，按上次偏向锁定满偏，避免冲出赛道时误判居中直行*/
    if (denominator < 100)
    {
        if (last_error > 100)  return +(float)TRACK_MAX_ERR;
        if (last_error < -100) return -(float)TRACK_MAX_ERR;
        return 0;
    }

    last_error = (float)numerator / (float)denominator;
    return last_error;
}
