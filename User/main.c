#include "stm32f10x.h"                  // Device header
#include "OLED.h"
#include "Timer.h"
#include "Car.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "LED.h"
#include "Button.h"
#include <stdlib.h>						//atoi / atof

volatile int16_t SpeedL;				//左轮原始测速值（每 100ms 编码器增量）
volatile int16_t SpeedR;				//右轮原始测速值
volatile uint8_t g_Cmd = 0x30;			//当前方向指令，默认停止(0x30)
volatile uint8_t g_Run = 0;				//总开关（PB11 按键切换）：0=停机 1=运行，上电默认停机
volatile uint8_t g_SampleReady = 0;		//一个控制周期结束标志（供主循环出波形）
volatile uint8_t g_Stream = 0;			//串口波形输出开关（'v' 切换）

/**
  * 函    数：根据指令码返回显示用的固定 5 字符名称（含尾部空格清残影）
  */
static char* Cmd_Name(uint8_t cmd)
{
	switch (cmd)
	{
		case 0x31: return "Ahead";
		case 0x32: return "Back ";
		case 0x33: return "TurnL";
		case 0x34: return "TurnR";
		case 0x35: return "SelfL";
		case 0x36: return "SelfR";
		case 0x30:
		default:   return "Stop ";
	}
}

/**
  * 函    数：按方向指令码执行对应运动（设目标速度，PID 在中断里闭环跟踪）
  */
static void Apply_Motion(uint8_t cmd)
{
	if (!g_Run)							//总开关关闭：任何动作一律保持停车
	{
		Car_Stop();
		return;
	}

	switch (cmd)
	{
		case 0x30: Car_Stop();    break;
		case 0x31: Go_Ahead();    break;
		case 0x32: Go_Back();     break;
		case 0x33: Turn_Left();   break;
		case 0x34: Turn_Right();  break;
		case 0x35: Self_Left();   break;
		case 0x36: Self_Right();  break;
		default:   break;
	}
}

/**
  * 函    数：把一个浮点系数拆成「整数.三位小数」打印（避免依赖 %f）
  */
static void Print_Gain(char *name, float v)
{
	int32_t milli = (int32_t)(v * 1000.0f + (v >= 0 ? 0.5f : -0.5f));
	int32_t i = milli / 1000;
	int32_t f = milli % 1000;
	if (f < 0) f = -f;
	Serial_Printf("%s=%d.%03d ", name, (int)i, (int)f);
}

/**
  * 函    数：打印当前 PID 参数与目标速度（蓝牙 '?' 指令）
  */
static void Print_Params(void)
{
	float kp, ki, kd;
	Motor_PID_GetTunings(&kp, &ki, &kd);
	Print_Gain("Kp", kp);
	Print_Gain("Ki", ki);
	Print_Gain("Kd", kd);
	Serial_Printf("Tgt=%d\r\n", (int)Car_GetSpeed());
}

/**
  * 函    数：解析一行调参指令（字母前缀 + 数值，以回车结束）
  *   p<val>  设 Kp     例: p0.15      i<val>  设 Ki     例: i0.03
  *   d<val>  设 Kd     例: d0.0       t<val>  设目标速度 例: t900
  *   v  切换串口波形（目标L,实测L,目标R,实测R）      ?  打印当前参数
  */
static void Parse_TuneLine(char *line)
{
	float kp, ki, kd;
	char c = line[0];
	if (c >= 'A' && c <= 'Z') c += 32;		//转小写

	Motor_PID_GetTunings(&kp, &ki, &kd);

	switch (c)
	{
		case 'p': kp = (float)atof(line + 1); Motor_PID_SetTunings(kp, ki, kd); Print_Params(); break;
		case 'i': ki = (float)atof(line + 1); Motor_PID_SetTunings(kp, ki, kd); Print_Params(); break;
		case 'd': kd = (float)atof(line + 1); Motor_PID_SetTunings(kp, ki, kd); Print_Params(); break;
		case 't': Car_SetSpeed((int16_t)atoi(line + 1)); Apply_Motion(g_Cmd); Print_Params(); break;
		case 'v': g_Stream ^= 1; Serial_Printf("Stream=%d\r\n", g_Stream); break;
		case '?': Print_Params(); break;
		default:  break;
	}
}

/**
  * 函    数：判断是不是调参指令的起始字母
  */
static uint8_t Is_TuneCmd(uint8_t c)
{
	return (c == 'p' || c == 'P' || c == 'i' || c == 'I' ||
	        c == 'd' || c == 'D' || c == 't' || c == 'T' ||
	        c == 'v' || c == 'V' || c == '?');
}

int main(void)
{
	/* Module init */
	OLED_Init();
	LED_Init();
	Encoder_Init();
	Car_Init();
	Serial_Init();		//蓝牙(USART1) 初始化
	Button_Init();		//总开关按键 PB11

	/* Static display —— 行1/2 每行两个数：左=目标，右=实测 */
	OLED_ShowString(1, 1, "L");
	OLED_ShowString(2, 1, "R");
	OLED_ShowString(3, 1, "CMD:");
	OLED_ShowString(4, 1, "Set:");

	Timer_Init();		//100ms 周期中断：测速 + PID 闭环

	while (1)
	{
		/* 统一在主循环刷 OLED，避免与中断争用软件 I2C */
		OLED_ShowSignedNum(1, 3, Motor_GetTarget_L(), 4);	//左轮目标
		OLED_ShowSignedNum(1, 9, Motor_GetActual_L(), 4);	//左轮实测（方向校正后）
		OLED_ShowSignedNum(2, 3, Motor_GetTarget_R(), 4);	//右轮目标
		OLED_ShowSignedNum(2, 9, Motor_GetActual_R(), 4);	//右轮实测
		OLED_ShowString(3, 6, Cmd_Name(g_Cmd));				//当前动作
		OLED_ShowString(3, 13, g_Run ? "RUN" : "OFF");		//总开关状态
		OLED_ShowNum(4, 6, (uint32_t)Car_GetSpeed(), 4);	//目标速度档

		LED_SetState(g_Run && g_Cmd != 0x30);				//运行且非停止时 LED 亮

		/* 串口波形（主循环里发，避免阻塞中断）：目标L,实测L,目标R,实测R */
		if (g_Stream && g_SampleReady)
		{
			Serial_Printf("%d,%d,%d,%d\r\n",
				Motor_GetTarget_L(), Motor_GetActual_L(),
				Motor_GetTarget_R(), Motor_GetActual_R());
			g_SampleReady = 0;
		}
	}
}

/**
  * Function: USART1（蓝牙）接收中断
  *   单字节即时指令（手机按键）：0x30 停 0x31 前 0x32 后 0x33 左 0x34 右 0x35 原左 0x36 原右 0x37 加 0x38 减
  *   字母前缀整行指令（串口调参，回车结束）：p/i/d<val> 改PID，t<val> 改目标，v 波形，? 查参数
  */
void USART1_IRQHandler(void)
{
	static char RxBuf[24];
	static uint8_t RxLen = 0;
	static uint8_t InLine = 0;							//1=正在接收整行调参指令

	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
	{
		uint8_t Data = USART_ReceiveData(USART1);

		if (!InLine)
		{
			if (Data >= 0x30 && Data <= 0x38)			//即时单字节指令（手机按键）
			{
				if (Data >= 0x30 && Data <= 0x36)		//方向指令
				{
					g_Cmd = Data;
					Apply_Motion(g_Cmd);
				}
				else if (Data == 0x37)					//加速
				{
					Car_SpeedUp();
					Apply_Motion(g_Cmd);
				}
				else if (Data == 0x38)					//减速
				{
					Car_SpeedDown();
					Apply_Motion(g_Cmd);
				}
			}
			else if (Is_TuneCmd(Data))					//字母前缀 → 开始接收整行调参指令
			{
				RxLen = 0;
				RxBuf[RxLen++] = (char)Data;
				InLine = 1;
			}
			/* 其它杂字节直接丢弃，避免焊死按键通道 */
		}
		else
		{
			if (Data == '\n' || Data == '\r')			//回车 → 解析并结束本行
			{
				RxBuf[RxLen] = '\0';
				Parse_TuneLine(RxBuf);
				RxLen = 0;
				InLine = 0;
			}
			else if (RxLen < sizeof(RxBuf) - 1)
			{
				RxBuf[RxLen++] = (char)Data;
			}
			else										//溢出 → 放弃本行
			{
				RxLen = 0;
				InLine = 0;
			}
		}

		USART_ClearITPendingBit(USART1, USART_IT_RXNE);
	}
}

/**
  * Function: TIM1 update interrupt handler （控制周期 100ms）
  *   1) 扫总开关按键  2) 读编码器  3) 跑速度闭环 PID  4) 置采样标志
  */
void TIM1_UP_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		/* 总开关：PB11 每按一下，运行/停机 切换一次（100ms 周期天然消抖） */
		if (Button_Scan())
		{
			g_Run ^= 1;
			if (g_Run)	Apply_Motion(g_Cmd);	//开机：恢复上次动作
			else		Car_Stop();				//关机：立即停车
		}

		SpeedL = Encoder_Get_L();
		SpeedR = Encoder_Get_R();
		Motor_Control_Update(SpeedL, SpeedR);
		g_SampleReady = 1;
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
	}
}
