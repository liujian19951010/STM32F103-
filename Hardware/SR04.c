#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "SR04.h"

/*引脚定义*/
#define SR04_TRIG_PORT		GPIOA			//TRIG引脚所在端口
#define SR04_TRIG_PIN		GPIO_Pin_3		//TRIG引脚：PA3
#define SR04_ECHO_PORT		GPIOA			//ECHO引脚所在端口
#define SR04_ECHO_PIN		GPIO_Pin_2		//ECHO引脚：PA2

/*时间参数*/
#define SR04_TRIG_US		10				//触发脉冲宽度，单位：us（要求不小于10us）
#define SR04_START_US		5000			//等待回波上升沿的超时时间，单位：us（正常约200~500us就会出现回波）
#define SR04_ECHO_US		30000			//回波高电平的超时时间，单位：us（400cm对应约23ms）
#define SR04_INTERVAL_TICK	650			//两次测距的最小间隔，单位：0.1ms（650即65ms，约15Hz；要求大于60ms）

/*测距间隔控制的中间状态*/
static uint16_t LastTick = 0;			//上一次测距结束时的TIM3计数值，单位：0.1ms
static uint8_t FirstRun = 1;			//首次运行标志，第一次调用时无需等待间隔

/**
  * 函    数：SR04超声波测距初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：1. TRIG初始化为推挽输出，ECHO初始化为浮空输入；
  *           2. 使用TIM2做1us自由计数，用于测量回波时间
  */
void SR04_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA的时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);	//开启TIM2的时钟（TIM2挂在APB1总线上）
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);	//开启TIM3的时钟（用于控制两次测距的间隔）
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;		//TRIG：推挽输出
	GPIO_InitStructure.GPIO_Pin = SR04_TRIG_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(SR04_TRIG_PORT, &GPIO_InitStructure);
	GPIO_ResetBits(SR04_TRIG_PORT, SR04_TRIG_PIN);			//TRIG默认输出低电平
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;	//ECHO：浮空输入（模块会主动驱动该引脚）
	GPIO_InitStructure.GPIO_Pin = SR04_ECHO_PIN;
	GPIO_Init(SR04_ECHO_PORT, &GPIO_InitStructure);
	
	/*TIM2初始化：自由运行，1个计数=1us*/
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 0xFFFF;			//重装值取最大，让计数器循环自由运行
	TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;		//定时器时钟72MHz，72分频后为1MHz，即1个计数=1us
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;	//高级定时器才用，普通定时器给0
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);
	
	TIM_Cmd(TIM2, ENABLE);									//使能TIM2，开始计数
	
	/*TIM3初始化：自由运行，1个计数=0.1ms，用于控制两次测距之间的间隔
	  注意：TIM_Prescaler是16位，最大只能到65535，所以不能按72000分频（会被截断成6463）
	        这里用7200分频，得到0.1ms的分辨率*/
	TIM_TimeBaseInitStructure.TIM_Period = 0xFFFF;			//重装值取最大，让计数器循环自由运行
	TIM_TimeBaseInitStructure.TIM_Prescaler = 7200 - 1;		//定时器时钟72MHz，7200分频后为10kHz，即1个计数=0.1ms
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);
	
	TIM_Cmd(TIM3, ENABLE);									//使能TIM3，开始计数
}

/**
  * 函    数：SR04测距一次
  * 参    数：无
  * 返 回 值：距离，单位：mm；返回0表示没有回波（超量程或模块没接好）
  * 说    明：1. 流程：TRIG输出10us高电平触发 -> 等待ECHO变高 -> 测量高电平持续时间 -> 换算距离；
  *           2. 声速按340m/s计算（0.34mm/us），超声波往返，所以
  *              距离(mm) = 回波时间(us) × 0.34 / 2 = 回波时间 × 17 / 100；
  *           3. 若要更准，可按实测温度修正声速（声速 = 331.4 + 0.607×温度℃）
  */
uint32_t SR04_GetDistance(void)
{
	uint16_t StartTick, EchoTime;
	
	/*1. 发送触发脉冲：拉高TRIG至少10us，再拉低*/
	GPIO_SetBits(SR04_TRIG_PORT, SR04_TRIG_PIN);
	Delay_us(SR04_TRIG_US);
	GPIO_ResetBits(SR04_TRIG_PORT, SR04_TRIG_PIN);
	
	/*2. 等待回波上升沿，超时返回0（用定时器计数判断超时，比循环计数准确）*/
	StartTick = TIM_GetCounter(TIM2);
	while (GPIO_ReadInputDataBit(SR04_ECHO_PORT, SR04_ECHO_PIN) == 0)
	{
		if ((uint16_t)(TIM_GetCounter(TIM2) - StartTick) > SR04_START_US)
		{
			return 0;										//超时，没有等到回波
		}
	}
	
	/*3. 测量回波高电平的持续时间，超时返回0*/
	StartTick = TIM_GetCounter(TIM2);
	while (GPIO_ReadInputDataBit(SR04_ECHO_PORT, SR04_ECHO_PIN) == 1)
	{
		if ((uint16_t)(TIM_GetCounter(TIM2) - StartTick) > SR04_ECHO_US)
		{
			return 0;										//回波时间过长，超出量程
		}
	}
	EchoTime = (uint16_t)(TIM_GetCounter(TIM2) - StartTick);	//16位相减，自动处理计数器的回绕
	
	/*4. 换算成距离，单位：mm*/
	return (uint32_t)EchoTime * 17 / 100;
}

/**
  * 函    数：按固定间隔自动测距（推荐在主循环中调用）
  * 参    数：Distance 距离的输出参数，单位：mm；只有在真正完成一次新测距时才会被更新
  * 返 回 值：1=本次完成了一次新的测距（Distance已更新），0=不到测距间隔或指针非法（本次跳过）
  * 说    明：1. SR04要求两次测距间隔大于60ms，否则上一次的回波会被当成本次的回波，
  *              本函数用TIM3的计数自动限制间隔（SR04_INTERVAL_TICK=650，即65ms），
  *              所以最大更新速率约15Hz，且与主循环快慢无关；
  *           2. 返回0时Distance保持上一次的值不变，可以直接判断返回值或看Distance
  */
uint8_t SR04_Update(uint32_t *Distance)
{
	uint16_t Now;
	
	if (Distance == 0)									//输出指针非法
	{
		return 0;
	}
	
	Now = (uint16_t)TIM_GetCounter(TIM3);				//读取当前计数值（1个计数=0.1ms）
	
	if (FirstRun == 0 && (uint16_t)(Now - LastTick) < SR04_INTERVAL_TICK)
	{
		return 0;										//距上次测距不足65ms，本次不测
	}
	FirstRun = 0;
	
	*Distance = SR04_GetDistance();						//完整测距一次
	
	LastTick = (uint16_t)TIM_GetCounter(TIM3);			//记录本次测距结束时刻，作为下一次的计时起点
	
	return 1;
}
