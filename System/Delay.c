#include "stm32f10x.h"

/*本文件用TIM4做微秒级延时，不再使用SysTick
  原因：使用FreeRTOS后SysTick被内核用作系统节拍，不能再被延时函数抢占配置
  说明：假定系统时钟为72MHz（与system_stm32f10x.c的配置一致），
        TIM4预分频后为1MHz，即1个计数=1us
  注意：TIM2用于SR04回波计时、TIM3用于SR04测距间隔，TIM4专用于延时，不要挪作他用*/

/*TIM4初始化标志，第一次调用延时函数时自动初始化*/
static uint8_t Delay_TIM4_InitFlag = 0;

/**
  * @brief  TIM4初始化（延时用）
  * @param  无
  * @retval 无
  * @note   定时器时钟72MHz，72分频后为1MHz，即1个计数=1us；
  *         重装值取最大，让计数器自由运行，可随时读取计数值比较
  */
static void Delay_TIM4_Init(void)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);	//开启TIM4的时钟
	
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 0xFFFF;			//重装值取最大，让计数器循环自由运行
	TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;		//72MHz/72 = 1MHz，即1个计数=1us
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;	//高级定时器才用，普通定时器给0
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);
	
	TIM_Cmd(TIM4, ENABLE);									//使能TIM4，开始计数
	
	Delay_TIM4_InitFlag = 1;
}

/**
  * @brief  微秒级延时
  * @param  xus 延时时长，单位：us（任意大小，超过60000us时自动分段）
  * @retval 无
  * @note   1. 第一次调用时会自动初始化TIM4，所以原有代码无需做任何改动；
  *         2. 采用读取计数器比较的方式，不开启中断，也不占用SysTick；
  *         3. 16位计数器满量程约65535us，所以单次最多等60000us，更长则分段累加；
  *         4. 被更高优先级任务或中断打断时，延时只会变长一点，不会出错
  */
void Delay_us(uint32_t xus)
{
	uint16_t StartTick, WaitUs;
	
	if (Delay_TIM4_InitFlag == 0)							//第一次调用，自动初始化TIM4
	{
		Delay_TIM4_Init();
	}
	
	while (xus > 0)
	{
		WaitUs = (xus > 60000) ? 60000 : (uint16_t)xus;		//本次等待的微秒数，单次不超过60000us
		StartTick = TIM_GetCounter(TIM4);					//记录起始计数值
		
		/*(uint16_t)(当前值 - 起始值)即为已经过去的微秒数，16位相减会自动处理计数器回绕*/
		while ((uint16_t)(TIM_GetCounter(TIM4) - StartTick) < WaitUs)
		{
			/*等待计数到达，不做其他事情*/
		}
		
		xus -= WaitUs;
	}
}

/**
  * @brief  毫秒级延时
  * @param  xms 延时时长，范围：0~4294967295
  * @retval 无
  */
void Delay_ms(uint32_t xms)
{
	while(xms--)
	{
		Delay_us(1000);
	}
}
 
/**
  * @brief  秒级延时
  * @param  xs 延时时长，范围：0~4294967295
  * @retval 无
  */
void Delay_s(uint32_t xs)
{
	while(xs--)
	{
		Delay_ms(1000);
	}
} 
