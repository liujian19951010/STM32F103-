#include "stm32f10x.h"                  // Device header
#include "PWM4.h"

/**
  * 说    明：本模块用TIM1输出4路标准舵机/电调PWM信号（50Hz，脉宽500~2500us）
  * 引脚分配（TIM1默认复用，不需要AFIO重映射）：
  *     通道1 -> PA8  ，TIM1_CH1  ，占空比 CCR1
  *     通道2 -> PB14 ，TIM1_CH2N ，占空比 CCR2（互补通道，只开N端，不影响PA9串口）
  *     通道3 -> PB15 ，TIM1_CH3N ，占空比 CCR3（互补通道，只开N端，不影响PA10串口）
  *     通道4 -> PA11 ，TIM1_CH4  ，占空比 CCR4
  * 默认用途：CH1/CH2 -> 舵机（给角度），CH3/CH4 -> 电调（给油门）
  *     舵机和标准电调都是50Hz、1000~2000us的标准PWM，只是有效脉宽范围不同，
  *     所以可以共用同一个定时器，通道用途也可以随意调换
  * 为什么只能用TIM1：
  *     TIM2 -> SR04回波计时，TIM3 -> SR04测距间隔，TIM4 -> Delay微秒延时，三者都已被占用
  *     且TIM5、TIM8在STM32F103C8上不存在
  */

/*PWM频率与周期*/
#define PWM4_FREQ_HZ		50							//PWM频率，单位Hz；舵机/标准电调都用50Hz
#define PWM4_PERIOD_US		(1000000 / PWM4_FREQ_HZ)	//PWM周期，单位us，50Hz时为20000
#define PWM4_PSC			(72 - 1)					//预分频：TIM1挂APB2=72MHz，72分频后1MHz，1个计数=1us

/*上电安全值：舵机回中位，电调回最低油门，避免上电瞬间乱动*/
#define PWM4_SERVO_SAFE_PULSE	1500
#define PWM4_ESC_SAFE_PULSE		1000

/**
  * 函    数：4路PWM输出初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：初始化后 CH1/CH2 输出1500us（舵机中位），CH3/CH4 输出1000us（电调停转）
  */
void PWM4_Init(void)
{
	/*开启时钟：TIM1、GPIOA、GPIOB 全部挂在APB2*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1 | RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

	/*GPIO初始化：四个引脚都配置为复用推挽输出*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_11;		//PA8(CH1)、PA11(CH4)
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15;	//PB14(CH2N)、PB15(CH3N)
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	/*时基单元初始化*/
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = PWM4_PERIOD_US - 1;	//ARR，决定PWM周期20ms
	TIM_TimeBaseInitStructure.TIM_Prescaler = PWM4_PSC;			//PSC，72MHz/72=1MHz
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;		//高级定时器才用到
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

	/*输出比较公共配置*/
	TIM_OCInitTypeDef TIM_OCInitStructure;
	TIM_OCStructInit(&TIM_OCInitStructure);						//先赋默认值，避免结构体成员初值不确定
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;			//PWM模式1：CNT<CCR时输出有效电平
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;	//正相通道极性
	TIM_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;	//互补通道极性
	                                                            //手册说明：只开N端(CCxE=0,CCxNE=1)时OCxN不做互补反相，
	                                                            //CCxNP=0时 OCxN=OCxREF，所以这里和高电平同相
	TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
	TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
	TIM_OCInitStructure.TIM_Pulse = 0;							//初始CCR值

	/*通道1 -> PA8：正相通道，开CH1，关CH1N(PB13，PB13已被I2C占用)*/
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
	TIM_OC1Init(TIM1, &TIM_OCInitStructure);

	/*通道2 -> PB14：只开CH2N，CH2保持关闭，这样PA9(USART1_TX)完全不受影响*/
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Disable;
	TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Enable;
	TIM_OC2Init(TIM1, &TIM_OCInitStructure);

	/*通道3 -> PB15：只开CH3N，CH3保持关闭，这样PA10(USART1_RX)完全不受影响*/
	TIM_OC3Init(TIM1, &TIM_OCInitStructure);

	/*通道4 -> PA11：正相通道（TIM1的CH4没有互补端）*/
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
	TIM_OC4Init(TIM1, &TIM_OCInitStructure);

	/*高级定时器必须置位BDTR的MOE位，否则四个引脚都没有波形输出*/
	TIM_CtrlPWMOutputs(TIM1, ENABLE);

	/*输出上电安全值：舵机中位、电调停转*/
	PWM4_SetPulse(SERVO_1, PWM4_SERVO_SAFE_PULSE);
	PWM4_SetPulse(SERVO_2, PWM4_SERVO_SAFE_PULSE);
	PWM4_SetPulse(ESC_1,   PWM4_ESC_SAFE_PULSE);
	PWM4_SetPulse(ESC_2,   PWM4_ESC_SAFE_PULSE);

	/*TIM使能*/
	TIM_Cmd(TIM1, ENABLE);
}

/**
  * 函    数：底层通用接口，直接设置某一路的PWM脉宽
  * 参    数：Channel 通道号，PWM4_CH1 ~ PWM4_CH4
  * 参    数：PulseUs 脉宽，单位us，会限幅到500~2500
  * 返 回 值：无
  */
void PWM4_SetPulse(uint8_t Channel, uint16_t PulseUs)
{
	if (PulseUs < SERVO_PULSE_MIN) { PulseUs = SERVO_PULSE_MIN; }
	if (PulseUs > SERVO_PULSE_MAX) { PulseUs = SERVO_PULSE_MAX; }

	switch (Channel)
	{
		case PWM4_CH1: TIM_SetCompare1(TIM1, PulseUs); break;	//PA8 ，CCR1
		case PWM4_CH2: TIM_SetCompare2(TIM1, PulseUs); break;	//PB14，CCR2
		case PWM4_CH3: TIM_SetCompare3(TIM1, PulseUs); break;	//PB15，CCR3
		case PWM4_CH4: TIM_SetCompare4(TIM1, PulseUs); break;	//PA11，CCR4
		default: break;
	}
}

/**
  * 函    数：舵机设置角度
  * 参    数：Servo 舵机通道，SERVO_1 / SERVO_2
  * 参    数：Angle 目标角度，范围0~180度（超出自动限幅）
  * 返 回 值：无
  * 说    明：0度 -> 500us，180度 -> 2500us，线性换算
  */
void PWM4_SetServoAngle(uint8_t Servo, float Angle)
{
	if (Angle < 0)   { Angle = 0; }
	if (Angle > 180) { Angle = 180; }

	PWM4_SetPulse(Servo, (uint16_t)(SERVO_PULSE_MIN + (SERVO_PULSE_MAX - SERVO_PULSE_MIN) * Angle / 180.0f));
}

/**
  * 函    数：舵机直接设置脉宽（用于中位微调）
  * 参    数：Servo   舵机通道，SERVO_1 / SERVO_2
  * 参    数：PulseUs 脉宽，单位us，范围500~2500（超出自动限幅）
  * 返 回 值：无
  */
void PWM4_SetServoPulse(uint8_t Servo, uint16_t PulseUs)
{
	PWM4_SetPulse(Servo, PulseUs);
}

/**
  * 函    数：电调设置油门
  * 参    数：Esc      电调通道，ESC_1 / ESC_2
  * 参    数：Throttle 油门百分比，范围0~100（超出自动限幅）
  * 返 回 值：无
  * 说    明：0% -> 1000us，100% -> 2000us，线性换算
  */
void PWM4_SetEscThrottle(uint8_t Esc, float Throttle)
{
	if (Throttle < 0)   { Throttle = 0; }
	if (Throttle > 100) { Throttle = 100; }

	PWM4_SetPulse(Esc, (uint16_t)(ESC_PULSE_MIN + (ESC_PULSE_MAX - ESC_PULSE_MIN) * Throttle / 100.0f));
}

/**
  * 函    数：电调直接设置脉宽
  * 参    数：Esc     电调通道，ESC_1 / ESC_2
  * 参    数：PulseUs 脉宽，单位us，范围1000~2000（超出自动限幅）
  * 返 回 值：无
  */
void PWM4_SetEscPulse(uint8_t Esc, uint16_t PulseUs)
{
	if (PulseUs < ESC_PULSE_MIN) { PulseUs = ESC_PULSE_MIN; }
	if (PulseUs > ESC_PULSE_MAX) { PulseUs = ESC_PULSE_MAX; }

	PWM4_SetPulse(Esc, PulseUs);
}

/**
  * 函    数：两路电调一起回最低油门
  * 参    数：无
  * 返 回 值：无
  */
void PWM4_EscAllStop(void)
{
	PWM4_SetEscPulse(ESC_1, ESC_PULSE_MIN);
	PWM4_SetEscPulse(ESC_2, ESC_PULSE_MIN);
}
