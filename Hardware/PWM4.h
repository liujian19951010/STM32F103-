#ifndef __PWM4_H
#define __PWM4_H

/*4路输出通道定义（全部TIM1，默认复用，不需要AFIO重映射）*/
#define PWM4_CH1		1			//PA8 ，TIM1_CH1 ，CCR1
#define PWM4_CH2		2			//PB14，TIM1_CH2N，CCR2
#define PWM4_CH3		3			//PB15，TIM1_CH3N，CCR3
#define PWM4_CH4		4			//PA11，TIM1_CH4 ，CCR4

/*默认接法：前两路接舵机，后两路接电调
  舵机和电调信号完全一样（50Hz标准PWM），只是脉宽有效范围不同，
  具体哪一路接什么完全由你的函数调用决定，通道用途可以随意调换*/
#define SERVO_1			PWM4_CH1	//舵机1 -> PA8
#define SERVO_2			PWM4_CH2	//舵机2 -> PB14
#define ESC_1			PWM4_CH3	//电调1 -> PB15
#define ESC_2			PWM4_CH4	//电调2 -> PA11

/*舵机脉宽范围，单位us：500us对应0°，2500us对应180°（部分舵机是1000~2000us）*/
#define SERVO_PULSE_MIN		500
#define SERVO_PULSE_MAX		2500
#define SERVO_PULSE_MID		1500		//中位

/*电调脉宽范围，单位us：1000us最低油门（停转），2000us最高油门*/
#define ESC_PULSE_MIN		1000
#define ESC_PULSE_MAX		2000

void PWM4_Init(void);

/*底层通用接口：直接给脉宽，范围会限幅到500~2500us*/
void PWM4_SetPulse(uint8_t Channel, uint16_t PulseUs);

/*舵机接口：给角度0~180度，自动换算成脉宽*/
void PWM4_SetServoAngle(uint8_t Servo, float Angle);

/*舵机接口：直接给脉宽，方便做中位微调，范围限幅到500~2500us*/
void PWM4_SetServoPulse(uint8_t Servo, uint16_t PulseUs);

/*电调接口：给油门0~100%，自动换算成1000~2000us*/
void PWM4_SetEscThrottle(uint8_t Esc, float Throttle);

/*电调接口：直接给脉宽，范围限幅到1000~2000us*/
void PWM4_SetEscPulse(uint8_t Esc, uint16_t PulseUs);

/*两路电调一起回最低油门（紧急停桨用）*/
void PWM4_EscAllStop(void);

#endif
