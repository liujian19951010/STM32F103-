#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "PWM4.h"
#include "Serial.h"
#include "ESCCalib.h"

/*当前所处阶段，供Watch窗口观察（0=未开始，1=保持最高油门，2=已切到最低油门，3=完成）*/
uint8_t ESCCalib_Phase = 0;

#if ESC_CALIB_ENABLE

/*状态指示用的板载LED：PC13（低电平点亮）*/
#define ESCCALIB_LED_PORT		GPIOC
#define ESCCALIB_LED_PIN		GPIO_Pin_13

/*★时间参数，按实际需要调整（单位：ms）*/
#define ESCCALIB_HIGH_MS		15000	//第1阶段：保持最高油门的时间，这段时间内给电调上电
#define ESCCALIB_LOW_MS			5000	//第2阶段：切到最低油门后保持的时间，等电调"嘀嘀"确认
#define ESCCALIB_BLINK_MS		250		//闪灯周期（快闪=进行中）
#define ESCCALIB_DONE_BLINK_MS	1000	//第3阶段的闪灯周期（慢闪=已完成）
#define ESCCALIB_PRINT_MS		1000	//串口倒计时打印周期（每秒一次）

/**
  * 函    数：LED初始化（PC13，板载LED）
  */
static void ESCCalib_LedInit(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = ESCCALIB_LED_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(ESCCALIB_LED_PORT, &GPIO_InitStructure);
	
	GPIO_SetBits(ESCCALIB_LED_PORT, ESCCALIB_LED_PIN);		//默认熄灭
}

/**
  * 函    数：翻转LED
  */
static void ESCCalib_LedToggle(void)
{
	static uint8_t Level = 0;
	
	Level = !Level;
	if (Level)
	{
		GPIO_ResetBits(ESCCALIB_LED_PORT, ESCCALIB_LED_PIN);	//点亮
	}
	else
	{
		GPIO_SetBits(ESCCALIB_LED_PORT, ESCCALIB_LED_PIN);		//熄灭
	}
}

/**
  * 函    数：等待一段时间，期间LED闪烁、串口每秒打印一次剩余秒数
  * 参    数：Tag 打印时用的阶段标记，如"[1/3]"
  * 参    数：ms 总等待时间，单位ms
  * 返 回 值：无
  */
static void ESCCalib_Wait(const char *Tag, uint32_t ms)
{
	uint32_t Elapsed = 0;
	uint32_t NextPrint = ESCCALIB_PRINT_MS;
	
	while (Elapsed < ms)
	{
		ESCCalib_LedToggle();					//LED闪烁，提示程序在跑
		Delay_ms(ESCCALIB_BLINK_MS);
		Elapsed += ESCCALIB_BLINK_MS;
		
		if (Elapsed >= NextPrint)				//每满1秒打印一次倒计时
		{
			NextPrint += ESCCALIB_PRINT_MS;
			Serial_SendString(Tag);
			Serial_SendString(" remaining ");
			Serial_SendNumber((int32_t)((ms - Elapsed + 999) / 1000));
			Serial_SendString(" s\r\n");
		}
	}
}

/**
  * 函    数：电调油门行程设定（一次性工具，由ESC_CALIB_ENABLE控制开关）
  * 参    数：无
  * 返 回 值：无（本函数正常情况下不会返回，完成后停在慢闪状态）
  * 说    明：1. 调用前需先执行PWM4_Init()；
  *          2. 会阻塞后续所有代码，属于专用模式，校准完记得把开关改回0；
  *          3. 必须先把螺旋桨拆掉，电调确认时可能带动电机短暂转动一下；
  *          4. 进度信息通过USART1（PA9=TX，PA10=RX，115200-8-N-1）输出；
  *             打印内容全部是ASCII英文，串口助手用什么编码都能正常显示
  *             （注意：本工程源文件是UTF-8，而ARMCC默认按GBK解码，
  *               所以"字符串字面量里写中文"会编译报错，注释里写中文没问题）
  */
void ESCCalib_Start(void)
{
	ESCCalib_LedInit();
	Serial_Init();
	
	Serial_SendString("\r\n");
	Serial_SendString("========= ESC Throttle Range Calibration =========\r\n");
	Serial_SendString("UART : USART1  PA9(TX)/PA10(RX)  115200-8-N-1\r\n");
	Serial_SendString("Order: power MCU first, then power ESC (battery)\r\n");
	Serial_SendString("WARN : REMOVE PROPELLERS FIRST!\r\n");
	Serial_SendString("--------------------------------------------------\r\n");
	
	/*第0阶段：先把两路电调拉回最低油门，保证起始状态干净（此时电调还没上电）*/
	PWM4_SetEscPulse(ESC_1, ESC_PULSE_MIN);
	PWM4_SetEscPulse(ESC_2, ESC_PULSE_MIN);
	Delay_ms(20);
	
	/*第1阶段：输出最高油门并保持。
	  这段时间内请给电调上电（接电池）——电调上电瞬间看到最高油门，
	  就会进入"油门行程设定"模式，响一连串提示音*/
	ESCCalib_Phase = 1;
	PWM4_SetEscPulse(ESC_1, ESC_PULSE_MAX);
	PWM4_SetEscPulse(ESC_2, ESC_PULSE_MAX);
	Serial_SendString("[1/3] Output MAX throttle 2000us\r\n");
	Serial_SendString("      Power on the ESC now (connect the battery)\r\n");
	Serial_SendString("      ESC should beep the range-setup tone\r\n");
	ESCCalib_Wait("[1/3]", ESCCALIB_HIGH_MS);
	
	/*第2阶段：把油门切到最低。
	  电调会"嘀嘀"两声表示行程设定完成*/
	ESCCalib_Phase = 2;
	PWM4_SetEscPulse(ESC_1, ESC_PULSE_MIN);
	PWM4_SetEscPulse(ESC_2, ESC_PULSE_MIN);
	Serial_SendString("[2/3] Output MIN throttle 1000us\r\n");
	Serial_SendString("      Wait for the ESC double beep (range saved)\r\n");
	ESCCalib_Wait("[2/3]", ESCCALIB_LOW_MS);
	
	/*第3阶段：校准完成。保持最低油门不动，LED改为1秒慢闪表示"完成"。
	  此时把ESC_CALIB_ENABLE改回0重新烧录即可恢复正常程序*/
	ESCCalib_Phase = 3;
	Serial_SendString("[3/3] Calibration DONE!\r\n");
	Serial_SendString("      Output held at MIN 1000us, LED slow blink\r\n");
	Serial_SendString("      Set ESC_CALIB_ENABLE back to 0 and re-flash\r\n");
	while (1)
	{
		ESCCalib_LedToggle();
		Delay_ms(ESCCALIB_DONE_BLINK_MS);
	}
}

#else

/*开关关闭时提供空实现，避免链接报错*/
void ESCCalib_Start(void)
{
}

#endif
