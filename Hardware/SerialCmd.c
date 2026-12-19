#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "PWM4.h"
#include "Serial.h"
#include "SerialCmd.h"

#if SERIAL_CMD_ENABLE

/*参数*/
#define SERIALCMD_CHAR_TIMEOUT_MS	100		//行内字符间隔超时：这么久没有新字符，就认定这一行结束了
#define SERIALCMD_IDLE_TIMEOUT_MS	10000	//整体空闲超时：这么久没有任何数据，强制电调回0%
#define SERIALCMD_POLL_US			100		//接收轮询周期，单位us
#define SERIALCMD_MAX_LINE			24		//一行命令的最大长度（含结尾'\0'）

/*当前输出值，只用于打印状态*/
static int32_t CurEsc1 = 0;				//电调1油门，0~100，单位%
static int32_t CurEsc2 = 0;				//电调2油门，0~100，单位%
static int32_t CurSrv1 = 90;			//舵机1角度，0~180，单位度
static int32_t CurSrv2 = 90;			//舵机2角度，0~180，单位度

static char LineBuf[SERIALCMD_MAX_LINE];

/**
  * 函    数：字符转大写
  */
static char ToUpperChar(char c)
{
	if (c >= 'a' && c <= 'z')
	{
		return (char)(c - 'a' + 'A');
	}
	return c;
}

/**
  * 函    数：字符串比较（相等返回1）
  */
static uint8_t StrEq(const char *a, const char *b)
{
	while (*a != '\0' && *b != '\0')
	{
		if (*a != *b)
		{
			return 0;
		}
		a ++;
		b ++;
	}
	return (*a == *b) ? 1 : 0;
}

/**
  * 函    数：从一行里取出命令名（到空格为止，统一转大写）
  * 参    数：s 输入行，Out 输出缓冲区，Max 缓冲区大小
  */
static void PickCmd(const char *s, char *Out, uint8_t Max)
{
	uint8_t i = 0;
	
	while (*s != '\0' && *s != ' ' && i < (Max - 1))
	{
		Out[i] = ToUpperChar(*s);
		i ++;
		s ++;
	}
	Out[i] = '\0';
}

/**
  * 函    数：从一行里取出命令后面的数字（没有数字返回-1）
  * 说    明：先跳过命令名，再跳过空格，然后取连续的数字
  *           所以命令名里带数字也不会受影响，比如 "ESC1 30" 取到的是30
  */
static int32_t PickVal(const char *s)
{
	int32_t v = 0;
	uint8_t Found = 0;
	
	while (*s != '\0' && *s != ' ') { s ++; }		//跳过命令名
	while (*s == ' ') { s ++; }						//跳过空格
	while (*s >= '0' && *s <= '9')					//取数字
	{
		v = v * 10 + (*s - '0');
		s ++;
		Found = 1;
	}
	
	return (Found ? v : -1);
}

/**
  * 函    数：打印帮助
  */
static void PrintHelp(void)
{
	Serial_SendString("ESC   <0-100> : set both ESCs throttle\r\n");
	Serial_SendString("ESC1  <0-100> : set ESC1 (PB15) only\r\n");
	Serial_SendString("ESC2  <0-100> : set ESC2 (PA11) only\r\n");
	Serial_SendString("SRV   <0-180> : set both servos angle\r\n");
	Serial_SendString("SRV1  <0-180> : set SERVO1 (PA8) only\r\n");
	Serial_SendString("SRV2  <0-180> : set SERVO2 (PB14) only\r\n");
	Serial_SendString("STOP          : ESCs to 0%, servos to 90deg\r\n");
	Serial_SendString("HELP          : print this help\r\n");
}

/**
  * 函    数：打印当前输出状态
  */
static void PrintStatus(void)
{
	Serial_SendString("Now: ESC1=");
	Serial_SendNumber(CurEsc1);
	Serial_SendString("%  ESC2=");
	Serial_SendNumber(CurEsc2);
	Serial_SendString("%  SRV1=");
	Serial_SendNumber(CurSrv1);
	Serial_SendString("  SRV2=");
	Serial_SendNumber(CurSrv2);
	Serial_SendString("\r\n");
}

/**
  * 函    数：回到安全输出（电调0%，舵机中位）
  */
static void StopAll(void)
{
	CurEsc1 = 0;
	CurEsc2 = 0;
	CurSrv1 = 90;
	CurSrv2 = 90;
	PWM4_SetEscPulse(ESC_1, ESC_PULSE_MIN);
	PWM4_SetEscPulse(ESC_2, ESC_PULSE_MIN);
	PWM4_SetServoAngle(SERVO_1, 90.0f);
	PWM4_SetServoAngle(SERVO_2, 90.0f);
}

/**
  * 函    数：等一个字符（带超时）
  * 参    数：TimeoutMs 超时时间，单位ms
  * 参    数：RxChar 读到字符的输出位置
  * 返 回 值：1=读到一个字符，0=超时
  */
static uint8_t WaitChar(uint32_t TimeoutMs, char *RxChar)
{
	uint32_t Tick = TimeoutMs * (1000 / SERIALCMD_POLL_US);	//换算成轮询次数
	
	while (Tick > 0)
	{
		if (Serial_RxReady())
		{
			*RxChar = (char)Serial_ReceiveByte();
			return 1;
		}
		Delay_us(SERIALCMD_POLL_US);
		Tick --;
	}
	
	return 0;												//超时
}

/**
  * 函    数：读一整行命令
  * 参    数：无
  * 返 回 值：1=收到一行（内容放在LineBuf里），0=整体空闲超时
  * 说    明：1. 收到'\r'或'\n'就算一行结束（串口助手勾了"发送新行"时走这条）；
  *           2. 若串口助手不发换行符，则"行内静默超过SERIALCMD_CHAR_TIMEOUT_MS"
  *              也当作一行结束，所以不勾"发送新行"一样能正常执行；
  *           3. 连续SERIALCMD_IDLE_TIMEOUT_MS没收到任何数据，返回0
  */
static uint8_t ReadLine(void)
{
	uint8_t Len = 0;
	char c;
	uint32_t IdleMs = 0;
	
	for (;;)
	{
		if (WaitChar(SERIALCMD_CHAR_TIMEOUT_MS, &c) == 0)
		{
			if (Len > 0)
			{
				break;										//行内已有内容，认定这一行结束
			}
			
			IdleMs += SERIALCMD_CHAR_TIMEOUT_MS;
			if (IdleMs >= SERIALCMD_IDLE_TIMEOUT_MS)
			{
				return 0;									//整体空闲超时
			}
			continue;
		}
		
		IdleMs = 0;
		
		if ((c == '\r') || (c == '\n'))
		{
			if (Len > 0)
			{
				break;										//收到换行，完整一行（空行忽略）
			}
		}
		else if (Len < (SERIALCMD_MAX_LINE - 1))
		{
			LineBuf[Len] = c;
			Len ++;
		}
		/*超出长度的字符直接丢弃*/
	}
	
	LineBuf[Len] = '\0';
	Serial_SendString("\r\n");
	return 1;
}

/**
  * 函    数：解析并执行一行命令
  */
static void ExecCmd(char *Line)
{
	char Cmd[8];
	int32_t Val;
	
	PickCmd(Line, Cmd, sizeof(Cmd));
	Val = PickVal(Line);
	
	if (Cmd[0] == '\0')
	{
		return;											//空命令，什么都不做
	}
	
	/*帮助*/
	if (StrEq(Cmd, "HELP") || StrEq(Cmd, "?"))
	{
		PrintHelp();
		return;
	}
	
	/*全部回安全值*/
	if (StrEq(Cmd, "STOP"))
	{
		StopAll();
		PrintStatus();
		return;
	}
	
	/*电调油门*/
	if (StrEq(Cmd, "ESC") || StrEq(Cmd, "ESC1") || StrEq(Cmd, "ESC2"))
	{
		if ((Val < 0) || (Val > 100))
		{
			Serial_SendString("ERR: throttle must be 0-100\r\n");
			return;
		}
		if (StrEq(Cmd, "ESC") || StrEq(Cmd, "ESC1"))
		{
			CurEsc1 = Val;
			PWM4_SetEscThrottle(ESC_1, (float)Val);
		}
		if (StrEq(Cmd, "ESC") || StrEq(Cmd, "ESC2"))
		{
			CurEsc2 = Val;
			PWM4_SetEscThrottle(ESC_2, (float)Val);
		}
		PrintStatus();
		return;
	}
	
	/*舵机角度*/
	if (StrEq(Cmd, "SRV") || StrEq(Cmd, "SRV1") || StrEq(Cmd, "SRV2"))
	{
		if ((Val < 0) || (Val > 180))
		{
			Serial_SendString("ERR: angle must be 0-180\r\n");
			return;
		}
		if (StrEq(Cmd, "SRV") || StrEq(Cmd, "SRV1"))
		{
			CurSrv1 = Val;
			PWM4_SetServoAngle(SERVO_1, (float)Val);
		}
		if (StrEq(Cmd, "SRV") || StrEq(Cmd, "SRV2"))
		{
			CurSrv2 = Val;
			PWM4_SetServoAngle(SERVO_2, (float)Val);
		}
		PrintStatus();
		return;
	}
	
	Serial_SendString("ERR: unknown command, type HELP\r\n");
}

/**
  * 函    数：串口命令行主循环（一次性工具，由SERIAL_CMD_ENABLE控制开关）
  * 参    数：无
  * 返 回 值：无（正常情况下不会返回）
  * 说    明：1. 调用前需先执行PWM4_Init()；
  *          2. 会阻塞后续所有代码，属于调试模式，用完把开关改回0重新烧录；
  *          3. 做任何油门测试都必须先拆桨
  */
void SerialCmd_Start(void)
{
	Serial_Init();
	StopAll();											//上电先保证安全输出
	
	Serial_SendString("\r\n");
	Serial_SendString("===== Output Test Console =====\r\n");
	Serial_SendString("UART: USART1  PA9(TX)/PA10(RX)  115200-8-N-1\r\n");
	Serial_SendString("WARN: REMOVE PROPELLERS FIRST!\r\n");
	PrintHelp();
	PrintStatus();
	
	for (;;)
	{
		Serial_SendString("cmd> ");
		
		if (ReadLine() == 0)
		{
			/*超时：长时间没命令，强制把电调回零，防止意外一直转*/
			CurEsc1 = 0;
			CurEsc2 = 0;
			PWM4_SetEscPulse(ESC_1, ESC_PULSE_MIN);
			PWM4_SetEscPulse(ESC_2, ESC_PULSE_MIN);
			Serial_SendString("[IDLE] no command for 10s, ESCs forced to 0%\r\n");
			PrintStatus();
			continue;
		}
		
		ExecCmd(LineBuf);
	}
}

#else

/*开关关闭时提供空实现，避免链接报错*/
void SerialCmd_Start(void)
{
}

#endif
