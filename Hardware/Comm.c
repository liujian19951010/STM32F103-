#include "stm32f10x.h"                  // Device header
#include <string.h>
#include "Comm.h"
#include "PID.h"
#include "Attitude.h"

/*==================== 协议常量（必须与上位机一致） ====================*/
#define COMM_HEAD0		0xAA		//帧头第1字节
#define COMM_HEAD1		0x55		//帧头第2字节
#define COMM_TAIL0		0x55		//帧尾第1字节
#define COMM_TAIL1		0xAA		//帧尾第2字节

#define COMM_CMD_CONTROL		0x01	//控制帧：4×float32
#define COMM_CMD_STATUS			0x02	//状态帧：14×float32
#define COMM_CMD_PID_SET		0x03	//PID参数下发：36×float32
#define COMM_CMD_PID_GET		0x04	//PID参数回读：36×float32
#define COMM_CMD_PID_REQ		0x05	//PID参数请求：0字节
#define COMM_CMD_INNER_DEBUG	0x06	//内环调试标志：3字节
#define COMM_CMD_DIRECT_DEBUG	0x07	//地面直控标志：1字节（1=启用，绕过PID）

#define COMM_FLOAT_NUM_CONTROL		4	//控制帧float数量
#define COMM_FLOAT_NUM_STATUS		14	//状态帧float数量
#define COMM_FLOAT_NUM_PID			(PID_RING_NUM * PID_FIELD_NUM)	//PID参数float数量=36
#define COMM_INNER_DEBUG_LEN		3	//内环标志字节数
#define COMM_DIRECT_DEBUG_LEN		1	//地面直控标志字节数

/*==================== 缓冲区配置 ====================*/
#define COMM_RX_BUF_SIZE	256		//接收环形缓冲（必须大于最大帧150字节，否则PID_SET会被ISR丢字节）
#define COMM_TX_BUF_SIZE	320		//发送环形缓冲（要能容纳150字节的PID回读帧）
#define COMM_RX_FRAME_SIZE	192		//接收组帧缓冲（最大帧长150字节）

/*==================== 接收/发送环形缓冲（中断与任务共享） ====================*/
static volatile uint8_t  RxBuf[COMM_RX_BUF_SIZE];
static volatile uint16_t RxHead = 0;	//中断写
static volatile uint16_t RxTail = 0;	//任务读

static volatile uint8_t  TxBuf[COMM_TX_BUF_SIZE];
static volatile uint16_t TxHead = 0;	//任务写
static volatile uint16_t TxTail = 0;	//中断读

/*==================== 接收组帧状态 ====================*/
static uint8_t  RxFrame[COMM_RX_FRAME_SIZE];
static uint16_t RxIndex = 0;
static uint16_t RxTotalLen = 0;

/*==================== 调试计数器（非static，可在Keil的Watch窗口直接观察）====================*/
volatile uint32_t Comm_RxBytes = 0;			/*累计收到的原始字节数（在接收中断里自增；一直不涨=根本没收到数据）*/
volatile uint32_t Comm_TxFrames = 0;		/*累计发出的帧数（一直不涨=发送侧没在工作）*/
volatile uint32_t Comm_RxFrames = 0;		/*累计解析成功的帧数（涨=收到的帧格式正确）*/
volatile uint32_t Comm_ControlFrames = 0;	/*累计收到的有效控制帧数（涨=上位机指令确实收到了）*/
volatile uint32_t Comm_ErrorFrames = 0;		/*累计出错帧数（帧尾/校验错；涨=收到的数据被破坏）*/
volatile uint32_t Comm_RxDrops = 0;			/*接收缓冲满而丢弃的字节数（涨=任务取字节太慢/帧太长）*/
volatile uint32_t Comm_TxDrops = 0;			/*发送缓冲满而丢弃的字节数（涨=回包被截断）*/

/*==================== 内部函数 ====================*/

/**
  * 函    数：按命令类型返回负载长度（字节），未知命令返回0xFFFF
  */
static uint16_t Comm_PayloadLen(uint8_t Cmd)
{
	switch (Cmd)
	{
		case COMM_CMD_CONTROL:     return COMM_FLOAT_NUM_CONTROL * 4;	//16
		case COMM_CMD_STATUS:      return COMM_FLOAT_NUM_STATUS * 4;	//56
		case COMM_CMD_PID_SET:     return COMM_FLOAT_NUM_PID * 4;		//144
		case COMM_CMD_PID_GET:     return COMM_FLOAT_NUM_PID * 4;		//144
		case COMM_CMD_PID_REQ:     return 0;
		case COMM_CMD_INNER_DEBUG: return COMM_INNER_DEBUG_LEN;			//3
		case COMM_CMD_DIRECT_DEBUG: return COMM_DIRECT_DEBUG_LEN;		//1
		default:                   return 0xFFFF;
	}
}

/**
  * 函    数：把float写入字节数组（小端序，与PC一致）
  */
static void Comm_PutFloat(uint8_t *p, float v)
{
	memcpy(p, &v, 4);
}

/**
  * 函    数：从字节数组读出float（小端序）
  */
static float Comm_GetFloat(const uint8_t *p)
{
	float v;
	memcpy(&v, p, 4);
	return v;
}

/**
  * 函    数：向发送环形缓冲写入一个字节（满则丢弃）
  */
static void Comm_TxPut(uint8_t b)
{
	uint16_t next = (uint16_t)((TxHead + 1) % COMM_TX_BUF_SIZE);
	if (next != TxTail)
	{
		TxBuf[TxHead] = b;
		TxHead = next;
	}
	else
	{
		Comm_TxDrops ++;					/*防御性计数：正常应由Comm_SendFrame整帧拦截*/
	}
}

/**
  * 函    数：发送一帧（自动组帧 + 计算校验 + 启动TXE中断搬运）
  */
static void Comm_SendFrame(uint8_t Cmd, const uint8_t *Payload, uint16_t Len)
{
	uint16_t i;
	uint8_t Chk = Cmd;
	uint16_t Used, Free, Need;

	/*整帧原子入队：空间不足时整帧丢弃，绝不能只发出半帧（否则上位机校验/帧尾必错）*/
	Need = (uint16_t)(Len + 6);				/*帧头2 + 命令1 + 负载Len + 校验1 + 帧尾2*/
	Used = (uint16_t)((TxHead + COMM_TX_BUF_SIZE - TxTail) % COMM_TX_BUF_SIZE);
	Free = (uint16_t)(COMM_TX_BUF_SIZE - 1 - Used);	/*留1个槽位区分满/空*/
	if (Free < Need)
	{
		Comm_TxDrops += Need;
		return;
	}

	Comm_TxPut(COMM_HEAD0);
	Comm_TxPut(COMM_HEAD1);
	Comm_TxPut(Cmd);

	for (i = 0; i < Len; i++)
	{
		Comm_TxPut(Payload[i]);
		Chk = (uint8_t)(Chk + Payload[i]);
	}

	Comm_TxPut(Chk);
	Comm_TxPut(COMM_TAIL0);
	Comm_TxPut(COMM_TAIL1);

	/*使能发送空中断，由USART1_IRQHandler把数据搬出去*/
	USART_ITConfig(USART1, USART_IT_TXE, ENABLE);

	Comm_TxFrames ++;						/*发出帧数计数*/
}

/**
  * 函    数：处理一条完整帧（校验已通过）
  */
static void Comm_Dispatch(uint8_t Cmd, const uint8_t *Payload, uint16_t Len)
{
	uint8_t i;

	switch (Cmd)
	{
		case COMM_CMD_CONTROL:						/*上位机控制指令*/
			if (Len == COMM_FLOAT_NUM_CONTROL * 4)
			{
				float PitchSet = Comm_GetFloat(Payload + 0);
				float RollSet  = Comm_GetFloat(Payload + 4);
				float YawSet   = Comm_GetFloat(Payload + 8);
				float Throttle = Comm_GetFloat(Payload + 12);
				PID_SetTarget(PitchSet, RollSet, YawSet, Throttle);
				Comm_ControlFrames ++;				/*收到有效控制帧计数*/
			}
			break;

		case COMM_CMD_PID_SET:						/*上位机下发PID参数*/
			if (Len == COMM_FLOAT_NUM_PID * 4)
			{
				for (i = 0; i < COMM_FLOAT_NUM_PID; i++)
				{
					PID_SetParam((uint8_t)(i / PID_FIELD_NUM),		/*环号*/
								 (uint8_t)(i % PID_FIELD_NUM),		/*字段*/
								 Comm_GetFloat(Payload + i * 4));
				}
				/*下发后立即回读一帧，上位机据此确认下发成功*/
				{
					uint8_t tx[COMM_FLOAT_NUM_PID * 4];
					for (i = 0; i < COMM_FLOAT_NUM_PID; i++)
					{
						Comm_PutFloat(&tx[i * 4],
									  PID_GetParam((uint8_t)(i / PID_FIELD_NUM),
												   (uint8_t)(i % PID_FIELD_NUM)));
					}
					Comm_SendFrame(COMM_CMD_PID_GET, tx, sizeof(tx));
				}
			}
			break;

		case COMM_CMD_PID_REQ:						/*上位机请求回读PID参数*/
			{
				uint8_t tx[COMM_FLOAT_NUM_PID * 4];
				for (i = 0; i < COMM_FLOAT_NUM_PID; i++)
				{
					Comm_PutFloat(&tx[i * 4],
								  PID_GetParam((uint8_t)(i / PID_FIELD_NUM),
											   (uint8_t)(i % PID_FIELD_NUM)));
				}
				Comm_SendFrame(COMM_CMD_PID_GET, tx, sizeof(tx));
			}
			break;

		case COMM_CMD_INNER_DEBUG:					/*内环调试标志*/
			if (Len == COMM_INNER_DEBUG_LEN)
			{
				PID_SetInnerDebug(Payload[0] ? 1 : 0, Payload[1] ? 1 : 0, Payload[2] ? 1 : 0);
			}
			break;

		case COMM_CMD_DIRECT_DEBUG:					/*地面直控标志（绕过PID）*/
			if (Len == COMM_DIRECT_DEBUG_LEN)
			{
				PID_SetDirectDebug(Payload[0] ? 1 : 0);
			}
			break;

		default:
			break;
	}
}

/**
  * 函    数：逐字节组帧解析（帧头对齐 + 长度判定 + 校验）
  */
static void Comm_ProcessByte(uint8_t b)
{
	uint16_t plen, i;
	uint8_t Chk;

	/*---- 帧头同步 ----*/
	if (RxIndex == 0)
	{
		if (b == COMM_HEAD0) { RxFrame[0] = b; RxIndex = 1; }
		return;
	}
	if (RxIndex == 1)
	{
		if (b == COMM_HEAD1)      { RxFrame[1] = b; RxIndex = 2; }
		else if (b == COMM_HEAD0) { RxIndex = 1; }		/*可能是连续0xAA，保持等待0x55*/
		else                      { RxIndex = 0; }
		return;
	}

	/*---- 收齐命令后确定整帧长度 ----*/
	if (RxIndex >= COMM_RX_FRAME_SIZE)
	{
		RxIndex = 0;
		return;
	}
	RxFrame[RxIndex++] = b;

	if (RxIndex == 3)
	{
		plen = Comm_PayloadLen(RxFrame[2]);
		if (plen == 0xFFFF)								/*未知命令，丢弃重新同步*/
		{
			RxIndex = 0;
			return;
		}
		RxTotalLen = (uint16_t)(2 + 1 + plen + 1 + 2);	/*帧头+命令+负载+校验+帧尾*/
	}

	if (RxIndex >= RxTotalLen)
	{
		plen = (uint16_t)(RxTotalLen - 6);

		/*校验帧尾*/
		if (RxFrame[RxTotalLen - 2] == COMM_TAIL0 && RxFrame[RxTotalLen - 1] == COMM_TAIL1)
		{
			/*校验和*/
			Chk = RxFrame[2];
			for (i = 0; i < plen; i++)
			{
				Chk = (uint8_t)(Chk + RxFrame[3 + i]);
			}
			if (Chk == RxFrame[3 + plen])
			{
				Comm_RxFrames ++;						/*解析成功帧数*/
				Comm_Dispatch(RxFrame[2], &RxFrame[3], plen);
			}
			else
			{
				Comm_ErrorFrames ++;					/*校验和错误*/
			}
		}
		else
		{
			Comm_ErrorFrames ++;						/*帧尾错误*/
		}
		RxIndex = 0;									/*一帧处理完，重新同步*/
	}
}

/*==================== 对外接口实现 ====================*/

/**
  * 函    数：通讯初始化
  * 说    明：配置USART1（PA9/PA10，115200）+ 接收/发送中断 + NVIC
  *           注意：本模块会接管USART1，不要与Serial_Init/ESCCalib/SerialCmd同时启用
  */
void Comm_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RxHead = RxTail = 0;
	TxHead = TxTail = 0;
	RxIndex = 0;
	RxTotalLen = 0;

	/*时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

	/*GPIO：PA9复用推挽(TX)，PA10浮空输入(RX)*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	/*USART：115200-8-N-1*/
	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART1, &USART_InitStructure);

	/*接收中断优先级：数值>=configMAX_SYSCALL_INTERRUPT_PRIORITY(16)对应的分组值即可；
	  本ISR不调用FreeRTOS API，取抢占优先级6（原始值96，>=16，安全）*/
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	/*使能接收中断；发送中断在需要发送时才打开（TXE为空会一直触发）*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
	USART_ITConfig(USART1, USART_IT_TXE, DISABLE);

	USART_Cmd(USART1, ENABLE);
}

/**
  * 函    数：通讯处理（任务中周期调用）
  * 说    明：把接收环形缓冲里的字节逐个取出组帧解析
  */
void Comm_Update(void)
{
	uint8_t b;

	while (RxTail != RxHead)
	{
		b = RxBuf[RxTail];
		RxTail = (uint16_t)((RxTail + 1) % COMM_RX_BUF_SIZE);
		Comm_ProcessByte(b);
	}
}

/**
  * 函    数：发送状态帧（14×float32）
  * 排列：pitch_set, pitch_angle, roll_set, roll_angle, yaw_set, yaw_angle, throttle,
  *       left_servo, right_servo, left_motor, right_motor, pitch_out, roll_out, reserved
  */
void Comm_SendStatus(void)
{
	uint8_t Payload[COMM_FLOAT_NUM_STATUS * 4];
	float PitchSet, RollSet, YawSet, Throttle;

	PID_GetTarget(&PitchSet, &RollSet, &YawSet, &Throttle);

	Comm_PutFloat(Payload + 0,  PitchSet);		/*俯仰期望*/
	Comm_PutFloat(Payload + 4,  Pitch);			/*俯仰实际*/
	Comm_PutFloat(Payload + 8,  RollSet);		/*横滚期望*/
	Comm_PutFloat(Payload + 12, Roll);			/*横滚实际*/
	Comm_PutFloat(Payload + 16, YawSet);		/*偏航期望（磁航向）*/
	Comm_PutFloat(Payload + 20, Yaw);			/*偏航实际（磁航向）*/
	Comm_PutFloat(Payload + 24, Throttle);		/*油门期望*/
	Comm_PutFloat(Payload + 28, ServoLeft);		/*左舵机偏转（度）*/
	Comm_PutFloat(Payload + 32, ServoRight);	/*右舵机偏转（度）*/
	Comm_PutFloat(Payload + 36, MotorLeft);		/*左电机油门（%）*/
	Comm_PutFloat(Payload + 40, MotorRight);	/*右电机油门（%）*/
	Comm_PutFloat(Payload + 44, PID_PitchOut);	/*俯仰环输出*/
	Comm_PutFloat(Payload + 48, PID_RollOut);	/*横滚环输出*/
	Comm_PutFloat(Payload + 52, 0.0f);			/*保留*/

	Comm_SendFrame(COMM_CMD_STATUS, Payload, sizeof(Payload));
}

/**
  * 函    数：USART1中断服务：接收入环形缓冲 + 发送搬运
  */
void USART1_IRQHandler(void)
{
	/*---- 接收 ----*/
	if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
	{
		uint8_t b = (uint8_t)USART_ReceiveData(USART1);
		uint16_t next = (uint16_t)((RxHead + 1) % COMM_RX_BUF_SIZE);
		if (next != RxTail)					/*缓冲未满则存入，满则丢弃*/
		{
			RxBuf[RxHead] = b;
			RxHead = next;
			Comm_RxBytes ++;				/*收到字节计数（Watch窗口看它是否在涨）*/
		}
		else
		{
			Comm_RxDrops ++;				/*接收缓冲满：这个字节真的丢了，Comm_RxBytes不会体现*/
		}
	}

	/*---- 发送 ----*/
	if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
	{
		if (TxTail != TxHead)
		{
			USART_SendData(USART1, TxBuf[TxTail]);
			TxTail = (uint16_t)((TxTail + 1) % COMM_TX_BUF_SIZE);
		}
		else
		{
			USART_ITConfig(USART1, USART_IT_TXE, DISABLE);	/*缓冲空，关闭发送中断*/
		}
	}
}

/*==================== 调试/自检接口实现 ====================*/

uint8_t CommLoopbackOK = 0;			/*回路自检结果，供Watch窗口观察*/

/**
  * 函    数：以阻塞方式直接发送一个ASCII字符串
  * 说    明：不走环形缓冲、不依赖中断和RTOS，调度器启动前也能用；
  *           用来单独验证 PA9(TX) 引脚有没有波形输出
  */
void Comm_SendString(const char *String)
{
	while (*String != '\0')
	{
		while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	/*等发送寄存器空*/
		USART_SendData(USART1, (uint8_t)(*String));
		String++;
	}
	/*等最后一个字节完全移位输出，否则调用后立刻复位/停止会截断*/
	while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
}

/**
  * 函    数：上电握手
  * 说    明：1. 先阻塞发一段ASCII提示——串口助手/上位机看到它，说明 Comm_Init()
  *              和 PA9 发送都正常，问题就出在RTOS任务或接收方向上；
  *           2. 再发一帧标准状态帧（0x02）——上位机曲线区域能显示一帧，说明帧协议也对；
  *           3. 本函数在调度器启动之前调用，与RTOS是否正常运行无关
  */
void Comm_BootMessage(void)
{
	Comm_SendString("\r\n");
	Comm_SendString("[FC-BOOT] Comm ready, USART1 PA9(TX)/PA10(RX) 115200-8-N-1\r\n");
	Comm_SendString("[FC-BOOT] if you can read this, TX(PA9) is OK\r\n");
	Comm_SendStatus();				/*再发一帧标准状态帧，方便上位机确认帧解析*/
}

/**
  * 函    数：回路自检（需把 PA9 与 PA10 用杜邦线短接）
  * 说    明：1. 暂时关闭接收中断，避免ISR把回环字节取走；
  *           2. 发送0x5A并等待回读，读到0x5A即认为收发通路都正常；
  *           3. 返回1=通过，0=失败；结果同时存入全局变量CommLoopbackOK
  */
uint8_t Comm_LoopbackTest(void)
{
	uint32_t Guard;
	uint8_t Result = 0;

	USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);		/*先关接收中断*/
	(void)USART_ReceiveData(USART1);					/*清一次RXNE*/

	USART_SendData(USART1, 0x5A);						/*发一个已知字节*/
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);

	for (Guard = 0; Guard < 1000000; Guard ++)			/*限时等待回环*/
	{
		if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
		{
			if ((uint8_t)USART_ReceiveData(USART1) == 0x5A)
			{
				Result = 1;
			}
			break;
		}
	}

	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);		/*恢复接收中断*/
	CommLoopbackOK = Result;

	return Result;
}
