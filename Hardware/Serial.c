#include "stm32f10x.h"                  // Device header
#include "Serial.h"

/*本文件为USART1串口驱动，引脚分配：TX -> PA9，RX -> PA10*/

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：USART1，115200-8-N-1，收发都使能（本工程目前只用发送）
  */
void Serial_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);	//开启USART1的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA的时钟
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;			//TX：复用推挽输出
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;	//RX：浮空输入
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/*USART初始化*/
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;							//波特率115200
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;	//无硬件流控
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;			//收发模式
	USART_InitStructure.USART_Parity = USART_Parity_No;						//无校验
	USART_InitStructure.USART_StopBits = USART_StopBits_1;					//1位停止位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;				//8位数据位
	USART_Init(USART1, &USART_InitStructure);
	
	/*USART使能*/
	USART_Cmd(USART1, ENABLE);
}

/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//等待发送数据寄存器空
}

/**
  * 函    数：判断串口有没有收到新数据（非阻塞）
  * 参    数：无
  * 返 回 值：1=有数据可读，0=没有
  */
uint8_t Serial_RxReady(void)
{
	return (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET) ? 1 : 0;
}

/**
  * 函    数：从串口读走一个字节（调用前请先用Serial_RxReady()确认有数据）
  * 参    数：无
  * 返 回 值：读到的字节
  */
uint8_t Serial_ReceiveByte(void)
{
	return (uint8_t)USART_ReceiveData(USART1);
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送的字符串（以'\0'结尾）
  * 返 回 值：无
  */
void Serial_SendString(const char *String)
{
	uint16_t i;
	for (i = 0; String[i] != '\0'; i ++)
	{
		Serial_SendByte(String[i]);
	}
}

/**
  * 函    数：串口发送一个有符号十进制整数
  * 参    数：Number 要发送的整数，范围：-2147483648~2147483647
  * 返 回 值：无
  */
void Serial_SendNumber(int32_t Number)
{
	uint8_t Buf[12];						//int32最多10位数字，留够余量
	uint8_t i = 0;
	uint32_t Abs;
	
	if (Number < 0)
	{
		Serial_SendByte('-');
		Abs = (uint32_t)(-Number);
	}
	else
	{
		Abs = (uint32_t)Number;
	}
	
	do
	{
		Buf[i ++] = (uint8_t)(Abs % 10) + '0';	//取最低位，先存的是个位
		Abs /= 10;
	} while ((Abs > 0) && (i < sizeof(Buf)));
	
	while (i > 0)
	{
		Serial_SendByte(Buf[--i]);				//倒序发送，先发高位
	}
}
