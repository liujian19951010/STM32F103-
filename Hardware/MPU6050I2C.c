#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "MPU6050I2C.h"

/*引脚配置层*/
/*本文件为软件模拟I2C，引脚分配：SCL -> PA6，SDA -> PA7，用于连接MPU6050陀螺仪*/

/**
  * 函    数：I2C写SCL引脚电平
  * 参    数：BitValue 协议层传入的当前需要写入SCL的电平，范围0~1
  * 返 回 值：无
  */
void MPU6050I2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOA, GPIO_Pin_6, (BitAction)BitValue);		//根据BitValue，设置SCL引脚的电平
	Delay_us(2);												//延时2us，把SCL限制在约150kHz以内，保证时序可靠
}

/**
  * 函    数：I2C写SDA引脚电平
  * 参    数：BitValue 协议层传入的当前需要写入SDA的电平，范围0~1
  * 返 回 值：无
  */
void MPU6050I2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOA, GPIO_Pin_7, (BitAction)BitValue);		//根据BitValue，设置SDA引脚的电平
	Delay_us(2);												//延时2us，把SCL限制在约150kHz以内，保证时序可靠
}

/**
  * 函    数：I2C读SDA引脚电平
  * 参    数：无
  * 返 回 值：当前SDA的电平，范围0~1
  */
uint8_t MPU6050I2C_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_7);		//读取SDA电平
	Delay_us(2);												//延时2us，把SCL限制在约150kHz以内，保证时序可靠
	return BitValue;											//返回SDA电平
}

/**
  * 函    数：I2C初始化
  * 参    数：无
  * 返 回 值：无
  */
void MPU6050I2C_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA的时钟
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//将PA6和PA7引脚初始化为开漏输出
	
	/*设置默认电平*/
	GPIO_SetBits(GPIOA, GPIO_Pin_6 | GPIO_Pin_7);			//设置PA6和PA7引脚初始化后默认为高电平（释放总线状态）
}

/*协议层*/

/**
  * 函    数：I2C起始
  * 参    数：无
  * 返 回 值：无
  */
void MPU6050I2C_Start(void)
{
	MPU6050I2C_W_SDA(1);						//释放SDA，确保SDA为高电平
	MPU6050I2C_W_SCL(1);						//释放SCL，确保SCL为高电平
	MPU6050I2C_W_SDA(0);						//在SCL高电平期间，拉低SDA，产生起始信号
	MPU6050I2C_W_SCL(0);						//起始后把SCL也拉低，即为了占用总线，也为了方便总线时序的拼接
}

/**
  * 函    数：I2C终止
  * 参    数：无
  * 返 回 值：无
  */
void MPU6050I2C_Stop(void)
{
	MPU6050I2C_W_SDA(0);						//拉低SDA，确保SDA为低电平
	MPU6050I2C_W_SCL(1);						//释放SCL，使SCL呈现高电平
	MPU6050I2C_W_SDA(1);						//在SCL高电平期间，释放SDA，产生终止信号
}

/**
  * 函    数：I2C发送一个字节
  * 参    数：Byte 要发送的一个字节数据，范围：0x00~0xFF
  * 返 回 值：无
  */
void MPU6050I2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)							//循环8次，主机依次发送数据的每一位
	{
		MPU6050I2C_W_SDA(!!(Byte & (0x80 >> i)));		//使用掩码的方式取出Byte的指定一位数据并写入到SDA线
		MPU6050I2C_W_SCL(1);							//释放SCL，从机在SCL高电平期间读取SDA
		MPU6050I2C_W_SCL(0);							//拉低SCL，主机开始发送下一位数据
	}
}

/**
  * 函    数：I2C接收一个字节
  * 参    数：无
  * 返 回 值：接收到的一个字节数据，范围：0x00~0xFF
  */
uint8_t MPU6050I2C_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;								//定义接收的数据，并赋初值0x00，此处必须赋初值0x00，后面会用到
	MPU6050I2C_W_SDA(1);								//接收前，主机先确保释放SDA，避免干扰从机的数据发送
	for (i = 0; i < 8; i ++)							//循环8次，主机依次接收数据的每一位
	{
		MPU6050I2C_W_SCL(1);							//释放SCL，主机在SCL高电平期间读取SDA
		if (MPU6050I2C_R_SDA()){Byte |= (0x80 >> i);}	//读取SDA数据，并存储到Byte变量
		MPU6050I2C_W_SCL(0);							//拉低SCL，从机在SCL低电平期间写入SDA
	}
	return Byte;										//返回接收到的一个字节数据
}

/**
  * 函    数：I2C发送应答位
  * 参    数：AckBit 要发送的应答位，范围：0~1，0表示应答，1表示非应答
  * 返 回 值：无
  */
void MPU6050I2C_SendAck(uint8_t AckBit)
{
	MPU6050I2C_W_SDA(AckBit);						//主机把应答位数据放到SDA线
	MPU6050I2C_W_SCL(1);							//释放SCL，从机在SCL高电平期间，读取应答位
	MPU6050I2C_W_SCL(0);							//拉低SCL，开始下一个时序模块
}

/**
  * 函    数：I2C接收应答位
  * 参    数：无
  * 返 回 值：接收到的应答位，范围：0~1，0表示应答，1表示非应答
  */
uint8_t MPU6050I2C_ReceiveAck(void)
{
	uint8_t AckBit;									//定义应答位变量
	MPU6050I2C_W_SDA(1);							//接收前，主机先确保释放SDA，避免干扰从机的数据发送
	MPU6050I2C_W_SCL(1);							//释放SCL，主机在SCL高电平期间读取SDA
	AckBit = MPU6050I2C_R_SDA();					//将应答位存储到变量里
	MPU6050I2C_W_SCL(0);							//拉低SCL，开始下一个时序模块
	return AckBit;									//返回应答位变量
}
