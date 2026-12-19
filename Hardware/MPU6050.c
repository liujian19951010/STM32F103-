#include "stm32f10x.h"                  // Device header
#include "MPU6050I2C.h"
#include "MPU6050_Reg.h"

#define MPU6050_ADDRESS		0xD0		//MPU6050的I2C从机地址（8位写地址，7位地址是0x68）

/*说明：本模块原来用硬件I2C2（PB10/PB11），现改为软件模拟I2C，
        引脚为 SCL->PA6、SDA->PA7（见MPU6050I2C.c），PB10/PB11因此被释放*/

/**
  * 函    数：MPU6050写寄存器
  * 参    数：RegAddress 寄存器地址，范围：参考MPU6050手册的寄存器描述
  * 参    数：Data 要写入寄存器的数据，范围：0x00~0xFF
  * 返 回 值：无
  */
void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	MPU6050I2C_Start();									//起始条件
	MPU6050I2C_SendByte(MPU6050_ADDRESS);				//发送从机地址，方向为写
	MPU6050I2C_ReceiveAck();							//接收应答
	MPU6050I2C_SendByte(RegAddress);					//发送寄存器地址
	MPU6050I2C_ReceiveAck();							//接收应答
	MPU6050I2C_SendByte(Data);							//发送数据
	MPU6050I2C_ReceiveAck();							//接收应答
	MPU6050I2C_Stop();									//终止条件
}

/**
  * 函    数：MPU6050读寄存器
  * 参    数：RegAddress 寄存器地址，范围：0x00~0xFF
  * 返 回 值：读取寄存器的数据
  */
uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;
	
	MPU6050I2C_Start();									//起始条件
	MPU6050I2C_SendByte(MPU6050_ADDRESS);				//发送从机地址，方向为写
	MPU6050I2C_ReceiveAck();							//接收应答
	MPU6050I2C_SendByte(RegAddress);					//发送要读取的寄存器地址
	MPU6050I2C_ReceiveAck();							//接收应答
	
	MPU6050I2C_Start();									//重复起始条件
	MPU6050I2C_SendByte(MPU6050_ADDRESS | 0x01);		//发送从机地址，方向为读
	MPU6050I2C_ReceiveAck();							//接收应答
	Data = MPU6050I2C_ReceiveByte();					//接收一个字节数据
	MPU6050I2C_SendAck(1);								//发送非应答，表示读取结束
	MPU6050I2C_Stop();									//终止条件
	
	return Data;
}

/**
  * 函    数：MPU6050初始化
  * 参    数：无
  * 返 回 值：无
  */
void MPU6050_Init(void)
{
	/*引脚初始化：软件I2C，SCL->PA6，SDA->PA7*/
	MPU6050I2C_Init();
	
	/*MPU6050寄存器初始化，需要对照MPU6050手册的寄存器描述配置，此处仅配置了部分重要的寄存器*/
	MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);				//电源管理寄存器1，取消睡眠模式，选择时钟源为X轴陀螺仪
	MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);				//电源管理寄存器2，保持默认值0，所有轴均不待机
	MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x09);				//采样率分频寄存器，配置采样率
	MPU6050_WriteReg(MPU6050_CONFIG, 0x06);					//配置寄存器，配置DLPF
	MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);			//陀螺仪配置寄存器，选择满量程为±2000°/s
	MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x18);			//加速度计配置寄存器，选择满量程为±16g
}

/**
  * 函    数：MPU6050获取ID号
  * 参    数：无
  * 返 回 值：MPU6050的ID号
  */
uint8_t MPU6050_GetID(void)
{
	return MPU6050_ReadReg(MPU6050_WHO_AM_I);		//返回WHO_AM_I寄存器的值
}

/**
  * 函    数：MPU6050获取数据（连续读取，速度最快）
  * 参    数：AccX AccY AccZ 加速度计X、Y、Z轴的数据，使用输出参数的形式返回，范围：-32768~32767
  * 参    数：GyroX GyroY GyroZ 陀螺仪X、Y、Z轴的数据，使用输出参数的形式返回，范围：-32768~32767
  * 返 回 值：无
  * 说    明：从ACCEL_XOUT_H开始连续读取14个字节（加速度6字节+温度2字节+陀螺仪6字节），
  *           整块数据只用一次I2C传输读完，比逐寄存器读取快十几倍
  */
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ, 
						int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t Data[14];									//连续读取的数据缓冲区
	uint8_t i;
	
	MPU6050I2C_Start();									//起始条件
	MPU6050I2C_SendByte(MPU6050_ADDRESS);				//发送从机地址，方向为写
	MPU6050I2C_ReceiveAck();							//接收应答
	MPU6050I2C_SendByte(MPU6050_ACCEL_XOUT_H);			//发送首地址，从加速度计X轴高8位开始读
	MPU6050I2C_ReceiveAck();							//接收应答
	
	MPU6050I2C_Start();									//重复起始条件
	MPU6050I2C_SendByte(MPU6050_ADDRESS | 0x01);		//发送从机地址，方向为读
	MPU6050I2C_ReceiveAck();							//接收应答
	
	for (i = 0; i < 14; i ++)
	{
		Data[i] = MPU6050I2C_ReceiveByte();				//接收一个字节
		if (i == 13)
		{
			MPU6050I2C_SendAck(1);						//最后一个字节后发送非应答
		}
		else
		{
			MPU6050I2C_SendAck(0);						//其余字节发送应答
		}
	}
	MPU6050I2C_Stop();									//终止条件
	
	/*数据拼接，通过输出参数返回（Data[6]、Data[7]为温度，此处不使用）*/
	*AccX  = (int16_t)((Data[0]  << 8) | Data[1]);
	*AccY  = (int16_t)((Data[2]  << 8) | Data[3]);
	*AccZ  = (int16_t)((Data[4]  << 8) | Data[5]);
	*GyroX = (int16_t)((Data[8]  << 8) | Data[9]);
	*GyroY = (int16_t)((Data[10] << 8) | Data[11]);
	*GyroZ = (int16_t)((Data[12] << 8) | Data[13]);
}
