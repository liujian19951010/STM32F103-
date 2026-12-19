#ifndef __MPU6050I2C_H
#define __MPU6050I2C_H

#include <stdint.h>

/*陀螺仪（MPU6050）专用软件模拟I2C，引脚分配：SCL -> PA6，SDA -> PA7
  说明：MPU6050原来走的是硬件I2C2（PB10/PB11），改成软件I2C后PB10/PB11就释放出来了；
        本工程另外两路软件I2C分别是 MyI2C（SCL->PB12，SDA->PB13，接QMC5883L）
        和 SoftI2C（SCL->PA4，SDA->PA5，接BMP280），三路引脚互不相同、互不影响*/

void MPU6050I2C_Init(void);
void MPU6050I2C_Start(void);
void MPU6050I2C_Stop(void);
void MPU6050I2C_SendByte(uint8_t Byte);
uint8_t MPU6050I2C_ReceiveByte(void);
void MPU6050I2C_SendAck(uint8_t AckBit);
uint8_t MPU6050I2C_ReceiveAck(void);

#endif
