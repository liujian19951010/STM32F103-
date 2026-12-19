#ifndef __SOFTI2C_H
#define __SOFTI2C_H

#include <stdint.h>

/*软件模拟I2C，引脚分配：SCL -> PB0，SDA -> PB1，用于连接BMP280气压计
  （另一路软件I2C为MyI2C，SCL->PB12、SDA->PB13，用于连接QMC5883L，两者互不影响）*/

void SoftI2C_Init(void);
void SoftI2C_Start(void);
void SoftI2C_Stop(void);
void SoftI2C_SendByte(uint8_t Byte);
uint8_t SoftI2C_ReceiveByte(void);
void SoftI2C_SendAck(uint8_t AckBit);
uint8_t SoftI2C_ReceiveAck(void);

#endif
