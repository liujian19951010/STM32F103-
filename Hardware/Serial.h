#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdint.h>

/*串口（USART1）：TX -> PA9，RX -> PA10
  参数：115200-8-N-1（8位数据、无校验、1位停止）
  用途：把校准等模式的进度信息打印到电脑串口助手

  说明：本工程没有启用MicroLib，而且printf重定向在标准库下还需要额外处理，
        所以这里不提供printf，用下面几个接口自己拼字符串即可
        （工程里另外用到USART2的PA2/PA3是超声波，USART3的PB10/PB11已释放，
          PA9/PA10之前一直是空闲的）*/

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendString(const char *String);
void Serial_SendNumber(int32_t Number);

/*接收：先用Serial_RxReady()判断有没有新数据，再用Serial_ReceiveByte()读走一个字节*/
uint8_t Serial_RxReady(void);
uint8_t Serial_ReceiveByte(void);

#endif
