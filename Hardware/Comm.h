#ifndef __COMM_H
#define __COMM_H

#include <stdint.h>

/*==================== 串口通讯协议（与上位机 drone_gcs_serial.py 一致） ====================
  物理层：USART1，TX->PA9，RX->PA10，115200-8-N-1
  帧格式：
      帧头 0xAA 0x55 | 命令 1字节 | 负载 N字节 | 校验 1字节 | 帧尾 0x55 0xAA
      校验 = (命令 + 负载所有字节) 之和 & 0xFF
  命令定义（与上位机 CMD_* 完全一致）：
      0x01 CONTROL     上位机->飞控  4×float32：pitch_set, roll_set, yaw_set, throttle
      0x02 STATUS      飞控->上位机  14×float32（见Comm_SendStatus）
      0x03 PID_SET     上位机->飞控  36×float32：6环×6参数
      0x04 PID_GET     飞控->上位机  36×float32：参数回读
      0x05 PID_REQ     上位机->飞控  0字节：请求回读参数
      0x06 INNER_DEBUG 上位机->飞控  3字节：pitch/roll/yaw 内环调试标志
      0x07 DIRECT_DEBUG 上位机->飞控 1字节：1=地面直控（绕过PID），0=退出
  ==========================================================================*/

/*初始化：配置USART1 + 收发缓冲 + 接收中断（会接管USART1，勿与Serial_Init同时使用）*/
void Comm_Init(void);

/*通讯处理：从接收缓冲取数据、解析帧并执行（建议每5ms调用一次）
  注意：不包含状态帧发送，状态帧由Comm_SendStatus定时发送*/
void Comm_Update(void);

/*发送一帧状态数据（14×float32，共62字节）
  调用周期由 main.c 里的 COMM_STATUS_PERIOD_MS 决定（当前200ms即5Hz）*/
void Comm_SendStatus(void);

/*==================== 调试/自检接口 ====================*/

/*以阻塞方式直接发送一个ASCII字符串（不经过环形缓冲，调度器启动前也可用）
  用途：上电握手，快速判断 PA9(TX) 是否真的有波形输出*/
void Comm_SendString(const char *String);

/*上电握手：发一段ASCII提示 + 一帧状态帧（0x02）
  在 main() 里 Comm_Init() 之后调用即可，与RTOS是否启动无关*/
void Comm_BootMessage(void);

/*回路自检：把 PA9 与 PA10 用杜邦线短接后调用，
  发送 0x5A 并等待回读，返回 1=收发都正常，0=失败
  说明：仅用于排查硬件，正常使用不要短接PA9/PA10*/
uint8_t Comm_LoopbackTest(void);

/*回路自检结果，1=通过（可在Debug的Watch窗口直接观察）*/
extern uint8_t CommLoopbackOK;

/*把下面改成1：上电时在main里自动做一次回路自检（需先短接PA9/PA10）*/
#define COMM_LOOPBACK_TEST	0

/*==================== 调试计数器（在Keil的Watch窗口直接加这些名字即可）====================
  Comm_RxBytes       累计收到的原始字节（不涨=没收到任何数据）
  Comm_TxFrames      累计发出的帧数（不涨=发送侧没工作）
  Comm_RxFrames      累计解析成功的帧数（涨=帧格式正确）
  Comm_ControlFrames 累计收到的有效控制帧数（涨=上位机指令确实收到了）
  Comm_ErrorFrames   累计出错帧数（帧尾/校验错；涨=收到的数据被破坏）
  Comm_RxDrops       接收缓冲满而丢弃的字节数（>0 说明任务取字节不够快/帧太长）
  Comm_TxDrops       发送缓冲满而丢弃的字节数（>0 说明回包被整帧截断）
  ==========================================================================*/
extern volatile uint32_t Comm_RxBytes;
extern volatile uint32_t Comm_TxFrames;
extern volatile uint32_t Comm_RxFrames;
extern volatile uint32_t Comm_ControlFrames;
extern volatile uint32_t Comm_ErrorFrames;
extern volatile uint32_t Comm_RxDrops;
extern volatile uint32_t Comm_TxDrops;

#endif
