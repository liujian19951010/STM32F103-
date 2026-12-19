#ifndef __GPS_H
#define __GPS_H

#include <stdint.h>

/*==================== 硬件连接 ====================
  USART3 默认复用（不需要AFIO重映射）：
      PB10 -> USART3_TX（飞控 -> GPS，可选，用于给GPS发配置命令）
      PB11 -> USART3_RX（GPS  -> 飞控，必须接，接收定位数据）

  接线必须交叉：
      GPS 模块的 TXD  ->  飞控 PB11
      GPS 模块的 RXD  ->  飞控 PB10（只用定位时可以悬空）
      GPS 模块的 GND  ->  飞控 GND（必须共地）
      GPS 模块的 VCC  ->  3.3V 或 5V（按模块要求，多数模块支持3.3~5V）

  协议：NMEA 0183 ASCII 句子，每行以 $ 开头、\r\n 结尾
       常见句子：$GxGGA(定位质量/卫星数/海拔)、$GxRMC(经纬度/速度/航向)
       本模块自动兼容 GP/GN/GL/BD 等任意 talker 前缀
  =================================================*/

/*==================== 波特率 ====================
  绝大多数GPS模块出厂默认 9600（NMEA标准速率）；
  部分模块（u-blox某些批次、部分国产模块）可能是 38400 或 115200。
  排查方法：看 Watch 窗口的 GPS_RxBytes
     一直不涨 -> 波特率不对或接线错（TX/RX没交叉、没共地）
     在涨但一直不定位 -> 波特率对但信号差（室内收不到星是正常的）*/
#define GPS_BAUDRATE			9600

/*==================== 定位状态（对应GGA的fix quality字段）====================*/
#define GPS_FIX_NONE			0		//未定位
#define GPS_FIX_GPS				1		//普通GPS定位
#define GPS_FIX_DGPS			2		//差分定位（精度更高）

/*==================== 解析结果（Watch窗口可直接观察）====================*/
extern uint8_t  GPS_Fix;			//定位状态：0=未定位 1=GPS 2=DGPS
extern uint8_t  GPS_Satellites;		//参与定位的卫星数（>=4才可能定位）
extern uint8_t  GPS_Valid;			//1=至少成功解析过一条GGA/RMC

extern float    GPS_Latitude;		//纬度，单位：度（北正南负，范围-90~90）
extern float    GPS_Longitude;		//经度，单位：度（东正西负，范围-180~180）
extern float    GPS_Altitude;		//海拔高度，单位：m（来自GGA）
extern float    GPS_Speed;			//地面速度，单位：m/s（来自RMC，已由节换算）
extern float    GPS_Course;			//航向角，单位：度（来自RMC，0=正北，顺时针增大）
extern float    GPS_Hdop;			//水平精度因子（<=2很好，>5较差）

/*==================== 调试计数（Watch窗口观察）====================
  GPS_RxBytes        累计收到的原始字节数
  GPS_Sentences      累计解析成功的NMEA语句数
  GPS_ChecksumError  累计校验和错误的语句数（一直涨说明波特率不准或干扰大）
  GPS_Overflow       累计环形缓冲溢出次数（涨说明处理太慢，需提高调用频率）
  =================================================================*/
extern volatile uint32_t GPS_RxBytes;
extern volatile uint32_t GPS_Sentences;
extern volatile uint32_t GPS_ChecksumError;
extern volatile uint32_t GPS_Overflow;

/*==================== 诊断（排查"有数据但没定位"用）====================
  GPS_GgaCount   累计收到的GGA语句数
                 【关键判断】GGA是唯一带定位质量和卫星数的语句：
                   在涨 -> 模块在正常工作，只是还没搜到星
                   不涨 -> 模块根本没在发GGA（只发了GSV等），需要配置模块

  GPS_RmcCount   累计收到的RMC语句数（带经纬度、速度、航向）

  GPS_LastGga    最后一条GGA的原文，在Watch窗口把变量左边的"+"展开就能看内容
                 典型内容：
                 $GNGGA,123456.00,3958.1234,N,11628.1234,E,1,08,0.95,52.3,M,0.0,M,,*6A
                                                    ↑  ↑
                                              定位质量  卫星数
                 定位质量：0=未定位 1=GPS定位 2=差分定位
                 所以"没定位"时这里一定是 ,0,00, ——看到这个就说明模块真的没搜到星

  GPS_LastGgaLen 最后一条GGA的长度（正常情况下应在60~80之间）
                 如果只有20~30，说明语句被截断了（波特率不准丢字节）
  ====================================================================*/
extern volatile uint32_t GPS_GgaCount;
extern volatile uint32_t GPS_RmcCount;
extern char    GPS_LastGga[90];
extern uint8_t GPS_LastGgaLen;

/*==================== 可见卫星数（判断天线好坏的唯一可靠指标）====================
  【注意区分两个"卫星数"】

  GPS_Satellites  来自GGA，含义是"参与定位的卫星数"。
                  模块没锁定时它一定是0，哪怕天上10颗星被它看到也是0。
                  => 这个值不能用来判断天线好坏！

  GPS_VisibleSats 来自$GxGSV，含义是"模块搜索到并解调出信号的卫星数"。
                  => 天线上电后几秒内就应该开始>0，且随着搜星逐渐增大。

  判断方法：
     GPS_VisibleSats 从0涨到3、5、8...  天线和视野正常，只是还没凑够4颗完成锁定
                                          （或者SNR太低），继续等或换更开阔的位置
     GPS_VisibleSats 长期死死为0        完全收不到任何卫星信号
                                          => 室内、天线没接、天线没供电、天线坏

  说明：模块若同时输出 $GPGSV/$GLGSV/$GBGSV/$GAGSV，本变量保留最后解析到
        的那一组的值（不是各星座总和），但只要 >0 就足以证明天线能看到卫星。
  ====================================================================*/
extern uint8_t  GPS_VisibleSats;

/*==================== 对外接口 ====================*/

/*初始化：配置USART3（PB10=TX/PB11=RX）+ 接收中断*/
void GPS_Init(void);

/*处理接收缓冲并解析NMEA语句
  建议在任务里每10~20ms调用一次（GPS每秒约输出几百字节，10ms一次足够）*/
void GPS_Update(void);

/*取定位结果，返回1=当前有有效定位，0=未定位
  Lat/Lon单位：度；Alt单位：m
  不需要的参数可以传NULL*/
uint8_t GPS_GetFix(float *Lat, float *Lon, float *Alt);

/*重新设置波特率（运行时切换用，会重新初始化USART3）
  用途：不确定模块波特率时，可以在主循环里依次尝试9600->38400->115200
  注意：调用本函数后建议等1秒再判断GPS_RxBytes是否增长*/
void GPS_SetBaudRate(uint32_t BaudRate);

#endif
