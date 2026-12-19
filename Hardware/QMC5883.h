#ifndef __QMC5883_H
#define __QMC5883_H

#include <stdint.h>

/*基于软件I2C（MyI2C，SCL->PB12，SDA->PB13）的QMC5883L三轴磁罗盘驱动*/

/*硬磁零偏（校准结果），单位：LSB，可在Debug窗口中观察*/
extern int16_t MagOffsetX;
extern int16_t MagOffsetY;
extern int16_t MagOffsetZ;

/*校准是否有效，1=已校准（数据已扣除零偏），0=未校准*/
extern uint8_t MagCalibrated;

/*滤波后的磁场模长（诊断用），单位：LSB。
  ±8G量程约3000LSB/Gauss，地磁约0.5Gauss -> 正常约1500LSB。
  明显偏大说明硬磁零偏没扣干净（MagCalibrated=0）或附近有磁铁/电机/大电流线。*/
extern float MagFieldStrength;

/*校准进度（调试用）：上电校准期间从0累加到QMC5883_CALIB_TIMES(700)，Watch窗口直接看。
  数值含义：已完成的采样次数；看到它到700即代表校准结束，可以停止转动模块。*/
extern uint16_t QMC5883_CalibCount;

/*撕裂重读次数（调试用）：每重读一次加1。
  观察方法：静止放置时看这个数是否会持续快速增长。
  增长很快 -> 读取经常撞上芯片刷新时刻（撕裂），跳变主要来自这里；
  几乎不增长但MX/MY/MZ仍乱跳 -> 不是撕裂，要查电源干扰/上拉电阻/附近磁铁。*/
extern uint32_t QMC5883_RetryCount;

void QMC5883_Init(void);
void QMC5883_GetData(int16_t *MagX, int16_t *MagY, int16_t *MagZ);
uint8_t QMC5883_GetStatus(void);

/*磁罗盘校准：阻塞式，调用后需缓慢转动模块，约十几秒完成*/
void QMC5883_Calibrate(void);

/*分步校准：适合在校准期间刷新OLED显示进度
  用法：QMC5883_CalibStart(); 之后循环调用QMC5883_CalibUpdate()，
        返回剩余采样次数，返回0表示校准完成（零偏已自动生效）*/
void QMC5883_CalibStart(void);
uint16_t QMC5883_CalibUpdate(void);

/*手动设置硬磁零偏，用于把校准结果写死，省去每次上电校准*/
void QMC5883_SetOffset(int16_t OffX, int16_t OffY, int16_t OffZ);

/*读取磁罗盘并解算航向角，Pitch、Roll为俯仰角、横滚角（单位：度），水平放置时传0*/
float QMC5883_GetHeading(float Pitch, float Roll);

/*由已知的磁罗盘数据解算航向角，避免重复读取I2C*/
float QMC5883_GetHeadingFromData(int16_t MagX, int16_t MagY, int16_t MagZ, float Pitch, float Roll);

/*==================== 上电自检（调试用）====================
  在QMC5883_Init()之后调用一次，结果放在下面这些全局变量里，
  直接在Keil的Watch窗口观察，用来判断"软件I2C到底通没通"：
    QMC5883_ST_Ctrl1 == 0x11  -> I2C通信正常（能读回刚写进去的值）
    QMC5883_ST_Ctrl1 == 0xFF  -> 器件没应答（接线/供电/上拉电阻问题）
    QMC5883_ST_Ctrl1 == 0x00  -> 总线被拉低或器件异常
    QMC5883_ST_Status bit0=1  -> 数据就绪(DRDY)
    QMC5883_ST_X/Y/Z          -> 原始三轴数据（未扣零偏），应与MX/MY/MZ趋势一致
  ==========================================================*/
extern uint8_t QMC5883_ST_Ctrl1;	//回读控制寄存器1（初始化时写入的是0x1D）
extern uint8_t QMC5883_ST_Status;	//回读状态寄存器
extern int16_t QMC5883_ST_X;		//原始X轴
extern int16_t QMC5883_ST_Y;		//原始Y轴
extern int16_t QMC5883_ST_Z;		//原始Z轴

void QMC5883_SelfTest(void);

/*==================== 软件I2C总线扫描（调试用）====================
  扫描 PB12/PB13 上所有7位从机地址，结果在 QMC5883_ScanHit[] / QMC5883_ScanCount：
    QMC5883_ScanCount == 0        -> 总线上没有器件（接线/供电/共地/上拉问题）
    QMC5883_ScanHit[0] == 0x0D    -> 正常，就是QMC5883L
    QMC5883_ScanHit[0] == 0x2C    -> 模块装的是QMC5883P（不是L），地址/寄存器都不同
  ==============================================================*/
extern uint8_t QMC5883_ScanHit[16];	//有应答的7位器件地址
extern uint8_t QMC5883_ScanCount;	//扫描到的器件数量

void QMC5883_BusScan(void);

#endif
