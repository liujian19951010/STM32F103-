#ifndef __BMP280_H
#define __BMP280_H

#include <stdint.h>

/*基于软件I2C（SoftI2C，SCL->PA4，SDA->PA5）的BMP280气压计驱动*/

/*模块是否在线标志，初始化时通过芯片ID判断：1=在线，0=没检测到模块*/
extern uint8_t BMP280_Online;

/*高度换算的参考气压，单位：Pa；默认101325Pa（标准海平面气压）*/
extern uint32_t AltitudeRefPressure;

/*气压计初始化：复位、读取校准参数、配置连续测量模式*/
void BMP280_Init(void);

/*读取芯片ID：BMP280为0x58，BME280为0x60（本驱动读温度、气压，两者通用）*/
uint8_t BMP280_GetID(void);

/*读取温度、气压（内部已完成校准补偿）
  参    数：Temperature 温度，单位：0.01℃（如2536表示25.36℃）
  参    数：Pressure 气压，单位：Pa（如101325表示1013.25hPa）
  返 回 值：0=读取失败（模块没接好或未初始化成功），1=成功*/
uint8_t BMP280_GetData(int32_t *Temperature, uint32_t *Pressure);

/*设置高度换算的参考气压：传当地实测气压则得到相对高度（零点在开机位置），
  不设置时参考气压为101325Pa，得到的是海拔高度*/
void BMP280_SetAltitudeRef(uint32_t Pressure);

/*由气压换算海拔高度（标准大气公式，按海平面15℃），单位：米（可能为负值）*/
float BMP280_GetAltitude(uint32_t Pressure);

/*由气压和实测温度换算海拔高度（温压补偿公式，精度更高，推荐使用），单位：米*/
float BMP280_GetAltitudeByTemp(uint32_t Pressure, int32_t Temperature);

/*一阶低通滤波后的高度，单位：米，可在Debug窗口中观察*/
extern float AltitudeFiltered;

/*对高度做一阶低通滤波，让读数不跳；输入为BMP280_GetAltitudeByTemp的输出，返回滤波后的高度*/
float BMP280_FilterAltitude(float Altitude);

#endif
