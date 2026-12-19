#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include <stdint.h>

/*姿态角，单位：度（°）
  在Debug的Watch窗口中直接观察这三个全局变量即可，不通过OLED显示*/
extern float Pitch;		//俯仰角，抬头为正
extern float Roll;		//横滚角，右侧倾斜为正
extern float Yaw;		//偏航角，陀螺仪Z轴积分 + 磁力计修正；已传入磁航向时即为绝对航向角（-180°~180°）

/*校准后的机体角速度，单位：°/s，符号与上面的角度一致（用于串级PID的内环）
  GyroRateY与Pitch方向一致，GyroRateX与Roll方向一致，GyroRateZ与Yaw方向一致*/
extern float GyroRateX;		//横滚角速度
extern float GyroRateY;		//俯仰角速度
extern float GyroRateZ;		//偏航角速度

/*姿态解算初始化，内部完成陀螺仪和加速度计零偏校准
  注意：调用时需将模块水平静止放置，否则俯仰、横滚会有固定偏差*/
void Attitude_Init(void);

/*读取MPU6050并解算姿态角，内部会自行读取一次I2C*/
void Attitude_Update(float dt);

/*用已知的MPU6050原始数据解算姿态角，适用于主循环已经读取过原始数据的情况（推荐使用）*/
void Attitude_UpdateData(int16_t AX, int16_t AY, int16_t AZ,
							int16_t GX, int16_t GY, int16_t GZ, float dt);

/*传入磁力计航向角（0~360°），用磁力计修正偏航角的积分漂移
  每个主循环调用一次；磁罗盘未校准好或有强磁干扰时不要调用*/
void Attitude_SetMagHeading(float Heading);

uint8_t Attitude_Get(float *PitchOut, float *RollOut, float *YawOut);

#endif
