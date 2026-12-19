#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/*==================== 串级PID无人机飞控 ====================
  控制结构（角度外环 + 角速度内环，共 6 个串级PID环）：
      俯仰 Pitch：外环(期望角度 -> 期望角速度) -> 内环(期望角速度 -> 输出) -> 两个舵机一起动作
      横滚 Roll ：外环 -> 内环 -> 两个电机差速（一个加速一个减速）
      偏航 Yaw  ：外环(融合航向) -> 内环(陀螺角速度) -> 偏航混控（叠加到两个舵机做差动）
                  外环反馈用 Attitude 融合后的 Yaw（陀螺积分+磁罗盘互补滤波），
                  不要直接拿磁罗盘原始航向进 PID；内环反馈用 GyroRateZ
  传感器来源：
      姿态角 Pitch / Roll / Yaw 由 Attitude.c 解算（Yaw 由磁罗盘 QMC5883L 修正为绝对航向）
      角速度 GyroRateX / Y / Z 由 Attitude.c 提供，单位：°/s
  环编号（与上位机 drone_gcs_serial.py 的 PID_RING_ORDER 完全一致）：
      0 pitch_outer   1 pitch_inner
      2 roll_outer    3 roll_inner
      4 yaw_outer     5 yaw_inner
  每环参数（与上位机 PID_FIELD_ORDER 完全一致，共 6 个）：
      0 kp   1 ki   2 kd   3 err_low(误差死区下限)   4 err_high(误差死区上限)   5 integral_limit(积分限幅)
  ============================================================*/

#define PID_RING_NUM		6								//PID环数量
#define PID_FIELD_NUM		6								//每环参数数量
#define PID_PARAM_NUM		(PID_RING_NUM * PID_FIELD_NUM)	//参数总数，36

/*环编号*/
enum
{
	PID_PITCH_OUTER = 0,	//俯仰外环（角度环）
	PID_PITCH_INNER,		//俯仰内环（角速度环）
	PID_ROLL_OUTER,			//横滚外环
	PID_ROLL_INNER,			//横滚内环
	PID_YAW_OUTER,			//偏航外环
	PID_YAW_INNER			//偏航内环
};

/*参数下标*/
enum
{
	PID_FIELD_KP = 0,		//比例系数
	PID_FIELD_KI,			//积分系数
	PID_FIELD_KD,			//微分系数
	PID_FIELD_ERR_LOW,		//误差死区下限（负值），err在(err_low,err_high)内不响应
	PID_FIELD_ERR_HIGH,		//误差死区上限（正值）
	PID_FIELD_INTEGRAL_LIMIT//积分限幅（正值，积分被限制在±该值；为0表示不限幅）
};

/*==================== 对外接口 ====================*/

/*初始化：清零所有PID环，装入一组保守的默认参数*/
void PID_Init(void);

/*执行一次串级控制，并直接输出到PWM4（舵机 + 电调）
  dt：本次调用与上次的时间间隔，单位：秒（建议0.005，即200Hz）*/
void PID_Update(float dt);

/*设置控制目标（由通讯模块收到上位机指令后调用）
  PitchSet/RollSet/YawSet：期望姿态角，单位：度
  Throttle：期望油门，单位：%（0~100）
  说明：本函数同时刷新“指令有效时刻”，用于失控保护*/
void PID_SetTarget(float PitchSet, float RollSet, float YawSet, float Throttle);

/*读取当前控制目标*/
void PID_GetTarget(float *PitchSet, float *RollSet, float *YawSet, float *Throttle);

/*内环调试模式：对应轴为1时跳过外环角度环，目标值直接作为内环角速度目标（°/s）
  用于单独整定某个轴的内环*/
void PID_SetInnerDebug(uint8_t Pitch, uint8_t Roll, uint8_t Yaw);
void PID_GetInnerDebug(uint8_t *Pitch, uint8_t *Roll, uint8_t *Yaw);

/*地面直控模式：由上位机显式开启/关闭，绕过PID直接把角度指令映射为舵机偏转。
  仅用于地面调试；1=启用，0=退出（退出后恢复PID/无油门直控判断）*/
void PID_SetDirectDebug(uint8_t Flag);
uint8_t PID_GetDirectDebug(void);

/*按环号/参数下标读写PID参数（通讯模块下发与回读用）
  返回：1 成功，0 下标越界*/
uint8_t PID_SetParam(uint8_t Ring, uint8_t Field, float Value);
float PID_GetParam(uint8_t Ring, uint8_t Field);

/*清零所有积分与微分历史（重新起飞前调用，避免旧积分造成冲击）*/
void PID_Reset(void);

/*把偏航期望角同步为当前航向（开机第一次拿到磁航向时调用，
  让偏航环误差瞬间归零、不再输出）
  说明：调用者应保证此时 Attitude 模块的 Yaw 已是有效航向角*/
void PID_SyncYawToCurrent(void);

/*==================== 供外部观察的控制量 ====================*/
extern float PID_PitchSet;	//俯仰期望角（度）
extern float PID_RollSet;	//横滚期望角（度）
extern float PID_YawSet;	//偏航期望角（度）
extern float PID_Throttle;	//期望油门（%）

extern float PID_PitchOut;	//俯仰内环输出
extern float PID_RollOut;	//横滚内环输出
extern float PID_YawOut;	//偏航内环输出

extern float ServoLeft;		//左舵机相对中位的偏转（度）
extern float ServoRight;	//右舵机相对中位的偏转（度）
extern float MotorLeft;		//左电机油门（%）
extern float MotorRight;	//右电机油门（%）

#endif
