#include "stm32f10x.h"                  // Device header
#include <math.h>
#include "MPU6050.h"
#include "Attitude.h"
#include "PID.h"

/*MPU6050初始化时配置的满量程，需与MPU6050.c中的配置保持一致*/
#define ATTITUDE_GYRO_SENS		16.4f		//陀螺仪±2000°/s，灵敏度16.4 LSB/(°/s)
#define ATTITUDE_ACCEL_SENS		2048.0f		//加速度计±16g，灵敏度2048 LSB/g

#define ATTITUDE_ALPHA			0.98f		//互补滤波系数，陀螺仪的权重（越大越信任陀螺仪）
#define ATTITUDE_RAD_TO_DEG		57.29578f	//弧度转角度
#define ATTITUDE_CALIB_TIMES	1000		//零偏校准的采样次数（次数越多零偏越准，但启动越慢）

#define ATTITUDE_ACCEL_CALIB	1			//1=启用加速度计校准，0=关闭

/*偏航角融合配置（陀螺仪 + 磁力计互补滤波，以磁力计航向为主）*/
#define ATTITUDE_USE_MAG		1			//1=用磁力计航向角修正偏航角漂移，0=只做陀螺仪积分
/*磁力计修正增益（单位：1/s），时间常数 = 1/增益。
  本飞控采用“以磁罗盘为主”的策略：偏航角Yaw主要由磁力计航向决定（低频/绝对航向），
  陀螺仪仅在两次磁力计采样之间、及磁力计短暂失效时提供高频平滑，抑制磁力计噪声与跳变。
  增益越大，Yaw 收敛到磁航向越快、磁罗盘主导性越强；
  增益过大（时间常数接近或小于磁力计刷新间隔≈50ms）会把磁力计高频噪声直接灌入Yaw。
  典型值：8.0（时间常数≈0.125s，磁罗盘明显主导，且仍滤除高频抖动）。
  说明：磁力计原始数据已做一阶低通滤波（QMC5883），故此处可用较高增益而不必担心过度抖动。*/
#define ATTITUDE_MAG_GAIN		8.0f
/*陀螺仪Z轴极性与磁航向方向的对应关系（默认值适合两模块同向平放、芯片面朝上的情况）：
  判断方法：从上往下看，缓慢顺时针转动模块，Yaw与MagHeading应同时增大；
  若两者变化方向相反，把下面的-1.0f改为1.0f即可，其它代码不用动*/
#define ATTITUDE_GYRO_Z_SIGN	(-1.0f)

/*==================== 俯仰/横滚轴极性标定 ====================
  用途：MPU6050 的安装方向决定了"抬头/左滚"时原始数据的符号。
        如果这里填错，PID 闭环会变成正反馈——手动抬头，舵面反而继续抬头。
        本符号同时作用于三处，保证它们符号一致：
          ① 陀螺仪积分（Pitch/Roll 的动态分量）
          ② GyroRateY/GyroRateX（内环反馈）
          ③ 加速度计解算的 AccPitch/AccRoll（Pitch/Roll 的静态分量）
        所以改一个值就能把整条轴翻过来，不用动 PID 的 Kp 符号，
        也不会影响已经标定好的 SERVO_x_DIR（开环方向）。

  标定方法（务必先拆桨，静态测试）：
    1. 飞控水平静止放置，看 Watch 窗口 Pitch（Roll），应约为 0；
    2. 把机头抬起约 30°（或机身向左滚约 30°），看读数：
        读到 +30  → 极性正确，保持 +1.0f
        读到 -30  → 整条轴反了，改成 -1.0f，重新烧录验证
    3. 再缓慢转动机身，确认 GyroRateY（GyroRateX）与角度同向变化：
        抬头时 Pitch 增大，GyroRateY 也应为正
    4. 最后做闭环方向验证：手动抬头 → 舵面必须打出低头量（往纠正方向）*/
#define ATTITUDE_PITCH_SIGN		(-1.0f)		//俯仰轴极性（-1.0f = 与默认相反）
#define ATTITUDE_ROLL_SIGN		(+1.0f)		//横滚轴极性（默认正确，若左滚读到负角度则改 -1.0f）

/*解算结果，单位：度，供外部（如Debug窗口）观察*/
float Pitch = 0.0f;
float Roll = 0.0f;
float Yaw = 0.0f;

/*校准后的机体角速度，单位：°/s，供串级PID内环使用（符号与对应角度一致）*/
float GyroRateX = 0.0f;		//横滚角速度（与Roll同向）
float GyroRateY = 0.0f;		//俯仰角速度（与Pitch同向）
float GyroRateZ = 0.0f;		//偏航角速度（与Yaw同向）

/*陀螺仪零偏，初始化时静止校准得到，单位：LSB*/
static float GyroOffsetX = 0.0f;
static float GyroOffsetY = 0.0f;
static float GyroOffsetZ = 0.0f;

/*加速度计零偏，初始化时水平静止校准得到，单位：LSB*/
static float AccelOffsetX = 0.0f;
static float AccelOffsetY = 0.0f;
static float AccelOffsetZ = 0.0f;

/*磁力计航向角及其有效标志，由Attitude_SetMagHeading()提供*/
static float MagHeadingIn = 0.0f;
static uint8_t MagValid = 0;

/**
  * 函    数：姿态解算初始化（陀螺仪零偏校准 + 加速度计零偏校准）
  * 参    数：无（调用前需保证MPU6050已初始化）
  * 返 回 值：无
  * 说    明：1. 采集多次数据求平均，得到陀螺仪零偏，可减小积分漂移；
  *           2. 校准加速度计时需将模块水平静止放置，此时重力全部落在Z轴，
  *              故把X、Y轴的均值视为零偏，Z轴均值与1g的差值视为零偏；
  *           3. 若校准时模块不水平，解算出的俯仰、横滚会存在固定偏差。
  */
void Attitude_Init(void)
{
	int16_t AX, AY, AZ, GX, GY, GZ;
	int32_t SumGX = 0, SumGY = 0, SumGZ = 0;
	int32_t SumAX = 0, SumAY = 0, SumAZ = 0;
	uint16_t i;

	for (i = 0; i < ATTITUDE_CALIB_TIMES; i ++)
	{
		MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
		SumGX += GX;
		SumGY += GY;
		SumGZ += GZ;
		SumAX += AX;
		SumAY += AY;
		SumAZ += AZ;
	}

	/*陀螺仪零偏：静止时角速度的理论值为0，直接取均值即为零偏*/
	GyroOffsetX = (float)SumGX / ATTITUDE_CALIB_TIMES;
	GyroOffsetY = (float)SumGY / ATTITUDE_CALIB_TIMES;
	GyroOffsetZ = (float)SumGZ / ATTITUDE_CALIB_TIMES;

#if ATTITUDE_ACCEL_CALIB
	/*加速度计零偏：水平放置时理论值为(0, 0, 1g)，均值与理论值之差即为零偏*/
	AccelOffsetX = (float)SumAX / ATTITUDE_CALIB_TIMES;
	AccelOffsetY = (float)SumAY / ATTITUDE_CALIB_TIMES;
	AccelOffsetZ = (float)SumAZ / ATTITUDE_CALIB_TIMES - ATTITUDE_ACCEL_SENS;
#else
	AccelOffsetX = 0.0f;
	AccelOffsetY = 0.0f;
	AccelOffsetZ = 0.0f;
#endif

	Pitch = 0.0f;
	Roll = 0.0f;
	Yaw = 0.0f;
	MagValid = 0;						//等磁力计提供航向角后，再把偏航角对齐过去
}

/**
  * 函    数：用已知的MPU6050原始数据解算姿态角（内部不读取I2C）
  * 参    数：AX AY AZ 加速度计X、Y、Z轴的原始数据
  * 参    数：GX GY GZ 陀螺仪X、Y、Z轴的原始数据
  * 参    数：dt 两次调用之间的时间间隔，单位：秒（如100Hz采样传0.01）
  * 返 回 值：无
  * 说    明：1. 俯仰和横滚采用互补滤波（陀螺仪积分 + 加速度计修正）；
  *           2. 偏航角先由陀螺仪Z轴积分，若已通过Attitude_SetMagHeading()传入磁航向，
  *              再用磁力计做互补滤波修正，消除积分漂移（由ATTITUDE_USE_MAG开关控制）；
  *           3. 主循环若已经读取过原始数据，用本函数可避免重复读取I2C
  */
void Attitude_UpdateData(int16_t AX, int16_t AY, int16_t AZ,
							int16_t GX, int16_t GY, int16_t GZ, float dt)
{
	float Ax, Ay, Az;					//加速度，单位：g
	float Gx, Gy, Gz;					//角速度，单位：°/s
	float AccPitch, AccRoll;			//加速度计解算出的角度
	float GyroRoll, GyroPitch;			//陀螺仪积分出的角度增量
	float Err;							//偏航角与磁航向的误差（磁力计修正用）

	if (dt <= 0.0f)						//防止传入非法值导致积分异常
	{
		dt = 0.01f;
	}

	/*1. 原始数据转换为物理量，并扣除校准得到的零偏*/
	Ax = (AX - AccelOffsetX) / ATTITUDE_ACCEL_SENS;
	Ay = (AY - AccelOffsetY) / ATTITUDE_ACCEL_SENS;
	Az = (AZ - AccelOffsetZ) / ATTITUDE_ACCEL_SENS;

	/*注意：Gx和Gy在这里就乘上极性系数，后面 GyroRateX/Y 和 Roll/Pitch 的
	  陀螺仪积分都直接引用它们，所以符号只需在这里处理一次*/
	Gx = ATTITUDE_ROLL_SIGN  * (GX - GyroOffsetX) / ATTITUDE_GYRO_SENS;
	Gy = ATTITUDE_PITCH_SIGN * (GY - GyroOffsetY) / ATTITUDE_GYRO_SENS;
	Gz = (GZ - GyroOffsetZ) / ATTITUDE_GYRO_SENS;

	/*输出校准后的机体角速度，符号与角度一致：Roll<-Gx，Pitch<-Gy，Yaw<-(-Gz)*/
	GyroRateX = Gx;
	GyroRateY = Gy;
	GyroRateZ = ATTITUDE_GYRO_Z_SIGN * Gz;

	/*2. 加速度计解算角度，静态时准确，动态时噪声大
	  这里同样要乘极性系数，保证静态分量和陀螺仪动态分量符号一致，
	  否则互补滤波会把两者往相反方向拉，Pitch永远稳不住*/
	AccRoll  = ATTITUDE_ROLL_SIGN  * atan2f(Ay, Az) * ATTITUDE_RAD_TO_DEG;
	AccPitch = ATTITUDE_PITCH_SIGN * atan2f(-Ax, sqrtf(Ay * Ay + Az * Az)) * ATTITUDE_RAD_TO_DEG;

	/*3. 陀螺仪积分得到角度增量，动态时准确，长时间会漂移*/
	GyroRoll  = Gx * dt;
	GyroPitch = Gy * dt;

	/*4. 互补滤波：高频分量取陀螺仪，低频分量取加速度计*/
	Roll  = ATTITUDE_ALPHA * (Roll  + GyroRoll)  + (1.0f - ATTITUDE_ALPHA) * AccRoll;
	Pitch = ATTITUDE_ALPHA * (Pitch + GyroPitch) + (1.0f - ATTITUDE_ALPHA) * AccPitch;

	/*5. 偏航角融合：以磁力计航向为主，陀螺仪只做高频动态补偿
	   处理顺序：先由陀螺仪积分出高频、低噪声的瞬时变化（短时准确但会缓慢漂移），
	   再用磁力计航向把 Yaw 拉回绝对航向（磁力计更新慢、但有绝对参考、无累积漂移）。
	   因此 Yaw 在宏观/长期上由磁力计主导，陀螺仪仅平滑两次磁力计采样之间的细节。*/
	Yaw += ATTITUDE_GYRO_Z_SIGN * Gz * dt;
	
#if ATTITUDE_USE_MAG
	if (MagValid)						//磁力计已经提供了航向角
	{
		Err = MagHeadingIn - Yaw;		//磁航向与当前偏航角的误差
		
		while (Err > 180.0f)			//误差归一化到±180°，否则在0°/360°交界处会算错
		{
			Err -= 360.0f;
		}
		while (Err < -180.0f)
		{
			Err += 360.0f;
		}
		
		Yaw += ATTITUDE_MAG_GAIN * dt * Err;	//按时间常数把Yaw快速拉回磁航向（增益高=磁力计主导）
	}
#endif
	
	while (Yaw > 180.0f)				//归一化到-180°~180°
	{
		Yaw -= 360.0f;
	}
	while (Yaw < -180.0f)
	{
		Yaw += 360.0f;
	}
}

/**
  * 函    数：获取当前姿态角
  * 参    数：PitchOut RollOut YawOut 姿态角的输出参数，单位：度，不需要的可传NULL
  * 返 回 值：0 表示获取失败（输出指针非法），1 表示获取成功
  */
uint8_t Attitude_Get(float *PitchOut, float *RollOut, float *YawOut)
{
	if (PitchOut == 0 || RollOut == 0 || YawOut == 0)
	{
		return 0;
	}

	*PitchOut = Pitch;
	*RollOut = Roll;
	*YawOut = Yaw;

	return 1;
}

/**
  * 函    数：读取MPU6050原始数据并解算姿态角
  * 参    数：dt 两次调用之间的时间间隔，单位：秒（如100Hz采样传0.01）
  * 返 回 值：无
  * 说    明：内部会自动读取一次MPU6050；若主循环已经读取过原始数据，
  *           请改用Attitude_UpdateData，避免重复读取I2C浪费时间
  */
void Attitude_Update(float dt)
{
	int16_t AX, AY, AZ, GX, GY, GZ;		//原始数据

	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
	Attitude_UpdateData(AX, AY, AZ, GX, GY, GZ, dt);
}

/**
  * 函    数：向姿态解算传入磁力计航向角，用于修正偏航角漂移
  * 参    数：Heading 磁力计航向角，单位：度，范围0~360（如QMC5883_GetHeadingFromData的返回值）
  * 返 回 值：无
  * 说    明：1. 每个主循环调用一次即可，配合Attitude_UpdateData()使用；
  *           2. 第一次调用时会把偏航角直接对齐到磁航向，省去收敛过程，
  *              因此开机后Yaw就是磁北参考的绝对角度（-180°~180°，相当于航向角）；
  *           3. 磁罗盘未校准好、或周围有强磁干扰（电机、大电流导线）时不要调用，
  *              否则会把偏航角拉偏
  */
void Attitude_SetMagHeading(float Heading)
{
	if (MagValid == 0)					//第一次拿到磁航向
	{
		Yaw = Heading;					//直接把偏航角对齐到磁航向

		while (Yaw > 180.0f)			//归一化到-180°~180°
		{
			Yaw -= 360.0f;
		}
		while (Yaw < -180.0f)
		{
			Yaw += 360.0f;
		}

		/*开机时 PID_YawSet 默认是 0（北），而当前 Yaw 是随机航向，
		  会让偏航环算出一个大误差、一开机就把舵机打满。
		  这里在第一次磁航向注入成功的瞬间，把 PID_YawSet 同步为当前 Yaw，
		  偏航误差瞬间归零、偏航环输出为 0；之后上位机发 yaw_set 时再按增量生效。*/
		PID_SyncYawToCurrent();
	}

	MagHeadingIn = Heading;
	MagValid = 1;
}
