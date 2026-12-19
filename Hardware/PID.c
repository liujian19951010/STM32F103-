#include "stm32f10x.h"                  // Device header
#include "PID.h"
#include "Attitude.h"
#include "PWM4.h"
#include "FreeRTOS.h"
#include "task.h"

/*==================== 可调参数（按你的机型改这里） ====================*/
#define PID_SERVO_MID			90.0f	//舵机机械中位（度），对应1500us
#define PID_SERVO_MAX_DEFLECT	40.0f	//舵机相对中位的最大偏转（度），防止打满堵转
/*==================== 舵机方向标定（地面实测时逐个调） ====================
  用途：两个舵机的安装方向不一定一致（可能是镜像装在左右两侧，
        也可能并排同向安装），软件不知道实物怎么装，所以用下面两个系数标定。
  标定方法（务必先拆桨，用地面测试）：
    1. 先只拨俯仰，观察两个舵面是否同时向上（打抬头摇杆）；
       哪个舵面方向不对，就把对应 SERVO_x_DIR 从 +1.0f 改成 -1.0f；
    2. 等两个舵面俯仰方向都正确后，再只拨偏航，此时两个舵面必须是
       "一个向上、一个向下"（反向差动）。
       若仍是同向，说明偏航方向符号需要取反，把 PID_YAW_SERVO_GAIN 改成负数；
    3. 注意：SERVO_x_DIR 同时反转该舵机的俯仰和偏航分量，
       所以标定时必须先标俯仰、再验偏航，顺序不能反。*/
#define SERVO_1_DIR				(+1.0f)	//舵机1（PA8）方向
#define SERVO_2_DIR				(-1.0f)	//舵机2（PB14）方向
/*俯仰/偏航都由这两个舵机完成（俯仰同向、偏航差动）
  俯仰增益 1.0 相当于"内环输出 1 单位 = 1° 舵量"，内环误差只要超过 6.7°/s
  （俯仰角误差约 3.3°）舵面就打到满，实际变成开关控制，会自激振荡。
  下面的取值让"俯仰角误差约 10°时舵面接近满偏"，属于可用的起点；
  调试时：舵面太软就调大，出现等幅振荡就调小。若实物舵面方向相反，取负即可。*/
#define PID_PITCH_SERVO_GAIN	0.3f	//俯仰内环输出 -> 舵机偏转（度）的比例
#define PID_YAW_SERVO_GAIN		-0.12f	//偏航内环输出 -> 偏航需求（°舵机差动当量）的比例
										//（偏航内环Kp=4，比俯仰小，故增益也相应小一些）
										//注意：这是"需求"的归一化系数，真正分给舵机多少由下面的混控矩阵决定
										//偏航差动的最终方向 = 本增益符号 × 混控合成处 ServoLeft/ServoRight 的 +/- ；
										//当前组合（本值-0.12 + 合成+ / -）是标定为负反馈的正确搭配，勿单独改动其一；
										//若整机偏航方向仍反（正反馈症状），把合成处那两行的 +/- 整体互换即可。
/*==================== 偏航/横滚 解耦混控矩阵 ====================
  偏航与横滚的两类执行器互有耦合，不能固定"偏航只给舵机、横滚只给电机"：
    ① 舵机差动（拆分式方向舵）：偏航主力、响应快，但差动本身会产生滚转；
    ② 电机差速（差动推力）：横滚主力，但差速推力同时产生偏航。
  正确做法是把两个轴的"需求"丢进效率矩阵，一次解出两种执行器的量，
  让它们各自动作时顺手把对方产生的耦合力矩抵消掉：

      [ E_S_ROLL  E_M_ROLL ] [ δs ]   [ RollDemand ]
      [ E_S_YAW   E_M_YAW  ] [ δt ] = [ YawDemand  ]

      δs = 舵机差动(°)，δt = 电机差速(%)，解为：
        δs = (E_M_YAW·R - E_M_ROLL·Y) / det
        δt = (E_S_ROLL·Y - E_S_YAW·R) / det
        det = E_S_ROLL·E_M_YAW - E_M_ROLL·E_S_YAW

  系数含义（都是相对效率，只要比例对，不必是物理单位）：
    E_S_YAW  : 1° 舵机差动产生多少偏航 —— 定为 1，作为偏航基准
    E_M_ROLL : 1% 电机差速产生多少滚转 —— 定为 1，作为滚转基准
    E_M_YAW  : 1% 电机差速产生多少偏航，单位"°舵机差动当量"
    E_S_ROLL : 1° 舵机差动产生多少滚转，单位"%差速当量"（可为负，按实物符号填）

  标定步骤（务必拆桨、地面做）：
    1. 先把 E_M_YAW、E_S_ROLL 都填 0：此时矩阵退化成"舵机只管偏航、电机只管横滚"
       的旧混控，确认两个轴单独动作都正常（这是不引入耦合的安全基线）；
    2. 只打偏航，记下舵机差动量 δs，看机身是否跟着滚：机身往哪边滚，就把 E_S_ROLL
       的符号填成与该滚转同号，大小按"多少 % 差速才能压住这个滚转"试出来（先取 0.2）；
    3. 只打横滚，看机头是否被差速带偏：带偏就把 E_M_YAW 填一个小正值（典型 0.2~0.4），
       直到打横滚时航向基本不变。
  安全兜底：若两个耦合系数乘积接近 1（行列式≈0，说明两种执行器效率刚好一样），
            程序自动退回不耦合分配，避免除零把输出放大到天上。*/
#define PID_E_S_YAW			1.0f	//1° 舵机差动 -> 偏航（基准，固定为1）
#define PID_E_M_ROLL		1.0f	//1% 电机差速 -> 滚转（基准，固定为1）
#define PID_E_M_YAW			0.30f	//1% 电机差速 -> 偏航当量(°)，按机型标定
#define PID_E_S_ROLL		0.20f	//1° 舵机差动 -> 滚转当量(%)，按机型标定，可为负
#define PID_MIX_DET_MIN		0.05f	//行列式绝对值低于此值视为奇异，退回不耦合分配
/*横滚由两个电机的"差速推力"产生。混控必须满足下面三条，否则就会出现
  "一拨横滚电机就狂转、横滚反而控制不住"的现象：
    ① 差速必须对称限幅：若左右两侧各自钳位到0~100%，被削平的那一侧会把两侧的
       平均值整体抬高，差速就退化成"只增推不减速"，表现为没加油门电机也转起来；
    ② 差速的量纲要和油门（%）匹配：内环输出动辄上百，不能再按1:1当油门用，
       否则一有误差就直接打满，变成开关控制，看着就是"控制不住"；
    ③ 差速推力依赖基油门：油门低于起转门槛时两电机停转（地面拨横滚电机不会乱转），
       这是物理限制，不是故障——横滚权限随基油门增大而增大。*/
#define PID_ROLL_MOTOR_GAIN		0.025f	//横滚内环输出 -> 滚转需求（%差速当量）的比例
										//注意：这是"需求"的归一化系数，真正分给电机多少由下面的混控矩阵决定
										//内环输出满量程 ≈ PID_RATE_MAX × 内环Kp
										//例：200°/s × 6 = 1200，×0.025 = 30%，正好用满差速上限
										//若实物转向相反，把本增益改成负数即可
#define PID_ROLL_DIFF_MAX		30.0f	//横滚差速最大量（%油门），对称限幅，防止打满
#define PID_MOTOR_MIN_THROTTLE	5.0f	//电机起转门槛（%）：油门低于此值时两电机停转
#define PID_RATE_MAX			200.0f	//外环输出（期望角速度）限幅，单位：°/s
/*控制角目标限幅（单位：度）：俯仰、横滚和偏航三个角度最大均为 ±30°。
  偏航限的是相对开机基准航向的偏移角，不是绝对磁航向。
  注意：PID_ROLL_DIFF_MAX 是横滚差速的油门百分比上限，不是角度限幅。*/
#define PID_PITCH_TARGET_MAX	30.0f
#define PID_ROLL_TARGET_MAX		30.0f
#define PID_YAW_TARGET_MAX		30.0f
/*无油门直控（仅用于地面调试）：油门低于起转门槛时跳过PID，
  俯仰/偏航角度指令直接映射为舵机偏转/差动，给30°就打30°。
  飞行时必须设为0，否则低油门时会失去姿态稳定。*/
#define PID_DIRECT_WHEN_NO_THROTTLE	1
/*失控保护：连续超过该时间没收到上位机控制帧，就把油门归零、姿态目标回中。
  0 = 关闭失控保护。
  注意：必须【大于】上位机的心跳间隔（drone_gcs_serial.py 里的 SEND_HEARTBEAT_S），
        否则每次心跳之间都会误触发，导致控制被不断打断。
        当前上位机"仅变化时发送"的心跳是 30 秒，这里取 40000ms(40秒)，留 1.33 倍余量。
        如果上位机改成持续发送(10Hz)，可以改小，例如 1500。*/
#define PID_FAILSAFE_MS			40000
#define PID_DEFAULT_DT			0.005f	//dt非法时的兜底值（秒）

/*==================== PID环结构体 ====================*/
typedef struct
{
	float Kp;				//比例系数
	float Ki;				//积分系数
	float Kd;				//微分系数
	float ErrLow;			//误差死区下限
	float ErrHigh;			//误差死区上限
	float IntegralLimit;	//积分限幅（0=不限幅）
	float Integral;			//积分累积量
	float PrevMeas;			//上一次测量值（微分对测量值求导，避免目标突变冲击）
	float Output;			//本环输出
	uint8_t FirstRun;		//首次运行标志（跳过第一次微分）
} PID_Ring_t;

/*==================== 内部状态 ====================*/
static PID_Ring_t Ring[PID_RING_NUM];		//6个PID环

static uint8_t InnerDebugPitch = 0;			//内环调试标志
static uint8_t InnerDebugRoll = 0;
static uint8_t InnerDebugYaw = 0;
static uint8_t DirectDebug = 0;				//上位机"地面直控"标志（1=绕过PID）
static uint8_t NoThrottleDirect = 0;		//上次是否处于无油门直控模式（用于切换时清积分）

static TickType_t LastCmdTick = 0;			//最近一次收到有效控制指令的系统节拍

/*==================== 对外观察变量 ====================*/
float PID_PitchSet = 0.0f;
float PID_RollSet = 0.0f;
float PID_YawSet = 0.0f;
static float PID_YawBase = 0.0f;	//偏航指令基准航向（开机对齐磁航向后锁定）
float PID_Throttle = 0.0f;

float PID_PitchOut = 0.0f;
float PID_RollOut = 0.0f;
float PID_YawOut = 0.0f;

float ServoLeft = 0.0f;
float ServoRight = 0.0f;
float MotorLeft = 0.0f;
float MotorRight = 0.0f;

/*==================== 内部函数 ====================*/

/**
  * 函    数：限幅
  */
static float PID_Limit(float Value, float Min, float Max)
{
	if (Value < Min) { return Min; }
	if (Value > Max) { return Max; }
	return Value;
}

/**
  * 函    数：把角度误差归一化到 -180~180（跨越0/360°交界时用）
  */
static float PID_Wrap180(float Angle)
{
	while (Angle > 180.0f)  { Angle -= 360.0f; }
	while (Angle < -180.0f) { Angle += 360.0f; }
	return Angle;
}

/**
  * 函    数：单个PID环计算
  * 参    数：r     PID环指针
  * 参    数：Set   目标值
  * 参    数：Meas  测量值
  * 参    数：dt    时间间隔（秒）
  * 参    数：Wrap  1=误差按±180归一化（偏航外环用），0=不处理
  * 返 回 值：本环输出
  * 说    明：1. 误差在(ErrLow, ErrHigh)死区内时视为0，避免中位抖动；
  *           2. 微分对"测量值"求导而非对误差求导，避免目标阶跃时的微分冲击；
  *           3. 积分项按IntegralLimit限幅，防止积分饱和
  */
static float PID_Calc(PID_Ring_t *r, float Set, float Meas, float dt, uint8_t Wrap)
{
	float Err, dMeas, Out;

	if (dt <= 0.0f)
	{
		dt = PID_DEFAULT_DT;
	}

	/*1. 计算误差*/
	Err = Set - Meas;
	if (Wrap)
	{
		Err = PID_Wrap180(Err);
	}

	/*2. 误差死区：落在死区内直接当作0（默认ErrLow=ErrHigh=0时死区为空，不生效）*/
	if (Err > r->ErrLow && Err < r->ErrHigh)
	{
		Err = 0.0f;
	}

	/*3. 积分累积（带限幅）*/
	if (r->Ki != 0.0f)
	{
		r->Integral += Err * dt;
		if (r->IntegralLimit > 0.0f)
		{
			r->Integral = PID_Limit(r->Integral, -r->IntegralLimit, r->IntegralLimit);
		}
	}

	/*4. 微分：对测量值求导，首次运行跳过*/
	if (r->FirstRun)
	{
		r->PrevMeas = Meas;
		r->FirstRun = 0;
	}
	dMeas = (Meas - r->PrevMeas) / dt;
	r->PrevMeas = Meas;

	/*5. 汇总输出*/
	Out = r->Kp * Err + r->Ki * r->Integral - r->Kd * dMeas;
	r->Output = Out;

	return Out;
}

/**
  * 函    数：设置一个PID环的参数（按串口下发的字段）
  */
static void PID_LoadRing(PID_Ring_t *r, float Kp, float Ki, float Kd,
						 float ErrLow, float ErrHigh, float IntegralLimit)
{
	r->Kp = Kp;
	r->Ki = Ki;
	r->Kd = Kd;
	r->ErrLow = ErrLow;
	r->ErrHigh = ErrHigh;
	r->IntegralLimit = IntegralLimit;
}

/**
  * 函    数：把当前PID参数按 环号×字段 顺序写入数组（通讯模块回读用）
  */
static float PID_RingField(const PID_Ring_t *r, uint8_t Field)
{
	switch (Field)
	{
		case PID_FIELD_KP:             return r->Kp;
		case PID_FIELD_KI:             return r->Ki;
		case PID_FIELD_KD:             return r->Kd;
		case PID_FIELD_ERR_LOW:        return r->ErrLow;
		case PID_FIELD_ERR_HIGH:       return r->ErrHigh;
		case PID_FIELD_INTEGRAL_LIMIT: return r->IntegralLimit;
		default:                       return 0.0f;
	}
}

/*==================== 对外接口实现 ====================*/

/**
  * 函    数：飞控初始化
  * 说    明：清零所有PID环，并装入一组保守的默认参数（可在上位机实时修改）
  */
void PID_Init(void)
{
	uint8_t i;

	for (i = 0; i < PID_RING_NUM; i++)
	{
		Ring[i].Kp = 0.0f;
		Ring[i].Ki = 0.0f;
		Ring[i].Kd = 0.0f;
		Ring[i].ErrLow = 0.0f;
		Ring[i].ErrHigh = 0.0f;
		Ring[i].IntegralLimit = 0.0f;
		Ring[i].Integral = 0.0f;
		Ring[i].PrevMeas = 0.0f;
		Ring[i].Output = 0.0f;
		Ring[i].FirstRun = 1;
	}

	/*默认参数：全部清零，作为从零整定的起点（实际请在无人机地面站里整定）
	  说明：Kp/Ki/Kd/死区/积分限幅全部置 0 后，各 PID 环输出恒为 0，
	        舵机保持机械中位、电调保持停转，上电即处于“无控制动作”的安全状态。
	  需要控制时再通过上位机 PID_SetParam 逐环下发 Kp/Ki/Kd 即可重新整定。
	  结构：外环把角度误差转换成期望角速度，内环把角速度误差转换成执行量。*/
	PID_LoadRing(&Ring[PID_PITCH_OUTER], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
	PID_LoadRing(&Ring[PID_PITCH_INNER], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
	PID_LoadRing(&Ring[PID_ROLL_OUTER],  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
	PID_LoadRing(&Ring[PID_ROLL_INNER],  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
	PID_LoadRing(&Ring[PID_YAW_OUTER],   0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
	PID_LoadRing(&Ring[PID_YAW_INNER],   0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

	PID_PitchSet = 0.0f;
	PID_RollSet = 0.0f;
	PID_YawSet = 0.0f;
	PID_Throttle = 0.0f;

	InnerDebugPitch = 0;
	InnerDebugRoll = 0;
	InnerDebugYaw = 0;

	LastCmdTick = xTaskGetTickCount();
}

/**
  * 函    数：设置控制目标（同时刷新指令有效时刻，用于失控保护）
  */
void PID_SetTarget(float PitchSet, float RollSet, float YawSet, float Throttle)
{
	PID_PitchSet = PID_Limit(PitchSet, -PID_PITCH_TARGET_MAX, PID_PITCH_TARGET_MAX);
	PID_RollSet = PID_Limit(RollSet, -PID_ROLL_TARGET_MAX, PID_ROLL_TARGET_MAX);

	/*偏航指令语义：相对"基准航向(PID_YawBase)"的偏移量（单位：度），
	  而非绝对磁航向。这样无论模块当前机头朝向如何，偏航杆 +/- 都对应
	  "相对当前航向左/右转"，±偏移必然产生相反的差动。
	  原来的 ±178° 边界钳制已合并为下面的 ±30° 硬限幅。*/
	YawSet = PID_Limit(YawSet, -PID_YAW_TARGET_MAX, PID_YAW_TARGET_MAX);
	PID_YawSet = PID_Wrap180(PID_YawBase + YawSet);
	PID_Throttle = PID_Limit(Throttle, 0.0f, 100.0f);

	LastCmdTick = xTaskGetTickCount();
}

/**
  * 函    数：读取当前控制目标
  */
void PID_GetTarget(float *PitchSet, float *RollSet, float *YawSet, float *Throttle)
{
	if (PitchSet) { *PitchSet = PID_PitchSet; }
	if (RollSet)  { *RollSet = PID_RollSet; }
	if (YawSet)   { *YawSet = PID_YawSet; }
	if (Throttle) { *Throttle = PID_Throttle; }
}

/**
  * 函    数：设置/读取内环调试标志
  */
void PID_SetInnerDebug(uint8_t Pitch, uint8_t Roll, uint8_t Yaw)
{
	InnerDebugPitch = Pitch ? 1 : 0;
	InnerDebugRoll = Roll ? 1 : 0;
	InnerDebugYaw = Yaw ? 1 : 0;

	/*切换模式时清零积分，避免残留积分造成跳变*/
	Ring[PID_PITCH_INNER].Integral = 0.0f;
	Ring[PID_ROLL_INNER].Integral = 0.0f;
	Ring[PID_YAW_INNER].Integral = 0.0f;
	Ring[PID_PITCH_OUTER].Integral = 0.0f;
	Ring[PID_ROLL_OUTER].Integral = 0.0f;
	Ring[PID_YAW_OUTER].Integral = 0.0f;
}

void PID_GetInnerDebug(uint8_t *Pitch, uint8_t *Roll, uint8_t *Yaw)
{
	if (Pitch) { *Pitch = InnerDebugPitch; }
	if (Roll)  { *Roll = InnerDebugRoll; }
	if (Yaw)   { *Yaw = InnerDebugYaw; }
}

/**
  * 函    数：设置/读取"地面直控"标志（由上位机显式控制，不依赖油门）
  */
void PID_SetDirectDebug(uint8_t Flag)
{
	DirectDebug = Flag ? 1 : 0;
}

uint8_t PID_GetDirectDebug(void)
{
	return DirectDebug;
}

/**
  * 函    数：按环号/字段读写PID参数
  */
uint8_t PID_SetParam(uint8_t RingIdx, uint8_t Field, float Value)
{
	if (RingIdx >= PID_RING_NUM || Field >= PID_FIELD_NUM)
	{
		return 0;
	}

	switch (Field)
	{
		case PID_FIELD_KP:             Ring[RingIdx].Kp = Value; break;
		case PID_FIELD_KI:             Ring[RingIdx].Ki = Value; break;
		case PID_FIELD_KD:             Ring[RingIdx].Kd = Value; break;
		case PID_FIELD_ERR_LOW:        Ring[RingIdx].ErrLow = Value; break;
		case PID_FIELD_ERR_HIGH:       Ring[RingIdx].ErrHigh = Value; break;
		case PID_FIELD_INTEGRAL_LIMIT: Ring[RingIdx].IntegralLimit = Value; break;
		default: break;
	}

	return 1;
}

float PID_GetParam(uint8_t RingIdx, uint8_t Field)
{
	if (RingIdx >= PID_RING_NUM || Field >= PID_FIELD_NUM)
	{
		return 0.0f;
	}
	return PID_RingField(&Ring[RingIdx], Field);
}

/**
  * 函    数：清零所有积分与微分历史
  */
void PID_Reset(void)
{
	uint8_t i;

	for (i = 0; i < PID_RING_NUM; i++)
	{
		Ring[i].Integral = 0.0f;
		Ring[i].PrevMeas = 0.0f;
		Ring[i].Output = 0.0f;
		Ring[i].FirstRun = 1;
	}

	PID_PitchOut = 0.0f;
	PID_RollOut = 0.0f;
	PID_YawOut = 0.0f;
}

/**
  * 函    数：把偏航期望角同步为当前航向
  * 说    明：1. 开机时机头朝向是随机的（不等于 0°/正北），如果 PID_YawSet 保持 0，
  *              偏航外环会算出大误差、一开机就把舵机打满；
  *           2. 在 Attitude 第一次把磁航向注入成功的时刻调用本函数，
  *              把 PID_YawSet 同步到当前 Yaw，偏航误差瞬间归零 → 输出为 0；
  *           3. 之后用户通过上位机发 YawSet 指令时，按"相对初始航向的增量"生效，
  *              与"机头朝向 = 期望朝向"的概念一致
  */
void PID_SyncYawToCurrent(void)
{
	PID_YawBase = Yaw;		//把当前磁航向锁为偏航指令基准
	PID_YawSet = Yaw;
}

/**
  * 函    数：执行一次串级控制，并直接输出到PWM4
  * 参    数：dt 本次调用与上次的时间间隔（秒）
  * 说    明：1. 俯仰：外环(角度) -> 内环(角速度) -> 两舵机同步动作（升降舵）；
  *           2. 横滚：外环 -> 内环 -> 两电机差速（左加右减）；
  *           3. 偏航：外环(融合后的绝对航向) -> 内环(陀螺角速度) -> 两舵机差动（方向舵）；
  *           4. 若上位机开启了某轴的内环调试，则该轴跳过外环，目标直接作为角速度目标；
  *           5. 超过PID_FAILSAFE_MS没收到控制指令，则油门归零、姿态目标回中（失控保护）
  *           6. PID_DIRECT_WHEN_NO_THROTTLE=1 时：
  *              - 上位机地面直控标志(DirectDebug)：三轴全直控，PID完全旁路；
  *              - 无油门自动直控：偏航/横滚直控，但俯仰保持PID使能（地面调参观察用）；
  *              飞行时 PID_DIRECT_WHEN_NO_THROTTLE 的直控部分请设为0
  */
void PID_Update(float dt)
{
	float PitchRateSet, RollRateSet, YawRateSet;
	float PitchSet, RollSet, YawSet, Throttle;
	uint8_t DirectNow = 0;
	uint8_t AutoDirect = 0;

	/*-------------------- 失控保护（PID_FAILSAFE_MS 设为 0 即关闭） --------------------*/
#if (PID_FAILSAFE_MS > 0)
	if ((xTaskGetTickCount() - LastCmdTick) > pdMS_TO_TICKS(PID_FAILSAFE_MS))
	{
		PID_PitchSet = 0.0f;
		PID_RollSet = 0.0f;
		PID_YawSet = 0.0f;
		PID_Throttle = 0.0f;
	}
#endif

	PitchSet = PID_PitchSet;
	RollSet = PID_RollSet;
	YawSet = PID_YawSet;
	Throttle = PID_Throttle;

#if (PID_DIRECT_WHEN_NO_THROTTLE)
	/*两种直控来源：
	  1. DirectDebug（上位机地面直控标志）：三轴全直控，PID完全旁路；
	  2. 无油门自动直控：偏航/横滚仍直控（无气流无操纵权限），但俯仰保持PID使能，
	     方便在地面观察/整定俯仰串级的响应。
	切换瞬间清积分和输出，避免退出直控后PID带着旧状态跳变。*/
	AutoDirect = (Throttle < PID_MOTOR_MIN_THROTTLE) ? 1 : 0;
	DirectNow  = (DirectDebug || AutoDirect) ? 1 : 0;
	if (DirectNow != NoThrottleDirect)
	{
		PID_Reset();
		NoThrottleDirect = DirectNow;
	}
	if (DirectDebug)	/*手动全直控才清三轴出力；自动直控下俯仰出力由下方串级实时刷新*/
	{
		PID_PitchOut = 0.0f;
		PID_RollOut = 0.0f;
		PID_YawOut = 0.0f;
	}
#endif

#if (PID_DIRECT_WHEN_NO_THROTTLE)
	if (!DirectDebug)	/*手动直控时跳过串级；无油门自动直控下串级仍运行（俯仰PID保持使能）*/
#endif
	{
	/*-------------------- 俯仰串级 --------------------*/
	if (InnerDebugPitch)
	{
		/*内环调试：目标值直接作为角速度目标（°/s）*/
		PitchRateSet = PitchSet;
		PID_PitchOut = PID_Calc(&Ring[PID_PITCH_INNER], PitchRateSet, GyroRateY, dt, 0);
	}
	else
	{
		PitchRateSet = PID_Calc(&Ring[PID_PITCH_OUTER], PitchSet, Pitch, dt, 0);
		PitchRateSet = PID_Limit(PitchRateSet, -PID_RATE_MAX, PID_RATE_MAX);
		PID_PitchOut = PID_Calc(&Ring[PID_PITCH_INNER], PitchRateSet, GyroRateY, dt, 0);
	}

	/*-------------------- 横滚串级 --------------------*/
	if (InnerDebugRoll)
	{
		RollRateSet = RollSet;
		PID_RollOut = PID_Calc(&Ring[PID_ROLL_INNER], RollRateSet, GyroRateX, dt, 0);
	}
	else
	{
		RollRateSet = PID_Calc(&Ring[PID_ROLL_OUTER], RollSet, Roll, dt, 0);
		RollRateSet = PID_Limit(RollRateSet, -PID_RATE_MAX, PID_RATE_MAX);
		PID_RollOut = PID_Calc(&Ring[PID_ROLL_INNER], RollRateSet, GyroRateX, dt, 0);
	}

	/*-------------------- 偏航串级（外环用融合航向，内环用陀螺角速度） --------------------
	  外环的反馈必须是姿态估计器融合后的 Yaw（陀螺积分提供高频、磁罗盘提供绝对基准），
	  不能直接拿磁罗盘原始航向喂进 PID：
	    - 裸磁罗盘只有10Hz刷新（QMC5883 CTRL1=0x11，ODR=10Hz）且带低通延迟和噪声，
	      直接进 200Hz 的环相当于给反馈串了一个大延迟+阶梯信号，必然抖或振荡；
	    - 裸陀螺会漂，单靠它做外环会缓慢偏航。
	  两者在 Attitude_UpdateData() 里做过互补滤波（ATTITUDE_MAG_GAIN），
	  所以这里直接取 Yaw 即可，磁罗盘的影响已经以"绝对基准"的形式体现在里面。*/
	if (InnerDebugYaw)
	{
		YawRateSet = YawSet;
		PID_YawOut = PID_Calc(&Ring[PID_YAW_INNER], YawRateSet, GyroRateZ, dt, 0);
	}
	else
	{
		YawRateSet = PID_Calc(&Ring[PID_YAW_OUTER], YawSet, Yaw, dt, 1);	/*误差按±180归一化*/
		YawRateSet = PID_Limit(YawRateSet, -PID_RATE_MAX, PID_RATE_MAX);
		PID_YawOut = PID_Calc(&Ring[PID_YAW_INNER], YawRateSet, GyroRateZ, dt, 0);
	}
	}

	/*-------------------- 混控输出（俯仰/横滚/偏航 -> 4个执行器） --------------------*/
	{
		float PitchDeflect;
		float AbsPitch;
		float Room;
		float YawDemand;
		float RollDemand;
		float YawDiff;
		float RollDiff;
		float Det;
		float YawOffset;

		/*1. 需求归一化：把PID输出换算成"°舵机差动当量"和"%差速当量"*/
		PitchDeflect = PID_Limit(PID_PITCH_SERVO_GAIN * PID_PitchOut,
								 -PID_SERVO_MAX_DEFLECT, PID_SERVO_MAX_DEFLECT);
		YawDemand  = PID_YAW_SERVO_GAIN  * PID_YawOut;		/*偏航需求，单位：°*/
		RollDemand = PID_ROLL_MOTOR_GAIN * PID_RollOut;		/*滚转需求，单位：%*/

		/*2. 解耦混控矩阵求逆：一次解出舵机差动量和电机差速量。
		     偏航里电机承担的那一份、横滚里舵机承担的那一份都会自动出现，
		     这样两者是"协同出力 + 互相抵消耦合"，而不是各管一摊*/
		Det = PID_E_S_ROLL * PID_E_M_YAW - PID_E_M_ROLL * PID_E_S_YAW;
		if (Det > -PID_MIX_DET_MIN && Det < PID_MIX_DET_MIN)
		{
			/*奇异保护：退回"舵机只管偏航、电机只管横滚"的不耦合分配*/
			YawDiff  = YawDemand;
			RollDiff = RollDemand;
		}
		else
		{
			YawDiff  = (PID_E_M_YAW  * RollDemand - PID_E_M_ROLL * YawDemand) / Det;
			RollDiff = (PID_E_S_ROLL * YawDemand  - PID_E_S_YAW  * RollDemand) / Det;
		}

		/*3. 舵机：差动量按"俯仰用掉后剩下的行程"限幅。
		     不能对两个舵机各自钳位到±40°，否则俯仰一饱和差动就被吃光，
		     表现为"俯仰满舵时方向舵失效"*/
		AbsPitch = (PitchDeflect < 0.0f) ? -PitchDeflect : PitchDeflect;
		Room = PID_SERVO_MAX_DEFLECT - AbsPitch;

		YawDiff = PID_Limit(YawDiff, -Room, Room);

#if (PID_DIRECT_WHEN_NO_THROTTLE)
		if (DirectDebug)
		{
			/*手动地面直控：三轴全直控，角度指令直接变成执行器量。
			  俯仰30° -> 两舵机同向偏30°；偏航30° -> 两舵机差动30°。
			  横滚靠电机差速，无油门时没有权限，直接清零。*/
			PitchDeflect = PID_Limit(PitchSet,
			                         -PID_SERVO_MAX_DEFLECT, PID_SERVO_MAX_DEFLECT);
			AbsPitch = (PitchDeflect < 0.0f) ? -PitchDeflect : PitchDeflect;
			Room = PID_SERVO_MAX_DEFLECT - AbsPitch;
			YawOffset = PID_Wrap180(PID_YawSet - PID_YawBase);
			YawDiff = PID_Limit(YawOffset, -Room, Room);
			RollDiff = 0.0f;
		}
		else if (AutoDirect)
		{
			/*无油门自动直控：俯仰保持PID出力（PitchDeflect上面已按PID算好），
			  偏航直跟航向偏移、横滚无权限清零*/
			Room = PID_SERVO_MAX_DEFLECT - AbsPitch;
			YawOffset = PID_Wrap180(PID_YawSet - PID_YawBase);
			YawDiff = PID_Limit(YawOffset, -Room, Room);
			RollDiff = 0.0f;
		}
#endif

		/*4. 合成舵机：左舵 = 俯仰 + 差动，右舵 = 俯仰 - 差动
		      差动的 +/- 是【偏航闭环极性】旋钮：若实测偏航指令+/- 让舵面统一打向同一侧
		      （正反馈、机身只往一个方向偏），把下面两行的 +/- 整体互换即可*/
		ServoLeft  = PitchDeflect - YawDiff;
		ServoRight = PitchDeflect + YawDiff;

		/*输出时乘上各自的方向标定系数：
		  - 两个舵机同向安装（角度增大都对应舵面同向偏）：两个 DIR 都保持 +1
		  - 两个舵机镜像安装（一个角度增大舵面向上、另一个向下）：把对应 DIR 改成 -1
		  由于 DIR 同时作用在俯仰和偏航分量上，标定好俯仰之后，
		  偏航的差动关系会自动保持正确（一上一下），不需要再单独调。*/
		PWM4_SetServoAngle(SERVO_1, PID_SERVO_MID + SERVO_1_DIR * ServoLeft);
		PWM4_SetServoAngle(SERVO_2, PID_SERVO_MID + SERVO_2_DIR * ServoRight);

		/*5. 电机：基油门 + 差速量（差速里已经包含混控矩阵分配给电机的偏航那一份）
		     不能对左右两侧各自钳位到0~100%，那样被削平的一侧会把平均油门抬高，
		     差速退化成"只增推不减速"，表现为"没加油门电机却转起来"。
		     所以先按差速上限限幅，再按基油门两侧的余量对称限幅，
		     保证左右都在0~100%内，且两侧平均值始终等于设定油门。*/
		if (Throttle < PID_MOTOR_MIN_THROTTLE)
		{
			/*低于起转门槛：两侧都停转，差速不输出*/
			MotorLeft  = 0.0f;
			MotorRight = 0.0f;
		}
		else
		{
			float ThrottleRoom;

			/*1. 按差速上限限幅：限制最大权限，防止打满*/
			RollDiff = PID_Limit(RollDiff, -PID_ROLL_DIFF_MAX, PID_ROLL_DIFF_MAX);

			/*2. 再按"基油门到0和100%两侧的余量"限幅：左右不越界，平均值不变*/
			ThrottleRoom = (Throttle < (100.0f - Throttle)) ? Throttle : (100.0f - Throttle);
			RollDiff = PID_Limit(RollDiff, -ThrottleRoom, ThrottleRoom);

			MotorLeft  = Throttle + RollDiff;
			MotorRight = Throttle - RollDiff;
		}
	}

	PWM4_SetEscThrottle(ESC_1, MotorLeft);
	PWM4_SetEscThrottle(ESC_2, MotorRight);
}
