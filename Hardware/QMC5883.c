#include "stm32f10x.h"                  // Device header
#include <math.h>
#include "Delay.h"
#include "MyI2C.h"
#include "QMC5883.h"

/*QMC5883L的I2C从机地址（7位地址），读写时需左移1位并或上方向位*/
#define QMC5883_ADDRESS		0x0D

/*寄存器地址（参考QMC5883L数据手册）*/
#define QMC5883_XOUT_L		0x00		//X轴数据低8位
#define QMC5883_XOUT_H		0x01		//X轴数据高8位
#define QMC5883_YOUT_L		0x02		//Y轴数据低8位
#define QMC5883_YOUT_H		0x03		//Y轴数据高8位
#define QMC5883_ZOUT_L		0x04		//Z轴数据低8位
#define QMC5883_ZOUT_H		0x05		//Z轴数据高8位
#define QMC5883_STATUS		0x06		//状态寄存器，bit0为DRDY，为1表示数据就绪
#define QMC5883_CTRL1		0x09		//控制寄存器1
#define QMC5883_CTRL2		0x0A		//控制寄存器2
#define QMC5883_SETRESET	0x0B		//SET/RESET周期寄存器

/*校准参数*/
#define QMC5883_CALIB_TIMES			700		//校准采样次数
#define QMC5883_CALIB_INTERVAL_MS	20		//校准采样间隔，单位：ms（总时长约14秒）
#define QMC5883_CALIB_MIN_RADIUS	200.0f	//各轴变化半径的最小值，小于该值认为没有转动，校准无效
#define QMC5883_SOFT_IRON			0		//1=同时做软磁校准（需在三维方向上都翻动模块），0=只做硬磁校准

#define QMC5883_DEG_TO_RAD			0.01745329f
#define QMC5883_RAD_TO_DEG			57.29578f

/*航向角方向约定：若实际转动方向与读数相反，把此宏改为1*/
#define QMC5883_HEADING_REVERSE		0

/*==================== 输出低通滤波（抑制航向角抖动）====================
  磁罗盘原始数据带高频噪声，直接解算航向会来回跳。
  这里对校准后的三轴做一阶IIR低通：
      y[n] = ALPHA * y[n-1] + (1 - ALPHA) * x[n]
  ALPHA 越大越平滑、延迟越大。Task_Mag 周期50ms，取0.7对应时间常数约140ms。
  注意：过滤的是X/Y/Z本身，不是角度，所以不存在0°/360°环绕问题。
  ====================================================================*/
#define QMC5883_LPF_ALPHA			0.7f

static float MagFiltX = 0.0f;
static float MagFiltY = 0.0f;
static float MagFiltZ = 0.0f;
static uint8_t MagFiltFirst = 1;

/*滤波后的磁场模长（诊断用）：校准正常时应接近当地地磁模长
  本模块±8G量程约3000LSB/Gauss，地磁约0.5Gauss -> 约1500LSB；
  明显偏大(如>3000)说明硬磁零偏没扣干净，或附近有磁铁/电机/大电流线*/
float MagFieldStrength = 0.0f;

/*硬磁零偏（校准结果），单位：LSB，可在Debug窗口中观察*/
int16_t MagOffsetX = 0;
int16_t MagOffsetY = 0;
int16_t MagOffsetZ = 0;

/*软磁比例系数（校准结果），未校准时为1*/
static float MagScaleX = 1.0f;
static float MagScaleY = 1.0f;
static float MagScaleZ = 1.0f;

/*校准是否有效，1=已校准*/
uint8_t MagCalibrated = 0;

/**
  * 函    数：QMC5883L写寄存器
  * 参    数：RegAddress 寄存器地址，范围：0x00~0x0B
  * 参    数：Data 要写入的数据，范围：0x00~0xFF
  * 返 回 值：无
  */
static void QMC5883_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	MyI2C_Start();										//起始条件
	MyI2C_SendByte((QMC5883_ADDRESS << 1) | 0x00);		//发送从机地址，方向为写
	MyI2C_ReceiveAck();									//接收应答
	MyI2C_SendByte(RegAddress);							//发送寄存器地址
	MyI2C_ReceiveAck();									//接收应答
	MyI2C_SendByte(Data);								//发送数据
	MyI2C_ReceiveAck();									//接收应答
	MyI2C_Stop();										//终止条件
}

/**
  * 函    数：QMC5883L读寄存器（单个）
  * 参    数：RegAddress 寄存器地址，范围：0x00~0x0B
  * 返 回 值：读取到的寄存器数据
  */
static uint8_t QMC5883_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;
	
	MyI2C_Start();										//起始条件
	MyI2C_SendByte((QMC5883_ADDRESS << 1) | 0x00);		//发送从机地址，方向为写
	MyI2C_ReceiveAck();									//接收应答
	MyI2C_SendByte(RegAddress);							//发送要读取的寄存器地址
	MyI2C_ReceiveAck();									//接收应答
	
	MyI2C_Start();										//重复起始条件
	MyI2C_SendByte((QMC5883_ADDRESS << 1) | 0x01);		//发送从机地址，方向为读
	MyI2C_ReceiveAck();									//接收应答
	Data = MyI2C_ReceiveByte();							//接收一个字节数据
	MyI2C_SendAck(1);									//发送非应答，表示读取结束
	MyI2C_Stop();										//终止条件
	
	return Data;
}

/**
  * 函    数：QMC5883L连续读寄存器（地址自动递增）
  * 参    数：RegAddress 起始寄存器地址
  * 参    数：Data 读取数据的存放数组
  * 参    数：Count 要读取的字节数
  * 返 回 值：无
  * 说    明：一次性读完XYZ三轴数据，比逐个字节读取快，也能保证三个轴是同一时刻的采样值
  */
static void QMC5883_ReadRegs(uint8_t RegAddress, uint8_t *Data, uint8_t Count)
{
	uint8_t i;
	
	MyI2C_Start();										//起始条件
	MyI2C_SendByte((QMC5883_ADDRESS << 1) | 0x00);		//发送从机地址，方向为写
	MyI2C_ReceiveAck();									//接收应答
	MyI2C_SendByte(RegAddress);							//发送起始寄存器地址
	MyI2C_ReceiveAck();									//接收应答
	
	MyI2C_Start();										//重复起始条件
	MyI2C_SendByte((QMC5883_ADDRESS << 1) | 0x01);		//发送从机地址，方向为读
	MyI2C_ReceiveAck();									//接收应答
	
	for (i = 0; i < Count; i ++)
	{
		Data[i] = MyI2C_ReceiveByte();					//接收一个字节数据
		if (i == Count - 1)
		{
			MyI2C_SendAck(1);							//最后一个字节后发送非应答
		}
		else
		{
			MyI2C_SendAck(0);							//其余字节发送应答，继续接收
		}
	}
	MyI2C_Stop();										//终止条件
}

/*撕裂重读次数（调试用）：每次发现"两次读数不一致"就加1。
  静止放置时大量增长 -> 读取确实在不断撕裂；
  几乎不增长但MX/MY/MZ仍乱跳 -> 不是撕裂，是电源/上拉/磁干扰问题。
  注意：快速转动模块时磁场本来就变化快，这个值也会涨，属于正常现象。*/
uint32_t QMC5883_RetryCount = 0;

/*两次读数允许的最大差值（LSB）：静止时地磁几乎不变，噪声一般在±50以内；
  撕裂造成的跳变是256的整数倍，用200作阈值可以可靠区分*/
#define QMC5883_STABLE_TOL		200

/**
  * 函    数：QMC5883L读取三轴原始数据（不做任何校准）
  * 参    数：MagX MagY MagZ 三轴原始数据，使用输出参数的形式返回
  * 返 回 值：无
  * 说    明：【抗数据撕裂】
  *           软件I2C连续读6个字节约需2ms，而芯片在连续模式下会不断把新采样写进
  *           数据寄存器。如果读取过程正好跨过芯片刷新时刻，X/Y/Z的低字节和高字节
  *           就来自两次不同的采样，拼出来的值会突然跳一大截，跳变量通常是256的
  *           整数倍 —— 这是"静止时MX/MY/MZ无规律跳动"最常见的原因。
  *
  *           判断方法：连续读两次，比较结果。
  *             两次接近  -> 数据可信，采用
  *             两次差很多 -> 其中一次撕裂，重读，最多重试3次
  *
  *           为什么不看DRDY：QMC5883L在连续测量模式下DRDY位会被芯片持续置1
  *           （读数据寄存器后芯片马上又开始下一次转换），用它判断"读取期间是否
  *           被刷新"会几乎每次都判为撕裂，导致重读计数虚高、白白多花时间。
  */
static void QMC5883_GetRawData(int16_t *MagX, int16_t *MagY, int16_t *MagZ)
{
	uint8_t Data[6];
	int16_t X, Y, Z;
	int16_t PrevX = 0, PrevY = 0, PrevZ = 0;
	int16_t dX, dY, dZ;
	uint8_t i;
	
	for (i = 0; i < 3; i ++)
	{
		/*从X轴低8位开始连续读取6个字节*/
		QMC5883_ReadRegs(QMC5883_XOUT_L, Data, 6);
		
		X = (int16_t)(Data[0] | (Data[1] << 8));
		Y = (int16_t)(Data[2] | (Data[3] << 8));
		Z = (int16_t)(Data[4] | (Data[5] << 8));
		
		if (i > 0)						//从第二次读开始，和上一次比较
		{
			dX = X - PrevX; if (dX < 0) {dX = -dX;}
			dY = Y - PrevY; if (dY < 0) {dY = -dY;}
			dZ = Z - PrevZ; if (dZ < 0) {dZ = -dZ;}
			
			if (dX <= QMC5883_STABLE_TOL && dY <= QMC5883_STABLE_TOL && dZ <= QMC5883_STABLE_TOL)
			{
				break;					//两次一致，本次数据可信
			}
			QMC5883_RetryCount ++;		//不一致，说明撕裂，重读
		}
		
		PrevX = X;
		PrevY = Y;
		PrevZ = Z;
	}
	
	*MagX = X;							//采用最后一次读到的值
	*MagY = Y;
	*MagZ = Z;
}

/**
  * 函    数：QMC5883L初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：初始化软件I2C引脚，并配置磁罗盘为连续测量模式；
  *           若模块未接好，本函数不会卡死，只是配置无效
  */
void QMC5883_Init(void)
{
	MyI2C_Init();									//软件I2C初始化，SCL->PB12，SDA->PB13
	
	QMC5883_WriteReg(QMC5883_CTRL2, 0x80);			//控制寄存器2，软复位
	Delay_ms(10);									//等待复位完成
	QMC5883_WriteReg(QMC5883_SETRESET, 0x01);		//SET/RESET周期寄存器，推荐配置
	QMC5883_WriteReg(QMC5883_CTRL1, 0x11);			//控制寄存器1：OSR=512，量程=±8G，输出速率=10Hz，连续测量模式
													//说明：撕裂概率 ≈ 读取耗时 / 刷新周期。
													//      200Hz(5ms刷新)：2ms/5ms ≈ 40%
													//       50Hz(20ms刷新)：2ms/20ms ≈ 10%
													//       10Hz(100ms刷新)：2ms/100ms ≈ 2%
													//      再叠加下面的双读比对，漏检概率可降到万分之一以下。
													//      10Hz对磁罗盘足够（它本来就不需要快），飞控航向更新20Hz不受影响。
}

/**
  * 函    数：QMC5883L获取三轴数据（已校准）
  * 参    数：MagX MagY MagZ 三轴磁力数据，使用输出参数的形式返回，范围：-32768~32767
  * 返 回 值：无
  * 说    明：已扣除硬磁零偏并修正软磁比例，航向角解算必须用本函数的数据；
  *           1LSB ≈ 1/3000 Gauss（±8G量程）
  */
void QMC5883_GetData(int16_t *MagX, int16_t *MagY, int16_t *MagZ)
{
	int16_t RawX, RawY, RawZ;
	
	QMC5883_GetRawData(&RawX, &RawY, &RawZ);
	
	float X, Y, Z;

	/*1. 扣硬磁零偏 + 软磁比例*/
	X = (float)(RawX - MagOffsetX) * MagScaleX;
	Y = (float)(RawY - MagOffsetY) * MagScaleY;
	Z = (float)(RawZ - MagOffsetZ) * MagScaleZ;

	/*2. 一阶低通滤波（IIR）：抑制磁罗盘高频噪声，让航向角不抖
	     首次运行直接用当前值初始化，避免从0缓慢爬升*/
	if (MagFiltFirst)
	{
		MagFiltX = X;
		MagFiltY = Y;
		MagFiltZ = Z;
		MagFiltFirst = 0;
	}
	else
	{
		MagFiltX = QMC5883_LPF_ALPHA * MagFiltX + (1.0f - QMC5883_LPF_ALPHA) * X;
		MagFiltY = QMC5883_LPF_ALPHA * MagFiltY + (1.0f - QMC5883_LPF_ALPHA) * Y;
		MagFiltZ = QMC5883_LPF_ALPHA * MagFiltZ + (1.0f - QMC5883_LPF_ALPHA) * Z;
	}

	*MagX = (int16_t)MagFiltX;
	*MagY = (int16_t)MagFiltY;
	*MagZ = (int16_t)MagFiltZ;

	/*3. 磁场强度（诊断用）：校准正常时应接近当地地磁模长*/
	MagFieldStrength = sqrtf(MagFiltX * MagFiltX + MagFiltY * MagFiltY + MagFiltZ * MagFiltZ);
}

/**
  * 函    数：QMC5883L获取状态寄存器
  * 参    数：无
  * 返 回 值：状态寄存器的值，bit0为DRDY，为1表示有新数据；bit1为OVL，为1表示数据溢出
  */
uint8_t QMC5883_GetStatus(void)
{
	return QMC5883_ReadReg(QMC5883_STATUS);
}

/*==================== 上电自检（调试用）====================*/
uint8_t QMC5883_ST_Ctrl1 = 0;
uint8_t QMC5883_ST_Status = 0;
int16_t QMC5883_ST_X = 0;
int16_t QMC5883_ST_Y = 0;
int16_t QMC5883_ST_Z = 0;

/**
  * 函    数：磁罗盘上电自检
  * 参    数：无
  * 返 回 值：无
  * 说    明：回读CTRL1（初始化时刚写入0x11）和STATUS，再读一次原始三轴数据。
  *           结果全部放在上面的全局变量里，Watch窗口直接观察即可判断I2C是否通信正常：
  *           能读回0x11 -> 通信正常；读到0xFF -> 器件没应答。
  */
void QMC5883_SelfTest(void)
{
	QMC5883_ST_Ctrl1 = QMC5883_ReadReg(QMC5883_CTRL1);
	QMC5883_ST_Status = QMC5883_ReadReg(QMC5883_STATUS);
	QMC5883_GetRawData(&QMC5883_ST_X, &QMC5883_ST_Y, &QMC5883_ST_Z);
}

/*==================== 软件I2C总线扫描（调试用）====================*/
uint8_t QMC5883_ScanHit[16] = {0};		/*有应答的7位器件地址（最多记录16个）*/
uint8_t QMC5883_ScanCount = 0;			/*扫描到的器件数量*/

/**
  * 函    数：扫描软件I2C总线（PB12/PB13）上所有从机地址
  * 参    数：无
  * 返 回 值：无
  * 说    明：结果放在 QMC5883_ScanHit[] 和 QMC5883_ScanCount 里，Watch窗口观察：
  *           QMC5883_ScanCount == 0
  *               -> 总线上一个器件都没有：接线/供电/共地/上拉电阻问题
  *           QMC5883_ScanHit[0] == 0x0D
  *               -> 正常，就是QMC5883L
  *           QMC5883_ScanHit[0] == 0x2C
  *               -> 模块上是QMC5883P（不是L），地址和寄存器都不一样，需要改驱动
  */
void QMC5883_BusScan(void)
{
	uint8_t addr;

	QMC5883_ScanCount = 0;

	for (addr = 0x01; addr < 0x7F; addr ++)
	{
		MyI2C_Start();
		MyI2C_SendByte((uint8_t)(addr << 1));		/*发送地址，写方向*/
		if (MyI2C_ReceiveAck() == 0)				/*0 = 从机应答*/
		{
			if (QMC5883_ScanCount < 16)
			{
				QMC5883_ScanHit[QMC5883_ScanCount] = addr;
				QMC5883_ScanCount ++;
			}
		}
		MyI2C_Stop();
	}
}

/*分步校准用的中间状态：各轴的采样极值、已完成采样次数*/
static int16_t CalibMinX, CalibMaxX;
static int16_t CalibMinY, CalibMaxY;
static int16_t CalibMinZ, CalibMaxZ;
/*校准进度计数（调试用）：上电校准期间从0累加到QMC5883_CALIB_TIMES(=700)。
  暴露成全局变量，方便在Keil的Watch窗口直接观察校准进度，不用接OLED也能知道
  什么时候开始转、转到多少结束（到700即校准完成，可停止转动）。*/
uint16_t QMC5883_CalibCount = 0;

/**
  * 函    数：磁罗盘分步校准——开始
  * 参    数：无
  * 返 回 值：无
  * 说    明：清零采样极值，之后循环调用QMC5883_CalibUpdate()完成采样
  */
void QMC5883_CalibStart(void)
{
	CalibMinX = 32767; CalibMaxX = -32768;
	CalibMinY = 32767; CalibMaxY = -32768;
	CalibMinZ = 32767; CalibMaxZ = -32768;
	QMC5883_CalibCount = 0;
}

/**
  * 函    数：磁罗盘分步校准——由采样极值计算零偏
  * 参    数：无
  * 返 回 值：无
  * 说    明：1. 无干扰时三轴读数是以0为圆心的球（圆），受硬磁干扰后球心偏移，
  *              球心即零偏 = (最大值 + 最小值) / 2；
  *           2. 只做水平转圈可以求出X、Y轴零偏，即可满足水平航向角解算；
  *              若要同时求出Z轴零偏（用于倾角补偿），需把模块在三维各方向都翻动到
  */
static void QMC5883_CalibCompute(void)
{
	float RadiusX, RadiusY, RadiusZ;				//各轴变化半径
#if QMC5883_SOFT_IRON
	float AvgRadius;								//只有开启软磁校准（QMC5883_SOFT_IRON=1）时才用到
#endif
	
	RadiusX = (CalibMaxX - CalibMinX) / 2.0f;
	RadiusY = (CalibMaxY - CalibMinY) / 2.0f;
	RadiusZ = (CalibMaxZ - CalibMinZ) / 2.0f;
	
	/*判断校准是否有效：校准时若没有转动模块，X、Y轴的变化量会非常小*/
	if (RadiusX < QMC5883_CALIB_MIN_RADIUS || RadiusY < QMC5883_CALIB_MIN_RADIUS)
	{
		MagOffsetX = 0;
		MagOffsetY = 0;
		MagOffsetZ = 0;
		MagScaleX = 1.0f;
		MagScaleY = 1.0f;
		MagScaleZ = 1.0f;
		MagCalibrated = 0;
		return;
	}
	
	/*硬磁零偏 = 圆心 = (最大值 + 最小值) / 2*/
	MagOffsetX = (CalibMaxX + CalibMinX) / 2;
	MagOffsetY = (CalibMaxY + CalibMinY) / 2;
	
	if (RadiusZ >= (RadiusX + RadiusY) * 0.25f)
	{
		MagOffsetZ = (CalibMaxZ + CalibMinZ) / 2;	//Z轴充分翻动过，零偏可信
	}
	else
	{
		/*只做了水平旋转时，Z轴读数几乎不变，此时Z轴零偏无法观测，
		  若强行减掉会把地磁的竖直分量一起减掉，故保持0*/
		MagOffsetZ = 0;
	}
	
#if QMC5883_SOFT_IRON
	/*软磁比例系数：把三个轴的变化半径统一到平均半径，消除椭球畸变
	  （需要校准时把模块在三维各方向都翻动到，否则Z轴半径偏小会被过度放大）*/
	AvgRadius = (RadiusX + RadiusY + RadiusZ) / 3.0f;
	MagScaleX = AvgRadius / RadiusX;
	MagScaleY = AvgRadius / RadiusY;
	MagScaleZ = AvgRadius / RadiusZ;
#else
	MagScaleX = 1.0f;
	MagScaleY = 1.0f;
	MagScaleZ = 1.0f;
#endif
	
	MagCalibrated = 1;
}

/**
  * 函    数：磁罗盘分步校准——采样一次
  * 参    数：无
  * 返 回 值：剩余采样次数，返回0表示校准已完成（零偏已自动生效）
  * 说    明：1. 本函数内部已按采样间隔做了延时，调用者只需循环调用即可，
  *              总时长固定（采样次数 × 采样间隔），与调用者的循环速度无关；
  *           2. 调用间隙可以正常刷新OLED等显示，用于提示校准进度；
  *           3. 校准时请缓慢、均匀地转动模块，并远离电机、扬声器、螺丝刀等
  *              铁磁物体和大电流导线
  */
uint16_t QMC5883_CalibUpdate(void)
{
	int16_t RawX, RawY, RawZ;
	
	if (QMC5883_CalibCount >= QMC5883_CALIB_TIMES)			//已经采样完成
	{
		return 0;
	}
	
	QMC5883_GetRawData(&RawX, &RawY, &RawZ);		//采集一次原始数据
	
	if (RawX < CalibMinX) {CalibMinX = RawX;}
	if (RawX > CalibMaxX) {CalibMaxX = RawX;}
	if (RawY < CalibMinY) {CalibMinY = RawY;}
	if (RawY > CalibMaxY) {CalibMaxY = RawY;}
	if (RawZ < CalibMinZ) {CalibMinZ = RawZ;}
	if (RawZ > CalibMaxZ) {CalibMaxZ = RawZ;}
	
	QMC5883_CalibCount ++;
	Delay_ms(QMC5883_CALIB_INTERVAL_MS);			//按固定间隔采样，保证总时长稳定
	
	if (QMC5883_CalibCount >= QMC5883_CALIB_TIMES)			//采样结束，计算零偏
	{
		QMC5883_CalibCompute();
		return 0;
	}
	
	return QMC5883_CALIB_TIMES - QMC5883_CalibCount;		//返回剩余采样次数
}

/**
  * 函    数：磁罗盘校准（阻塞式，约14秒）
  * 参    数：无
  * 返 回 值：无
  * 说    明：需要在校准期间显示进度（如OLED提示）时，请改用
  *           QMC5883_CalibStart() + QMC5883_CalibUpdate() 分步调用
  */
void QMC5883_Calibrate(void)
{
	QMC5883_CalibStart();
	
	while (QMC5883_CalibUpdate() != 0)				//反复采样，直到校准完成
	{
		/*空循环等待采样完成*/
	}
}

/**
  * 函    数：手动设置硬磁零偏
  * 参    数：OffX OffY OffZ 三个轴的零偏，单位：LSB
  * 返 回 值：无
  * 说    明：校准一次后，把Debug窗口里MagOffsetX/Y/Z的值填到这里（放在QMC5883_Init之后），
  *           就可以不再每次上电都做校准，也便于比较
  */
void QMC5883_SetOffset(int16_t OffX, int16_t OffY, int16_t OffZ)
{
	MagOffsetX = OffX;
	MagOffsetY = OffY;
	MagOffsetZ = OffZ;
	MagCalibrated = 1;
	MagFiltFirst = 1;			/*零偏变了，滤波器重新以新数据初始化，避免跳变*/
}

/**
  * 函    数：由已知的磁罗盘数据解算航向角
  * 参    数：MagX MagY MagZ 已校准的三轴磁力数据
  * 参    数：Pitch Roll 俯仰角、横滚角，单位：度
  * 返 回 值：航向角，单位：度，范围0~360，0为正北（磁北），顺时针增大
  * 说    明：1. Pitch、Roll传0表示模块水平放置，此时不解算倾角补偿，读数最稳定；
  *           2. 传入MPU6050解算出的姿态角后会自动做倾角补偿，模块倾斜时也能得到正确航向，
  *              但动态晃动时加速度计的噪声会串进航向角；
  *           3. 结果为磁北航向，要得到真北还需加上当地磁偏角（我国约为-11°~+6°）
  */
float QMC5883_GetHeadingFromData(int16_t MagX, int16_t MagY, int16_t MagZ, float Pitch, float Roll)
{
	float X, Y, Z;
	float SinP, CosP, SinR, CosR;
	float Xh, Yh;
	float Heading;
	
	X = (float)MagX;
	Y = (float)MagY;
	Z = (float)MagZ;
	
	if (Pitch == 0.0f && Roll == 0.0f)
	{
		/*水平放置：直接使用水平面的两个分量*/
		Xh = X;
		Yh = Y;
	}
	else
	{
		SinP = sinf(Pitch * QMC5883_DEG_TO_RAD);
		CosP = cosf(Pitch * QMC5883_DEG_TO_RAD);
		SinR = sinf(Roll * QMC5883_DEG_TO_RAD);
		CosR = cosf(Roll * QMC5883_DEG_TO_RAD);
		
		/*倾角补偿：把磁力矢量旋转投影到水平面*/
		Xh = X * CosP + Z * SinP;
		Yh = X * SinR * SinP + Y * CosR - Z * SinR * CosP;
	}
	
#if QMC5883_HEADING_REVERSE
	Heading = atan2f(-Yh, Xh) * QMC5883_RAD_TO_DEG;
#else
	Heading = atan2f(Yh, Xh) * QMC5883_RAD_TO_DEG;
#endif
	
	while (Heading < 0.0f)							//归一化到0~360°
	{
		Heading += 360.0f;
	}
	while (Heading >= 360.0f)
	{
		Heading -= 360.0f;
	}
	
	return Heading;
}

/**
  * 函    数：读取磁罗盘并解算航向角
  * 参    数：Pitch Roll 俯仰角、横滚角，单位：度，水平放置时传0
  * 返 回 值：航向角，单位：度，范围0~360
  * 说    明：内部会自动读取一次磁罗盘，主循环若已经读取过数据，请改用QMC5883_GetHeadingFromData
  */
float QMC5883_GetHeading(float Pitch, float Roll)
{
	int16_t MagX, MagY, MagZ;
	
	QMC5883_GetData(&MagX, &MagY, &MagZ);
	
	return QMC5883_GetHeadingFromData(MagX, MagY, MagZ, Pitch, Roll);
}
