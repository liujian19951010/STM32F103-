#include "stm32f10x.h"                  // Device header
#include <math.h>
#include "Delay.h"
#include "SoftI2C.h"
#include "BMP280.h"

/*从机地址：模块上SDO接GND时为0x76，接VCC时为0x77（市售模块一般默认0x76）*/
#define BMP280_ADDRESS			0x76

/*寄存器地址（参考BMP280数据手册）*/
#define BMP280_CHIP_ID			0xD0		//芯片ID寄存器，BMP280为0x58，BME280为0x60
#define BMP280_RESET			0xE0		//复位寄存器，写0xB6复位
#define BMP280_STATUS			0xF3		//状态寄存器
#define BMP280_CTRL_MEAS		0xF4		//测量配置寄存器
#define BMP280_CONFIG			0xF5		//配置寄存器
#define BMP280_PRESS_MSB		0xF7		//气压数据，0xF7~0xF9共3字节
#define BMP280_TEMP_MSB			0xFA		//温度数据，0xFA~0xFC共3字节
#define BMP280_CALIB			0x88		//校准参数，0x88~0xA1共26字节

/*校准参数，上电时从芯片中读出，温度、气压补偿必须用到*/
static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;

/*温度补偿的中间量，气压补偿需要用到（由温度补偿算出）*/
static int32_t t_fine = 0;

/*模块是否在线标志*/
uint8_t BMP280_Online = 0;

/*高度换算的参考气压，单位：Pa；默认101325Pa即标准海平面气压*/
uint32_t AltitudeRefPressure = 101325;

/**
  * 函    数：BMP280写寄存器
  * 参    数：RegAddress 寄存器地址
  * 参    数：Data 要写入的数据，范围：0x00~0xFF
  * 返 回 值：无
  */
static void BMP280_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	SoftI2C_Start();										//起始条件
	SoftI2C_SendByte((BMP280_ADDRESS << 1) | 0x00);			//发送从机地址，方向为写
	SoftI2C_ReceiveAck();									//接收应答
	SoftI2C_SendByte(RegAddress);							//发送寄存器地址
	SoftI2C_ReceiveAck();									//接收应答
	SoftI2C_SendByte(Data);									//发送数据
	SoftI2C_ReceiveAck();									//接收应答
	SoftI2C_Stop();											//终止条件
}

/**
  * 函    数：BMP280读寄存器（单个）
  * 参    数：RegAddress 寄存器地址
  * 返 回 值：读取到的寄存器数据
  */
static uint8_t BMP280_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;
	
	SoftI2C_Start();										//起始条件
	SoftI2C_SendByte((BMP280_ADDRESS << 1) | 0x00);			//发送从机地址，方向为写
	SoftI2C_ReceiveAck();									//接收应答
	SoftI2C_SendByte(RegAddress);							//发送要读取的寄存器地址
	SoftI2C_ReceiveAck();									//接收应答
	
	SoftI2C_Start();										//重复起始条件
	SoftI2C_SendByte((BMP280_ADDRESS << 1) | 0x01);			//发送从机地址，方向为读
	SoftI2C_ReceiveAck();									//接收应答
	Data = SoftI2C_ReceiveByte();							//接收一个字节数据
	SoftI2C_SendAck(1);										//发送非应答，表示读取结束
	SoftI2C_Stop();											//终止条件
	
	return Data;
}

/**
  * 函    数：BMP280连续读寄存器（地址自动递增）
  * 参    数：RegAddress 起始寄存器地址
  * 参    数：Data 读取数据的存放数组
  * 参    数：Count 要读取的字节数
  * 返 回 值：无
  * 说    明：一次传输读完多个字节，用于读校准参数和数据，比逐字节读取快
  */
static void BMP280_ReadRegs(uint8_t RegAddress, uint8_t *Data, uint8_t Count)
{
	uint8_t i;
	
	SoftI2C_Start();										//起始条件
	SoftI2C_SendByte((BMP280_ADDRESS << 1) | 0x00);			//发送从机地址，方向为写
	SoftI2C_ReceiveAck();									//接收应答
	SoftI2C_SendByte(RegAddress);							//发送起始寄存器地址
	SoftI2C_ReceiveAck();									//接收应答
	
	SoftI2C_Start();										//重复起始条件
	SoftI2C_SendByte((BMP280_ADDRESS << 1) | 0x01);			//发送从机地址，方向为读
	SoftI2C_ReceiveAck();									//接收应答
	
	for (i = 0; i < Count; i ++)
	{
		Data[i] = SoftI2C_ReceiveByte();					//接收一个字节数据
		if (i == Count - 1)
		{
			SoftI2C_SendAck(1);								//最后一个字节后发送非应答
		}
		else
		{
			SoftI2C_SendAck(0);								//其余字节发送应答，继续接收
		}
	}
	SoftI2C_Stop();											//终止条件
}

/**
  * 函    数：读取BMP280的校准参数
  * 参    数：无
  * 返 回 值：无
  * 说    明：校准参数是芯片出厂时写好的，各不相同，必须读出后才能做温度、气压补偿
  */
static void BMP280_ReadCalib(void)
{
	uint8_t Data[26];
	
	BMP280_ReadRegs(BMP280_CALIB, Data, 26);				//0x88~0xA1共26字节，低字节在前
	
	dig_T1 = (uint16_t)(Data[0] | (Data[1] << 8));
	dig_T2 = (int16_t)(Data[2] | (Data[3] << 8));
	dig_T3 = (int16_t)(Data[4] | (Data[5] << 8));
	
	dig_P1 = (uint16_t)(Data[6] | (Data[7] << 8));
	dig_P2 = (int16_t)(Data[8] | (Data[9] << 8));
	dig_P3 = (int16_t)(Data[10] | (Data[11] << 8));
	dig_P4 = (int16_t)(Data[12] | (Data[13] << 8));
	dig_P5 = (int16_t)(Data[14] | (Data[15] << 8));
	dig_P6 = (int16_t)(Data[16] | (Data[17] << 8));
	dig_P7 = (int16_t)(Data[18] | (Data[19] << 8));
	dig_P8 = (int16_t)(Data[20] | (Data[21] << 8));
	dig_P9 = (int16_t)(Data[22] | (Data[23] << 8));
	
	/*Data[24]、Data[25]（0xA0、0xA1）在BMP280中保留不用，BME280中为湿度校准H1*/
}

/**
  * 函    数：BMP280温度补偿（BOSCH官方参考算法）
  * 参    数：adc_T 温度的原始数据（20位）
  * 参    数：Temperature 补偿后的温度，单位：0.01℃
  * 返 回 值：无
  * 说    明：计算过程中会更新t_fine，气压补偿需要用到
  */
static void BMP280_CompensateTemperature(int32_t adc_T, int32_t *Temperature)
{
	int32_t var1, var2;
	
	var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
	var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
	
	t_fine = var1 + var2;
	
	*Temperature = (t_fine * 5 + 128) >> 8;					//除以100即为摄氏度
}

/**
  * 函    数：BMP280气压补偿（BOSCH官方参考算法）
  * 参    数：adc_P 气压的原始数据（20位）
  * 参    数：Pressure 补偿后的气压，单位：Pa
  * 返 回 值：无
  * 说    明：1. 计算过程需要64位整数，BMP280的补偿公式在32位上精度不够；
  *           2. BOSCH原始公式的输出是Q24.8格式（即Pa的256倍），
  *              所以最后要右移8位才能得到Pa，漏掉这一步气压会大256倍
  */
static void BMP280_CompensatePressure(int32_t adc_P, uint32_t *Pressure)
{
	long long var1, var2, p;
	
	var1 = ((long long)t_fine) - 128000;
	var2 = var1 * var1 * (long long)dig_P6;
	var2 = var2 + ((var1 * (long long)dig_P5) << 17);
	var2 = var2 + (((long long)dig_P4) << 35);
	var1 = ((var1 * var1 * (long long)dig_P3) >> 8) + ((var1 * (long long)dig_P2) << 12);
	var1 = (((((long long)1) << 47) + var1)) * ((long long)dig_P1) >> 33;
	
	if (var1 == 0)											//公式中var1作为除数，为0时直接返回，避免异常
	{
		*Pressure = 0;
		return;
	}
	
	p = 1048576 - adc_P;
	p = (((p << 31) - var2) * 3125) / var1;
	var1 = (((long long)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
	var2 = (((long long)dig_P8) * p) >> 19;
	p = ((p + var1 + var2) >> 8) + (((long long)dig_P7) << 4);
	
	*Pressure = (uint32_t)(p >> 8);							//公式输出为Q24.8格式（Pa×256），右移8位换算成Pa
}

/**
  * 函    数：BMP280读取芯片ID
  * 参    数：无
  * 返 回 值：芯片ID，BMP280为0x58，BME280为0x60
  */
uint8_t BMP280_GetID(void)
{
	return BMP280_ReadReg(BMP280_CHIP_ID);
}

/**
  * 函    数：BMP280初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：初始化软件I2C引脚，复位芯片，读取校准参数，并配置为连续测量模式；
  *           初始化后会更新BMP280_Online标志，模块未接好时该标志为0
  */
void BMP280_Init(void)
{
	uint8_t ID;
	
	SoftI2C_Init();											//软件I2C初始化，SCL->PA4，SDA->PA5
	
	BMP280_WriteReg(BMP280_RESET, 0xB6);					//写复位寄存器，软复位
	Delay_ms(10);											//等待复位完成
	
	ID = BMP280_GetID();									//读芯片ID，判断模块是否在线
	if (ID == 0x58 || ID == 0x60)							//BMP280或BME280
	{
		BMP280_Online = 1;
	}
	else
	{
		BMP280_Online = 0;
	}
	
	BMP280_ReadCalib();										//读取温度、气压的校准参数
	
	BMP280_WriteReg(BMP280_CONFIG, 0x08);					//配置寄存器：待机时间0.5ms，IIR滤波系数4（抑制气压噪声）
	BMP280_WriteReg(BMP280_CTRL_MEAS, 0x3F);				//测量配置：温度过采样×1，气压过采样×4，正常模式（连续测量）
}

/**
  * 函    数：BMP280读取温度和气压
  * 参    数：Temperature 温度的输出参数，单位：0.01℃（如2536表示25.36℃）
  * 参    数：Pressure 气压的输出参数，单位：Pa（如101325表示1013.25hPa）
  * 返 回 值：0=读取失败（模块未接好或数据无效），1=成功
  */
uint8_t BMP280_GetData(int32_t *Temperature, uint32_t *Pressure)
{
	uint8_t Data[6];
	int32_t adc_P, adc_T;
	
	if (BMP280_Online == 0)									//模块没有检测到，直接返回失败
	{
		return 0;
	}
	
	/*0xF7~0xF9为气压，0xFA~0xFC为温度，共6个字节，一次读完*/
	BMP280_ReadRegs(BMP280_PRESS_MSB, Data, 6);
	
	/*20位原始数据拼接：高12位+中8位+低4位（低字节在前）*/
	adc_P = (int32_t)(((uint32_t)Data[0] << 12) | ((uint32_t)Data[1] << 4) | (Data[2] >> 4));
	adc_T = (int32_t)(((uint32_t)Data[3] << 12) | ((uint32_t)Data[4] << 4) | (Data[5] >> 4));
	
	if (adc_P == 0 || adc_T == 0)							//全0说明数据无效（没接好或芯片未就绪）
	{
		return 0;
	}
	
	BMP280_CompensateTemperature(adc_T, Temperature);		//温度补偿
	BMP280_CompensatePressure(adc_P, Pressure);				//气压补偿（依赖温度补偿算出的t_fine）
	
	return 1;
}

/**
  * 函    数：设置高度换算的参考气压
  * 参    数：Pressure 参考气压，单位：Pa，应传入模块当前位置的实测气压
  * 返 回 值：无
  * 说    明：1. 不调用本函数时，参考气压为默认的101325Pa（标准海平面气压），
  *              此时算出来的高度是海拔高度（绝对值）；
  *           2. 若在开机时传入当前实测气压，则算出来的是相对高度，零点就在开机位置，
  *              这种用法误差最小，常用于无人机定高；
  *           3. 参考气压应取模块静止、气流平稳时的实测值，并且要传非0值
  */
void BMP280_SetAltitudeRef(uint32_t Pressure)
{
	if (Pressure != 0)
	{
		AltitudeRefPressure = Pressure;
	}
}

/**
  * 函    数：由气压换算海拔高度（国际标准大气模型）
  * 参    数：Pressure 实测气压，单位：Pa（BMP280_GetData的输出）
  * 返 回 值：高度，单位：米，可能为负值
  * 说    明：1. 公式：h = 44330 × [1 − (P / P0)^(1/5.255)]，其中P0为参考气压；
  *           2. 该公式按标准大气（海平面15℃）推导，实际温度明显偏离标准大气时会有误差，
  *              要更准需要用实测温度做温压补偿（h = R·T/g × ln(P0/P)）；
  *           3. 气压每变化1Pa约对应8.4cm高度，所以气压噪声会直接体现在高度上，
  *              静止时读数跳动在±1m以内属正常，需要更稳可以对高度再做低通滤波
  */
float BMP280_GetAltitude(uint32_t Pressure)
{
	float Ratio;
	
	if (Pressure == 0 || AltitudeRefPressure == 0)
	{
		return 0.0f;
	}
	
	Ratio = (float)Pressure / (float)AltitudeRefPressure;	//当前气压与参考气压的比值
	
	return 44330.0f * (1.0f - powf(Ratio, 0.190295f));
}

/**
  * 函    数：由气压和实测温度换算海拔高度（温压补偿公式，比标准大气公式准）
  * 参    数：Pressure 实测气压，单位：Pa（BMP280_GetData的输出）
  * 参    数：Temperature 实测温度，单位：0.01℃（BMP280_GetData的输出）
  * 返 回 值：高度，单位：米，可能为负值
  * 说    明：1. 公式：h = R·T/g × ln(P0/P)，其中R=287.05（干空气气体常数），
  *              g=9.80665（重力加速度），T为绝对温度（K），P0为参考气压；
  *           2. 与BMP280_GetAltitude()的区别：本函数用实测温度代入，
  *              而标准大气公式固定按海平面15℃计算，实测温度偏离15℃越多，
  *              标准公式的误差越大（每偏离10℃约带来4%的高度误差）；
  *           3. 严格来说T应取两个高度之间气柱的平均温度，这里用模块实测温度近似，
  *              高度差在几百米以内时误差很小；
  *           4. 若传入的温度明显不合理（超出-100℃~100℃），自动按15℃标准温度计算
  */
float BMP280_GetAltitudeByTemp(uint32_t Pressure, int32_t Temperature)
{
	float TempK;
	float Ratio;
	
	if (Pressure == 0 || AltitudeRefPressure == 0)
	{
		return 0.0f;
	}
	
	TempK = (float)Temperature / 100.0f + 273.15f;			//0.01℃换算成绝对温度K
	
	if (TempK < 173.15f || TempK > 373.15f)					//温度数据不合理，按标准大气15℃处理
	{
		TempK = 288.15f;
	}
	
	Ratio = (float)AltitudeRefPressure / (float)Pressure;	//参考气压与当前气压的比值
	
	return (287.05f / 9.80665f) * TempK * logf(Ratio);		//R·T/g × ln(P0/P)
}

/*高度一阶低通滤波系数，范围0~1：越小读数越平滑，但滞后越大
  时间常数 = 采样周期 / 系数，例如采样周期10ms、系数0.1时，时间常数约0.1秒*/
#define BMP280_ALT_ALPHA		0.1f

/*一阶低通滤波后的高度，单位：米，可在Debug窗口中观察*/
float AltitudeFiltered = 0.0f;

/*滤波初值标志：第一次调用时直接用输入值初始化，避免从0开始缓慢爬升*/
static uint8_t AltitudeFilterInit = 0;

/**
  * 函    数：对换算出的高度做一阶低通滤波（让读数不跳）
  * 参    数：Altitude 本次由气压换算出的高度，单位：米（BMP280_GetAltitudeByTemp的输出）
  * 返 回 值：滤波后的高度，单位：米
  * 说    明：1. 计算公式：新值 += 系数 × (本次测量值 − 新值)，
  *              等效于一个时间常数为“采样周期/系数”的低通滤波器；
  *           2. 第一次调用时会用输入值直接初始化，所以上电后不会从0缓慢爬升；
  *           3. 需要更平滑就减小BMP280_ALT_ALPHA（如0.05），
  *              需要响应更快就增大（如0.2）
  */
float BMP280_FilterAltitude(float Altitude)
{
	if (AltitudeFilterInit == 0)					//第一次调用，直接用当前值初始化
	{
		AltitudeFiltered = Altitude;
		AltitudeFilterInit = 1;
	}
	else
	{
		AltitudeFiltered += BMP280_ALT_ALPHA * (Altitude - AltitudeFiltered);
	}
	
	return AltitudeFiltered;
}
