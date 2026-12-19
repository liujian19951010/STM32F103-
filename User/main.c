#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "MPU6050.h"
#include "Attitude.h"
#include "QMC5883.h"
#include "BMP280.h"
#include "SR04.h"
#include "PWM4.h"
#include "ESCCalib.h"
#include "SerialCmd.h"
#include "PID.h"
#include "Comm.h"
#include "GPS.h"
#include "FreeRTOS.h"
#include "task.h"

/*---------------- 任务之间共享的全局变量（Watch窗口可直接观察） ----------------*/
uint8_t ID;								//MPU6050的ID号
int16_t AX, AY, AZ, GX, GY, GZ;			//MPU6050六轴原始数据（Task_Sensor写，Task_Display读）
int16_t MX, MY, MZ;						//QMC5883L磁罗盘三轴数据（Task_Mag写）
float MagHeading;						//磁罗盘航向角，单位：度（Task_Mag写）
int32_t Temperature;					//BMP280温度，单位：0.01℃（Task_Env写）
uint32_t Pressure;						//BMP280气压，单位：Pa（Task_Env写）
float Altitude;							//海拔高度（已滤波），单位：m（Task_Env写）
float AltitudeRaw;						//未滤波的海拔高度，单位：m（Task_Env写，用于对比）
uint32_t Distance;						//超声波测距结果，单位：mm（Task_Env写）

/*任务函数声明*/
static void Task_Sensor(void *pvParameters);
static void Task_Mag(void *pvParameters);
static void Task_Env(void *pvParameters);
static void Task_Display(void *pvParameters);
static void Task_Control(void *pvParameters);
static void Task_Comm(void *pvParameters);
static void Task_GPS(void *pvParameters);

/*===================== 调试用：心跳指示（排查完可整段删掉） =====================
  用途：在校准期间周期性翻转PC13，用来判断OLED黑屏时MCU到底死没死。
  说明：STM32F103C8最小系统板的PC13上一般带一个LED（低电平点亮）。
    - OLED黑屏后LED仍在周期性闪烁 -> MCU正常，问题在OLED模块本身或它的供电
    - OLED黑屏后LED也停了           -> MCU卡死或复位了（供电跌落导致复位最常见）
  用完直接删掉本段和main里的两处调用即可
=============================================================================*/
/*【调试心跳已关闭】上电校准关闭后 PC13 心跳不再被调用，整段屏蔽以消除
  “函数未引用”告警；若以后恢复上电自动校准（下方 #if 0 改 #if 1），
  把本 #if 0 与函数定义尾的 #endif 去掉即可。*/
#if 0
static void Debug_HeartbeatInit(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	GPIO_SetBits(GPIOC, GPIO_Pin_13);			//默认熄灭
}

static void Debug_HeartbeatToggle(void)
{
	static uint8_t Level = 0;
	
	Level = !Level;
	if (Level)
	{
		GPIO_ResetBits(GPIOC, GPIO_Pin_13);		//点亮
	}
	else
	{
		GPIO_SetBits(GPIOC, GPIO_Pin_13);		//熄灭
	}
}
#endif

/**
  * 函    数：主函数
  * 说    明：1. 先完成所有硬件初始化和校准（此时调度器还没启动，用阻塞式延时没问题）；
  *           2. 再创建各个功能任务，最后启动FreeRTOS调度器，此后main函数不再参与运行
  */
int main(void)
{
	/*【已关闭上电校准】Remain 仅用于下方被 #if 0 关闭的校准段；
	  重新开启校准（#if 0 改成 #if 1）时，把本行声明一起恢复。*/
	//uint16_t Remain;		//定义用于存放磁罗盘校准剩余采样次数的变量
	
	/*中断优先级分组：FreeRTOS要求4位优先级全部作为抢占优先级，必须在启动调度器之前设置*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
	
	/*模块初始化*/
	OLED_Init();		//OLED初始化
	MPU6050_Init();		//MPU6050初始化（软件I2C：SCL->PA6，SDA->PA7）
	QMC5883_Init();		//QMC5883L磁罗盘初始化（软件I2C：SCL->PB12，SDA->PB13）
	/*【固化校准结果】把上次校准得到的硬磁零偏写死，省去每次上电都要转动校准。
	  数值来源：Watch窗口观察到的 MagOffsetX/Y/Z（1534 / 339 / 0）。
	  以后若安装位置变了或周围出现新的铁磁物导致航向明显偏，重新校准一次，
	  再把这里的三个数换成新的即可（校准方法见下方被 #if 0 关闭的校准段）。*/
	QMC5883_SetOffset(1534, 339, 0);
	QMC5883_SelfTest();	//磁罗盘上电自检：结果存到QMC5883_ST_*全局量，Watch窗口观察I2C是否通
	QMC5883_BusScan();	//扫描PB12/PB13总线：结果看QMC5883_ScanCount / QMC5883_ScanHit[]
	BMP280_Init();		//BMP280气压计初始化（软件I2C：SCL->PB0，SDA->PB1）
	SR04_Init();		//SR04超声波测距初始化（TRIG->PA3，ECHO->PA2，TIM2测回波时间，TIM3控制测距间隔）
	PWM4_Init();		//4路PWM输出初始化（舵机->PA8/PB14，电调->PB15/PA11，上电舵机中位、电调停转）
#if ESC_CALIB_ENABLE
	ESCCalib_Start();	//电调油门行程设定（一次性工具；把ESC_CALIB_ENABLE改成1才生效，见ESCCalib.h）
#endif
#if SERIAL_CMD_ENABLE
	SerialCmd_Start();	//串口输出测试命令行（一次性工具；把SERIAL_CMD_ENABLE改成1才生效，见SerialCmd.h）
#endif
	Delay_ms(100);		//等待MPU6050退出睡眠、内部稳定后再校准
	
	/*姿态解算初始化：内部做陀螺仪零偏校准和加速度计零偏校准
	  此时模块需水平静止放置，否则解算出的俯仰、横滚会有固定偏差*/
	Attitude_Init();

	/*串级飞控初始化：清零6个PID环并装入默认参数（俯仰->舵机、横滚->电机、偏航->磁罗盘）*/
	PID_Init();

	/*GPS初始化：USART3（PB10=TX，PB11=RX，9600-8-N-1）+ 接收中断
	  接线：GPS模块TXD->PB11，GPS模块RXD->PB10，GPS模块GND->飞控GND（必须共地）
	  说明：模块上电后需要几十秒到几分钟搜星（室外空旷处），室内通常定位不了
	        结果看Watch窗口：
	          GPS_RxBytes      是否在涨（不涨=波特率不对/接线错）
	          GPS_Sentences    解析成功的语句数
	          GPS_Fix          0=未定位 1=GPS定位 2=差分定位
	          GPS_Satellites   卫星数（>=6才算能用）
	          GPS_Latitude/GPS_Longitude  经纬度（度，北正东正）
	          GPS_Altitude     海拔（m）
	          GPS_Speed/GPS_Course        地速(m/s)/航向(度)*/
	GPS_Init();

	/*串口通讯初始化：USART1(PA9/PA10, 115200) + 收发中断，与上位机 drone_gcs_serial.py 通讯*/
	Comm_Init();

	/*上电握手：串口直接打印一段提示 + 一帧状态帧。
	  作用：① 开机就能确认 PA9(TX) 有输出，排除接线/波特率问题；
	        ② 与RTOS是否启动无关，若握手正常而后续没有周期帧，则问题在任务/调度器*/
	Comm_BootMessage();
#if COMM_LOOPBACK_TEST
	/*回路自检：把PA9与PA10用杜邦线短接后，把Comm.h里的COMM_LOOPBACK_TEST改成1即可
	  结果看全局变量CommLoopbackOK（Watch窗口）*/
	CommLoopbackOK = Comm_LoopbackTest();
	Comm_SendString(CommLoopbackOK ? "[FC-BOOT] loopback OK\r\n" : "[FC-BOOT] loopback FAIL\r\n");
#endif
	
	/*磁罗盘校准：在OLED上提示进度，约14秒内需缓慢转动模块（只做水平转圈即可满足航向角解算）
	  校准满意后，把Debug窗口中MagOffsetX/Y/Z的值用QMC5883_SetOffset()填到本段之前，
	  并把本段注释掉，就不用每次上电都校准*/
	/*Debug_HeartbeatInit();*/						//调试用：初始化PC13心跳指示（心跳调试已随校准关闭而屏蔽）

	/*【已固化校准结果，关闭上电自动校准】
	  硬磁零偏已在 QMC5883_Init() 之后用 QMC5883_SetOffset(1534, 339, 0) 写死，
	  下面这段上电自动校准不再执行，开机不再需要转动模块。
	  需要重新校准时，把下面的 #if 0 改成 #if 1，并把 main 开头的 Remain 声明恢复。*/
#if 0
	QMC5883_CalibStart();							//开始校准，清零采样极值
	OLED_ShowString(1, 1, "Mag Calibrating");		//OLED提示：正在校准磁罗盘
	OLED_ShowString(2, 1, "Left:");					//OLED提示：剩余采样次数
	while (1)
	{
		Remain = QMC5883_CalibUpdate();				//采样一次，返回剩余采样次数
		if (Remain == 0)							//剩余次数为0，校准完成
		{
			break;
		}
		OLED_ShowNum(2, 6, Remain, 3);				//刷新剩余采样次数，提示转动模块
		
		Debug_HeartbeatToggle();					//调试用：翻转PC13心跳（黑屏后看它还闪不闪）
		
		/*每50次采样(20ms × 50 = 1秒)做一次周期性维护。
		  注意：此处调度器还没启动、Task_Display/Task_Comm都还没运行，
		  所以下面两件事必须放在这里做：
		  ① OLED_Config()：补发OLED配置命令，让黑屏能自恢复。
		     判断方法：黑屏后若屏幕能自己亮回来 -> 是显示状态被I2C写坏；
		               若一直黑着救不回来   -> 基本就是OLED模块掉电/复位了。
		  ② Comm_SendStatus()：校准期间也保持串口有数据。
		     否则从上电握手到校准结束(约14秒)串口一个字节都不发，
		     上位机看上去就像“飞控完全没起来”，很难判断是死机还是在校准。
		     发送走中断，这里直接调用即可，不会阻塞校准。*/
		if ((Remain % 50) == 0)
		{
			OLED_Config();
			Comm_SendStatus();
		}
	}
	if (MagCalibrated)								//OLED显示校准结果
	{
		OLED_ShowString(2, 1, "Calib OK ");			//校准有效
	}
	else
	{
		OLED_ShowString(2, 1, "Calib Fail");		//没有转动模块或干扰太大，校准无效
	}
	Delay_ms(500);									//让结果提示停留一会儿
	OLED_Clear();									//清屏，进入正常显示
#endif
	
	/*显示静态信息，数值部分交给Task_Display刷新*/
	OLED_ShowString(1, 1, "ID:");		//显示静态字符串
	ID = MPU6050_GetID();				//获取MPU6050的ID号
	OLED_ShowHexNum(1, 4, ID, 2);		//OLED显示ID号
	
	/*创建任务：优先级数值越大优先级越高
	  参数含义：任务函数，任务名，栈大小(字)，传参，优先级，任务句柄
	  栈大小按1个字=4字节算，256字=1KB；
	  传感器任务周期最短所以优先级最高；显示任务只是给人看，优先级最低*/
	xTaskCreate(Task_Control, "Ctrl",    256, NULL, 4, NULL);	/*5ms周期：串级PID飞控（最高优先级）*/
	xTaskCreate(Task_Sensor,  "Sensor",  256, NULL, 3, NULL);	/*10ms周期：MPU6050 + 姿态解算*/
	xTaskCreate(Task_Mag,     "Mag",     256, NULL, 2, NULL);	/*50ms周期：磁罗盘 + 航向角融合*/
	xTaskCreate(Task_Env,     "Env",     256, NULL, 2, NULL);	/*20ms周期：气压高度 + 超声波测距*/
	xTaskCreate(Task_GPS,     "GPS",     192, NULL, 2, NULL);	/*20ms周期：GPS NMEA解析*/
	xTaskCreate(Task_Comm,    "Comm",    256, NULL, 2, NULL);	/*5ms周期：串口收发，20ms发一帧状态*/
	xTaskCreate(Task_Display, "Display", 256, NULL, 1, NULL);	/*100ms周期：OLED显示*/
	
	/*启动调度器，正常情况下不会返回*/
	vTaskStartScheduler();
	
	/*执行到这里说明调度器启动失败，一般是FreeRTOS堆内存不足（configTOTAL_HEAP_SIZE）*/
	while (1)
	{
	}
}

/**
  * 任    务：MPU6050数据采集与姿态解算
  * 周    期：10ms（100Hz），与MPU6050内部配置的100Hz采样率一致
  * 说    明：vTaskDelayUntil能保证周期严格稳定（只要本任务的处理时间小于10ms），
  *           所以传给Attitude_UpdateData的dt固定取0.01s是准确的
  */
static void Task_Sensor(void *pvParameters)
{
	TickType_t LastWakeTime = xTaskGetTickCount();		//记录本次唤醒时刻，供vTaskDelayUntil使用
	
	(void)pvParameters;
	
	for (;;)
	{
		MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);		//获取MPU6050的数据
		
		/*解算姿态角：结果存放在全局变量Pitch、Roll、Yaw中，不在OLED显示*/
		Attitude_UpdateData(AX, AY, AZ, GX, GY, GZ, 0.01f);
		
		vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(10));	//严格10ms周期
	}
}

/**
  * 任    务：QMC5883L磁罗盘采集与航向角融合
  * 周    期：50ms（20Hz）
  * 说    明：1. 读取磁罗盘并解算航向角，倾角补偿用的是Task_Sensor算出的姿态角；
  *           2. 把航向角交给姿态解算，用磁力计修正偏航角Yaw的积分漂移；
  *           3. 磁罗盘校准失败（MagCalibrated为0）时航向有恒定偏差，此时不参与融合
  */
/**
  * 任    务：QMC5883L磁罗盘采集与航向角融合
  * 周    期：50ms（20Hz）
  * 说    明：1. 读取磁罗盘并解算航向角，倾角补偿用的是Task_Sensor算出的姿态角；
  *           2. 把航向角交给姿态解算，用磁力计修正偏航角Yaw的积分漂移；
  *           3. 磁罗盘校准失败（MagCalibrated为0）时航向有恒定偏差，此时不参与融合
  */
static void Task_Mag(void *pvParameters)
{
	TickType_t LastWakeTime = xTaskGetTickCount();
	
	(void)pvParameters;
	
	for (;;)
	{
		QMC5883_GetData(&MX, &MY, &MZ);										//获取磁罗盘数据
		MagHeading = QMC5883_GetHeadingFromData(MX, MY, MZ, Pitch, Roll);	//解算航向角
		
		/*以磁力计航向为主，修正偏航角Yaw的积分漂移（已在QMC5883固化硬磁零偏，
		  磁力计数据可信）。陀螺仪仅在两次磁力计采样之间做高频平滑，宏观航向由磁罗盘主导。*/
		if (MagCalibrated)
		{
			Attitude_SetMagHeading(MagHeading);								//用磁航向修正偏航角漂移
		}
		
		vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(50));
	}
}

/**
  * 任    务：BMP280气压高度 + SR04超声波测距
  * 周    期：20ms（50Hz）
  * 说    明：1. SR04_Update()内部自带65ms间隔限制（SR04要求两次测距间隔大于60ms），
  *              所以实际测距约12~15Hz，这里不用再分频；
  *           2. 本任务优先级低于姿态任务，SR04测距阻塞（最坏约23ms）不会影响姿态解算
  */
static void Task_Env(void *pvParameters)
{
	TickType_t LastWakeTime = xTaskGetTickCount();
	
	(void)pvParameters;
	
	for (;;)
	{
		BMP280_GetData(&Temperature, &Pressure);						//获取温度(0.01℃)和气压(Pa)
		AltitudeRaw = BMP280_GetAltitudeByTemp(Pressure, Temperature);	//温压补偿换算海拔高度
		Altitude = BMP280_FilterAltitude(AltitudeRaw);					//一阶低通滤波，让读数不跳
		
		SR04_Update(&Distance);											//超声波测距，内部限速
		
		vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(20));
	}
}

/**
  * 任    务：GPS NMEA数据解析
  * 周    期：20ms（50Hz）
  * 说    明：1. GPS每秒约输出几百字节（9600bps下最多约960字节），20ms调用一次足够；
  *           2. GPS_Update()只做缓冲搬运和行解析，不做任何阻塞等待，不影响其它任务；
  *           3. 定位结果写入全局变量GPS_Fix / GPS_Satellites / GPS_Latitude /
  *              GPS_Longitude / GPS_Altitude / GPS_Speed / GPS_Course
  */
static void Task_GPS(void *pvParameters)
{
	TickType_t LastWakeTime = xTaskGetTickCount();
	
	(void)pvParameters;
	
	for (;;)
	{
		GPS_Update();											//解析接收到的NMEA语句
		
		vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(20));
	}
}

/**
  * 任    务：OLED显示
  * 周    期：100ms（10Hz）
  * 说    明：1. OLED整屏刷新比较慢（约2ms），而且只是给人看的，所以放最低优先级、低速率刷新；
  *           2. 目前显示的是MPU6050六轴原始数据，想改显示温度/距离/航向角，
  *              直接改下面的显示内容即可（变量都是全局的）
  */
static void Task_Display(void *pvParameters)
{
	TickType_t LastWakeTime = xTaskGetTickCount();
	uint8_t ReviveCnt = 0;							//OLED自恢复计时
	
	(void)pvParameters;
	
	for (;;)
	{
		OLED_ShowSignedNum(2, 1, AX, 5);					//OLED显示数据
		OLED_ShowSignedNum(3, 1, AY, 5);
		OLED_ShowSignedNum(4, 1, AZ, 5);
		OLED_ShowSignedNum(2, 8, GX, 5);
		OLED_ShowSignedNum(3, 8, GY, 5);
		OLED_ShowSignedNum(4, 8, GZ, 5);
		
		/*第1行右侧显示GPS状态（第1行左边是"ID:xx"，占1~5列）
		  OK+卫星数=已定位，NO+卫星数=还没定位（室外空旷处等几十秒）*/
		if (GPS_Fix != GPS_FIX_NONE)
		{
			OLED_ShowString(1, 8, "OK");
		}
		else
		{
			OLED_ShowString(1, 8, "NO");
		}
		OLED_ShowNum(1, 11, GPS_Satellites, 2);
		
		/*OLED自恢复：每2秒补发一次配置命令。
		  万一面板中途掉电复位、或误收到"关显示"命令而黑屏，
		  这里能自动把它救回来；因为只发命令不清屏，不会闪屏也不会丢内容*/
		if (++ReviveCnt >= 20)							//100ms × 20 = 2s
		{
			ReviveCnt = 0;
			OLED_Config();
		}
		
		vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(100));
	}
}

/**
  * 任    务：串级PID飞控
  * 周    期：5ms（200Hz）
  * 说    明：1. 优先级最高，保证控制周期稳定；
  *           2. 内部读取Attitude提供的姿态角与角速度，完成俯仰/横滚/偏航串级解算，
  *              并直接输出到PWM4（两舵机 + 两电调）；
  *           3. dt固定传0.005，因为用了vTaskDelayUntil保证周期严格
  */
static void Task_Control(void *pvParameters)
{
	TickType_t LastWakeTime = xTaskGetTickCount();

	(void)pvParameters;

	for (;;)
	{
		PID_Update(0.005f);									//执行一次串级控制

		vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(5));	//严格5ms周期
	}
}

/*==================== 状态帧发送周期 ====================
  单位：ms。
    200  -> 5Hz （LoRa无线链路推荐，留出充足空隙，避免模块缓冲溢出丢字节）
    500  -> 2Hz （链路更差时用）
    20   -> 50Hz（仅限有线直连USB转串口时使用；LoRa带宽扛不住，会丢字节）
  改完重新编译下载即可，不需要改其它地方*/
#define COMM_STATUS_PERIOD_MS	200

/**
  * 任    务：串口通讯
  * 周    期：5ms循环，每 COMM_STATUS_PERIOD_MS 发一帧状态
  * 说    明：1. Comm_Update()从接收缓冲解析上位机指令（控制帧/PID下发/内环调试）；
  *           2. Comm_SendStatus()把姿态、目标、执行量回传给上位机画曲线；
  *           3. 发送走中断，不会阻塞本任务；
  *           4. 无线(LoRa)链路必须降速：50Hz连续流会灌爆模块缓冲导致丢字节
  */
static void Task_Comm(void *pvParameters)
{
	TickType_t LastWakeTime = xTaskGetTickCount();
	uint16_t StatusCnt = 0;

	(void)pvParameters;

	for (;;)
	{
		Comm_Update();										//解析接收到的指令

		if (++StatusCnt >= (COMM_STATUS_PERIOD_MS / 5))		//5ms × N 达到设定周期
		{
			StatusCnt = 0;
			Comm_SendStatus();								//回传一帧状态
		}

		vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(5));
	}
}
