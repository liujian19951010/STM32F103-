#include "stm32f10x.h"                  // Device header
#include "GPS.h"

/*==================== 缓冲区配置 ====================*/
#define GPS_RX_BUF_SIZE		256		//接收环形缓冲（中断写、任务读）
#define GPS_LINE_SIZE		128		//单条NMEA语句最大长度（标准NMEA不超过82字节，留足余量）

/*==================== 接收环形缓冲 ====================*/
static volatile uint8_t  RxBuf[GPS_RX_BUF_SIZE];
static volatile uint16_t RxHead = 0;	//中断写
static volatile uint16_t RxTail = 0;	//任务读

/*==================== 行组帧 ====================*/
static char     LineBuf[GPS_LINE_SIZE];
static uint16_t LineLen = 0;

/*==================== 解析结果 ====================*/
uint8_t GPS_Fix = 0;
uint8_t GPS_Satellites = 0;
uint8_t GPS_Valid = 0;

float GPS_Latitude = 0.0f;
float GPS_Longitude = 0.0f;
float GPS_Altitude = 0.0f;
float GPS_Speed = 0.0f;
float GPS_Course = 0.0f;
float GPS_Hdop = 0.0f;

/*==================== 调试计数 ====================*/
volatile uint32_t GPS_RxBytes = 0;
volatile uint32_t GPS_Sentences = 0;
volatile uint32_t GPS_ChecksumError = 0;
volatile uint32_t GPS_Overflow = 0;

/*==================== 诊断 ====================*/
volatile uint32_t GPS_GgaCount = 0;
volatile uint32_t GPS_RmcCount = 0;
char    GPS_LastGga[90];
uint8_t GPS_LastGgaLen = 0;
uint8_t GPS_VisibleSats = 0;

/*==================== 内部工具函数 ====================*/

/**
  * 函    数：字符串转整数（只处理可选负号和十进制数字）
  */
static int32_t GPS_Atoi(const char *s)
{
	int32_t v = 0;
	uint8_t neg = 0;

	if (s == 0) { return 0; }
	if (*s == '-') { neg = 1; s ++; }

	while (*s >= '0' && *s <= '9')
	{
		v = v * 10 + (int32_t)(*s - '0');
		s ++;
	}

	return neg ? -v : v;
}

/**
  * 函    数：字符串转浮点（只处理可选负号、十进制数字和小数点）
  * 说    明：不调用标准库atof，避免引入大量浮点库代码
  */
static float GPS_Atof(const char *s)
{
	float v = 0.0f;
	float Scale = 0.1f;
	uint8_t neg = 0;

	if (s == 0) { return 0.0f; }
	if (*s == '-') { neg = 1; s ++; }

	while (*s >= '0' && *s <= '9')
	{
		v = v * 10.0f + (float)(*s - '0');
		s ++;
	}

	if (*s == '.')
	{
		s ++;
		while (*s >= '0' && *s <= '9')
		{
			v += (float)(*s - '0') * Scale;
			Scale *= 0.1f;
			s ++;
		}
	}

	return neg ? -v : v;
}

/**
  * 函    数：把NMEA的"度分"格式转成"度"
  * 参    数：Field 形如 "3958.1234"（纬度，39度58.1234分）或 "11628.1234"（经度）
  * 参    数：Hemi  半球字符，'N'/'S'/'E'/'W'
  * 返 回 值：十进制度，南纬/西经为负
  * 说    明：整数部分的前2位或前3位是度，其余是分
  *           纬度固定2位度（00~90），经度固定3位度（000~180）
  */
static float GPS_DegMinToDeg(const char *Field, char Hemi)
{
	float v = 0.0f;
	float Scale = 0.1f;
	float Deg, Min;
	uint16_t IntPart;
	const char *p = Field;

	if (Field == 0 || Field[0] == '\0')
	{
		return 0.0f;
	}

	/* 先按普通浮点解析出 ddmm.mmmm 这个数 */
	while (*p >= '0' && *p <= '9')
	{
		v = v * 10.0f + (float)(*p - '0');
		p ++;
	}
	if (*p == '.')
	{
		p ++;
		while (*p >= '0' && *p <= '9')
		{
			v += (float)(*p - '0') * Scale;
			Scale *= 0.1f;
			p ++;
		}
	}

	/* 整数部分拆成 度 和 分：ddmm -> dd 和 mm */
	IntPart = (uint16_t)v;
	Deg = (float)(IntPart / 100);
	Min = v - Deg * 100.0f;

	v = Deg + Min / 60.0f;

	if (Hemi == 'S' || Hemi == 'W')
	{
		v = -v;
	}

	return v;
}

/**
  * 函    数：校验NMEA语句的校验和
  * 参    数：Line 完整语句（以'$'开头，不含\r\n）
  * 参    数：Len  语句长度
  * 返 回 值：1=校验通过，0=失败
  * 说    明：校验和 = '$'之后、'*'之前所有字符的异或
  */
static uint8_t GPS_ChecksumOK(const char *Line, uint16_t Len)
{
	uint8_t Sum = 0;
	uint8_t Chk;
	uint16_t i;

	if (Len < 4 || Line[0] != '$')
	{
		return 0;
	}

	for (i = 1; i < Len; i ++)
	{
		if (Line[i] == '*')
		{
			break;
		}
		Sum ^= (uint8_t)Line[i];
	}

	/* '*' 后应有两个十六进制字符 */
	if (i + 2 >= Len)
	{
		return 0;
	}

	Chk = 0;
	if      (Line[i + 1] >= '0' && Line[i + 1] <= '9') { Chk = (uint8_t)((Line[i + 1] - '0') << 4); }
	else if (Line[i + 1] >= 'A' && Line[i + 1] <= 'F') { Chk = (uint8_t)((Line[i + 1] - 'A' + 10) << 4); }
	else if (Line[i + 1] >= 'a' && Line[i + 1] <= 'f') { Chk = (uint8_t)((Line[i + 1] - 'a' + 10) << 4); }
	else { return 0; }

	if      (Line[i + 2] >= '0' && Line[i + 2] <= '9') { Chk |= (uint8_t)(Line[i + 2] - '0'); }
	else if (Line[i + 2] >= 'A' && Line[i + 2] <= 'F') { Chk |= (uint8_t)(Line[i + 2] - 'A' + 10); }
	else if (Line[i + 2] >= 'a' && Line[i + 2] <= 'f') { Chk |= (uint8_t)(Line[i + 2] - 'a' + 10); }
	else { return 0; }

	return (Chk == Sum) ? 1 : 0;
}

/**
  * 函    数：取下一个逗号分隔字段
  * 参    数：pp 指向当前解析位置的指针的指针
  * 返 回 值：字段起始地址；没有更多字段时返回0
  * 说    明：把字段末尾的','或'*'替换成'\0'，所以返回的是以'\0'结尾的字符串；
  *           遇到'*'后停止（后面是校验和，不再当作字段）
  */
  
static char *GPS_NextField(char **pp)
{
	char *Start;
	char c;

	if (pp == 0 || *pp == 0)
	{
		return 0;
	}

	Start = *pp;

	while (**pp != '\0' && **pp != ',' && **pp != '*')
	{
		(*pp) ++;
	}

	c = **pp;
	if (c == '\0')
	{
		*pp = 0;				/* 到行尾，没有下一字段 */
	}
	else
	{
		**pp = '\0';			/* 截断当前字段 */
		(*pp) ++;
		if (c == '*')
		{
			*pp = 0;			/* '*'之后是校验和，不再取字段 */
		}
	}

	return Start;
}

/**
  * 函    数：解析GGA语句
  * 格    式：$GxGGA,时间,纬度,N/S,经度,E/W,定位质量,卫星数,HDOP,海拔,M,...
  *           字段0=$GxGGA  1=时间  2=纬度  3=N/S  4=经度  5=E/W
  *                 6=定位质量  7=卫星数  8=HDOP  9=海拔
  */
static void GPS_ParseGGA(void)
{
	char *p = LineBuf;
	char *f;
	uint8_t idx = 0;
	const char *LatField = 0;
	const char *NsField = 0;
	const char *LonField = 0;
	const char *EwField = 0;
	const char *FixField = 0;
	const char *SatField = 0;
	const char *HdopField = 0;
	const char *AltField = 0;

	while ((f = GPS_NextField(&p)) != 0)
	{
		switch (idx)
		{
			case 2:  LatField  = f; break;
			case 3:  NsField   = f; break;
			case 4:  LonField  = f; break;
			case 5:  EwField   = f; break;
			case 6:  FixField  = f; break;
			case 7:  SatField  = f; break;
			case 8:  HdopField = f; break;
			case 9:  AltField  = f; break;
			default: break;
		}
		idx ++;
	}

	if (FixField != 0 && FixField[0] != '\0')
	{
		GPS_Fix = (uint8_t)GPS_Atoi(FixField);
	}

	if (SatField != 0 && SatField[0] != '\0')
	{
		GPS_Satellites = (uint8_t)GPS_Atoi(SatField);
	}

	if (HdopField != 0 && HdopField[0] != '\0')
	{
		GPS_Hdop = GPS_Atof(HdopField);
	}

	if (AltField != 0 && AltField[0] != '\0')
	{
		GPS_Altitude = GPS_Atof(AltField);
	}

	/* 只有定位有效时才更新经纬度，避免未定位时被空字段清成0 */
	if (GPS_Fix != GPS_FIX_NONE &&
		LatField != 0 && LatField[0] != '\0' &&
		NsField  != 0 && LonField != 0 && LonField[0] != '\0' && EwField != 0)
	{
		GPS_Latitude  = GPS_DegMinToDeg(LatField, NsField[0]);
		GPS_Longitude = GPS_DegMinToDeg(LonField, EwField[0]);
		GPS_Valid = 1;
	}
}

/**
  * 函    数：解析RMC语句
  * 格    式：$GxRMC,时间,状态,纬度,N/S,经度,E/W,速度(节),航向(度),日期,...
  *           字段0=$GxRMC  1=时间  2=状态(A有效/V无效)  3=纬度  4=N/S
  *                 5=经度  6=E/W  7=速度(节)  8=航向(度)
  */
static void GPS_ParseRMC(void)
{
	char *p = LineBuf;
	char *f;
	uint8_t idx = 0;
	const char *StatusField = 0;
	const char *LatField = 0;
	const char *NsField = 0;
	const char *LonField = 0;
	const char *EwField = 0;
	const char *SpeedField = 0;
	const char *CourseField = 0;

	while ((f = GPS_NextField(&p)) != 0)
	{
		switch (idx)
		{
			case 2: StatusField = f; break;
			case 3: LatField    = f; break;
			case 4: NsField     = f; break;
			case 5: LonField    = f; break;
			case 6: EwField     = f; break;
			case 7: SpeedField  = f; break;
			case 8: CourseField = f; break;
			default: break;
		}
		idx ++;
	}

	/* 状态必须是'A'才算有效定位 */
	if (StatusField == 0 || StatusField[0] != 'A')
	{
		return;
	}

	if (SpeedField != 0 && SpeedField[0] != '\0')
	{
		/* RMC的速度单位是"节"，1节 = 0.514444 m/s */
		GPS_Speed = GPS_Atof(SpeedField) * 0.514444f;
	}

	if (CourseField != 0 && CourseField[0] != '\0')
	{
		GPS_Course = GPS_Atof(CourseField);
	}

	if (LatField != 0 && LatField[0] != '\0' &&
		NsField  != 0 && LonField != 0 && LonField[0] != '\0' && EwField != 0)
	{
		GPS_Latitude  = GPS_DegMinToDeg(LatField, NsField[0]);
		GPS_Longitude = GPS_DegMinToDeg(LonField, EwField[0]);
		GPS_Valid = 1;
	}
}

/**
  * 函    数：解析GSV语句（取"可见卫星数"）
  * 格    式：$GxGSV,总页数,当前页,可见卫星总数,PRN,仰角,方位,SNR,(每4个字段一颗星)...
  *           字段0=$GxGSV  1=总页数  2=当前页  3=可见卫星总数
  * 说    明：本函数只取字段3的"可见卫星总数"，它才是判断天线能否收到信号的关键：
  *             该值 >0  说明模块确实解调到了卫星信号，只是还没凑够4颗完成定位
  *             该值 =0  说明一颗卫星都没收到（室内 / 天线没接 / 天线没供电）
  *           注意：GPS_Satellites（GGA里的卫星数）在未锁定时恒为0，不能用它判断天线。
  */
static void GPS_ParseGSV(void)
{
	char *p = LineBuf;
	char *f;
	uint8_t idx = 0;

	while ((f = GPS_NextField(&p)) != 0)
	{
		if (idx == 3)
		{
			if (f[0] != '\0')
			{
				GPS_VisibleSats = (uint8_t)GPS_Atoi(f);
			}
			return;
		}
		idx ++;
	}
}

/**
  * 函    数：解析一条完整的NMEA语句
  * 参    数：Line 语句内容（以'$'开头，已去掉\r\n）
  * 参    数：Len  长度
  */
static void GPS_ParseLine(char *Line, uint16_t Len)
{
	uint8_t i;
	uint16_t CopyLen;

	if (Len < 7 || Line[0] != '$')
	{
		return;
	}

	if (!GPS_ChecksumOK(Line, Len))
	{
		GPS_ChecksumError ++;
		return;
	}

	GPS_Sentences ++;

	/* Line[1..2]=talker(GP/GN/GL/BD/GB...)，Line[3..5]=语句类型 */
	if (Line[3] == 'G' && Line[4] == 'G' && Line[5] == 'A')			/* GGA */
	{
		GPS_GgaCount ++;

		/*必须在GPS_ParseGGA之前复制：字段解析会把LineBuf里的逗号改写成'\0'，
		  破坏原文，之后就看不到完整内容了*/
		CopyLen = (Len < (uint16_t)(sizeof(GPS_LastGga) - 1)) ? Len : (uint16_t)(sizeof(GPS_LastGga) - 1);
		for (i = 0; i < CopyLen; i ++)
		{
			GPS_LastGga[i] = Line[i];
		}
		GPS_LastGga[CopyLen] = '\0';
		GPS_LastGgaLen = (uint8_t)CopyLen;

		GPS_ParseGGA();
	}
	else if (Line[3] == 'R' && Line[4] == 'M' && Line[5] == 'C')		/* RMC */
	{
		GPS_RmcCount ++;
		GPS_ParseRMC();
	}
	else if (Line[3] == 'G' && Line[4] == 'S' && Line[5] == 'V')		/* GSV */
	{
		GPS_ParseGSV();
	}
}

/*==================== 对外接口实现 ====================*/

/**
  * 函    数：GPS初始化
  * 说    明：配置USART3（PB10=TX，PB11=RX）+ 接收中断
  *           本模块独占USART3，不要与其它USART3功能同时启用
  */
void GPS_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RxHead = RxTail = 0;
	LineLen = 0;

	/*时钟：USART3和GPIOB都挂在APB2/APB1（GPIOB在APB2，USART3在APB1）*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

	/*GPIO：PB10复用推挽(TX)，PB11上拉输入(RX)
	  PB11用上拉而不是浮空：模块没接/没供电时引脚被稳定拉高（UART空闲态），
	  不会因为悬空拾取噪声而误触发接收中断，GPS坏掉也不会干扰系统*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	/*USART3：8-N-1，波特率见GPS.h里的GPS_BAUDRATE*/
	USART_InitStructure.USART_BaudRate = GPS_BAUDRATE;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART3, &USART_InitStructure);

	/*中断优先级：本ISR不调用FreeRTOS API，取抢占优先级7（原始值112，>=16，安全）
	  注意不能低于configMAX_SYSCALL_INTERRUPT_PRIORITY对应的抢占优先级，
	  否则会破坏内核临界区*/
	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 7;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	/*只开接收中断（本模块不主动发送，TX引脚留着给将来发配置命令用）*/
	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

	USART_Cmd(USART3, ENABLE);
}

/**
  * 函    数：GPS处理（任务中周期调用）
  * 说    明：把接收环形缓冲里的字节逐个取出，按行组帧后解析
  */
void GPS_Update(void)
{
	uint8_t b;

	while (RxTail != RxHead)
	{
		b = RxBuf[RxTail];
		RxTail = (uint16_t)((RxTail + 1) % GPS_RX_BUF_SIZE);

		if (b == '\n')							/* 一行结束 */
		{
			if (LineLen > 0)
			{
				if (LineBuf[LineLen - 1] == '\r')	/* 去掉行尾的\r */
				{
					LineLen --;
				}
				LineBuf[LineLen] = '\0';
				GPS_ParseLine(LineBuf, LineLen);
				LineLen = 0;
			}
		}
		else if (b != '\r')
		{
			if (LineLen < (GPS_LINE_SIZE - 1))
			{
				LineBuf[LineLen ++] = (char)b;
			}
			else
			{
				LineLen = 0;					/* 超长（多半是波特率不对），丢弃重新同步 */
			}
		}
	}
}

/**
  * 函    数：取定位结果
  * 参    数：Lat/Lon 输出经纬度（度），Alt输出海拔（m），不需要的传NULL
  * 返 回 值：1=有有效定位，0=未定位
  */
uint8_t GPS_GetFix(float *Lat, float *Lon, float *Alt)
{
	if (GPS_Fix == GPS_FIX_NONE)
	{
		return 0;
	}

	if (Lat) { *Lat = GPS_Latitude; }
	if (Lon) { *Lon = GPS_Longitude; }
	if (Alt) { *Alt = GPS_Altitude; }

	return 1;
}

/**
  * 函    数：运行时切换波特率（重新初始化USART3）
  * 参    数：BaudRate 目标波特率
  * 说    明：不确定性排查用：9600 -> 38400 -> 115200 依次试
  */
void GPS_SetBaudRate(uint32_t BaudRate)
{
	USART_InitTypeDef USART_InitStructure;

	USART_Cmd(USART3, DISABLE);

	USART_InitStructure.USART_BaudRate = BaudRate;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART3, &USART_InitStructure);

	LineLen = 0;
	RxHead = RxTail = 0;

	USART_Cmd(USART3, ENABLE);
}

/**
  * 函    数：USART3中断服务：接收字节存入环形缓冲
  */
void USART3_IRQHandler(void)
{
	if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
	{
		uint8_t b = (uint8_t)USART_ReceiveData(USART3);
		uint16_t next = (uint16_t)((RxHead + 1) % GPS_RX_BUF_SIZE);

		if (next != RxTail)
		{
			RxBuf[RxHead] = b;
			RxHead = next;
			GPS_RxBytes ++;
		}
		else
		{
			GPS_Overflow ++;			/* 缓冲满，丢弃并计数 */
		}
	}
}
