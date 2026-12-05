/************************************************************
 * 智能车整合工程: 电机 PWM + 舵机 + 超声测距 + OLED + 24C02
 *
 * 资源分配
 *   TIM4 CH3/CH4 (PB8/PB9)  电机调速 PWM
 *   TIM3 CH3 (PB0)           舵机 PWM, CH4 (PB1) 预留给红外
 *   TIM2                     超声计时
 *   EXTI4 (PB4)              超声回波
 *   PB6/PB7 软件 IIC         OLED 和 24C02 共用
 *   PA8 按键, PA11 蜂鸣器
 *
 * 运行流程
 *   1. 上电自检: EEPROM -> 舵机扫一遍 -> 超声测距 -> OLED 显示结果
 *   2. 等待按键 (或倒计时 5s) 后出发
 *   3. 简单避障: 前方远就直行; 近了就停车, 舵机左右看, 往空的一侧转;
 *      两边都堵就后退并原地掉头
 ************************************************************/
#include "config.h"

/* ---------------- 可调参数 ---------------- */
#define SAFE_DIST_DEFAULT  25     /* 默认安全距离 cm, 小于它就开始避障 */
#define TURN_MS            350    /* 转 90 度左右所需时间, 需实测 */
#define UTURN_MS           700    /* 掉头 180 度所需时间, 需实测 */
#define BACK_MS            300    /* 两边都堵时先后退的时间 */
#define START_WAIT_S       5      /* 不按键时自动出发的倒计时 */
#define SELFTEST_MOTOR     0      /* 1: 自检时电机前后各点动一下 (车要架空) */

/* ---------------- 24C02 存储地址 ---------------- */
#define EE_MAGIC_ADDR      0      /* 存 0xA5 表示参数已初始化 */
#define EE_BOOT_ADDR       1      /* 开机次数, 1 字节 */
#define EE_SAFE_ADDR       2      /* 安全距离, 1 字节 */
#define EE_AVOID_ADDR      3      /* 累计避障次数, 2 字节 (地址 3,4) */
#define EE_MAGIC           0xA5
/* 注意: 地址 255 被 AT24CXX_Check() 用作检测标志, 不要占用 */

/* ---------------- 全局状态 ---------------- */
u8  ee_ok      = 0;
u8  boot_cnt   = 0;
u8  safe_dist  = SAFE_DIST_DEFAULT;
u16 avoid_cnt  = 0;
u16 dist_now   = 0;

/* ---------------- OLED 辅助函数 ---------------- */
/* 无符号数转字符串, 右对齐到 width 位 */
static void u16_to_str(u16 v, u8 width, char *buf)
{
	s8 i;
	for(i = width - 1; i >= 0; i--)
	{
		buf[i] = (v || i == width - 1) ? (v % 10 + '0') : ' ';
		v /= 10;
	}
	buf[width] = '\0';
}

/* 在第 row 行 (0~7) 用 6x8 字体整行显示, 不足 21 个字符补空格以覆盖旧内容 */
static void OLED_Line(u8 row, const char *s)
{
	char buf[22];
	u8 i = 0;
	while(s[i] && i < 21) { buf[i] = s[i]; i++; }
	while(i < 21) buf[i++] = ' ';
	buf[21] = '\0';
	OLED_ShowStr(0, row, (unsigned char *)buf, 1);
}

/* 显示 "前缀 + 数字 + 后缀" */
static void OLED_LineNum(u8 row, const char *pre, u16 v, const char *post)
{
	char line[22], num[6];
	u8 i = 0, j;
	for(j = 0; pre[j]  && i < 21; j++) line[i++] = pre[j];
	u16_to_str(v, 3, num);
	for(j = 0; num[j]  && i < 21; j++) line[i++] = num[j];
	for(j = 0; post[j] && i < 21; j++) line[i++] = post[j];
	line[i] = '\0';
	OLED_Line(row, line);
}

static void Show_Dist(u8 row, u16 d)
{
	if(d == 0) OLED_Line(row, "Dist:  --- cm");
	else       OLED_LineNum(row, "Dist:  ", d, " cm");
}

/* ---------------- 24C02 参数读写 ---------------- */
static void Param_Load(void)
{
	if(AT24CXX_ReadOneByte(EE_MAGIC_ADDR) != EE_MAGIC)
	{
		/* 第一次使用, 写入默认值 */
		AT24CXX_WriteOneByte(EE_BOOT_ADDR, 0);
		AT24CXX_WriteOneByte(EE_SAFE_ADDR, SAFE_DIST_DEFAULT);
		AT24CXX_WriteLenByte(EE_AVOID_ADDR, 0, 2);
		AT24CXX_WriteOneByte(EE_MAGIC_ADDR, EE_MAGIC);
	}
	boot_cnt  = AT24CXX_ReadOneByte(EE_BOOT_ADDR) + 1;
	safe_dist = AT24CXX_ReadOneByte(EE_SAFE_ADDR);
	avoid_cnt = (u16)AT24CXX_ReadLenByte(EE_AVOID_ADDR, 2);
	if(safe_dist < 10 || safe_dist > 100) safe_dist = SAFE_DIST_DEFAULT;
	AT24CXX_WriteOneByte(EE_BOOT_ADDR, boot_cnt);
}

static void Param_SaveAvoid(void)
{
	if(ee_ok) AT24CXX_WriteLenByte(EE_AVOID_ADDR, avoid_cnt, 2);
}

/* ---------------- 上电自检 ---------------- */
static void Self_Test(void)
{
	u16 d;

	OLED_CLS();
	OLED_ShowStr(16, 0, (unsigned char *)"SELF TEST", 2);   /* 8x16 字体占 0~1 行 */

	/* 1. EEPROM */
	ee_ok = (AT24CXX_Check() == 0);
	if(ee_ok)
	{
		Param_Load();
		OLED_LineNum(2, "EEPROM OK  boot:", boot_cnt, "");
	}
	else
	{
		OLED_Line(2, "EEPROM FAIL");
	}

	/* 2. 舵机: 右 -> 左 -> 中 */
	OLED_Line(3, "Servo: sweeping...");
	Servo_SetAngle(SERVO_RIGHT);  delay_ms(500);
	Servo_SetAngle(SERVO_LEFT);   delay_ms(700);
	Servo_SetAngle(SERVO_CENTER); delay_ms(500);
	OLED_Line(3, "Servo: done");

	/* 3. 超声 */
	d = Ultrasonic_ReadMedian();
	Show_Dist(4, d);

	/* 4. 电机 (默认不动, 防止车从桌上跑掉) */
#if SELFTEST_MOTOR
	OLED_Line(5, "Motor: fwd/back");
	Car_Forward(SPEED_FAST); delay_ms(300);
	Car_Back(SPEED_FAST);    delay_ms(300);
	Car_Stop();
#endif
	OLED_LineNum(5, "Safe dist: ", safe_dist, " cm");
	OLED_LineNum(6, "Avoid count: ", avoid_cnt, "");

	Beep(100);
}

/* ---------------- 等待出发 ---------------- */
static void Wait_Start(void)
{
	u16 t, r;
	for(t = 0; t < START_WAIT_S * 10; t++)          /* 每 100ms 查一次按键 */
	{
		if(t % 10 == 0) OLED_LineNum(7, "KEY to go, auto in ", START_WAIT_S - t / 10, "");
		if(KEY == 0)
		{
			delay_ms(20);                            /* 消抖 */
			if(KEY == 0)
			{
				for(r = 0; r < 200 && KEY == 0; r++) delay_ms(10);   /* 等松手, 最多 2s */
				break;
			}
		}
		delay_ms(100);
	}
	OLED_CLS();
	OLED_ShowStr(24, 0, (unsigned char *)"RUNNING", 2);
	Beep(50);
}

/* ---------------- 避障 ---------------- */
/* 转头测某一方向的距离, 无回波按 999 处理 (视为很空) */
static u16 Look(u8 angle)
{
	u16 d;
	Servo_SetAngle(angle);
	delay_ms(400);                 /* 等舵机转到位 */
	d = Ultrasonic_ReadMedian();
	return d ? d : 999;
}

static void Avoid_Obstacle(void)
{
	u16 dl, dr;

	Car_Stop();
	BEEP = BEEP_ON; delay_ms(80); BEEP = BEEP_OFF;
	OLED_Line(6, "State: SCAN");

	dl = Look(SERVO_LEFT);
	dr = Look(SERVO_RIGHT);
	Servo_SetAngle(SERVO_CENTER);

	OLED_LineNum(3, "Left:  ", dl > 998 ? 0 : dl, " cm");
	OLED_LineNum(4, "Right: ", dr > 998 ? 0 : dr, " cm");

	if(dl < safe_dist && dr < safe_dist)
	{
		OLED_Line(6, "State: U-TURN");
		Car_Back(SPEED_FAST);     delay_ms(BACK_MS);
		Car_SpinLeft(SPEED_TURN); delay_ms(UTURN_MS);
	}
	else if(dl >= dr)
	{
		OLED_Line(6, "State: TURN LEFT");
		Car_SpinLeft(SPEED_TURN);  delay_ms(TURN_MS);
	}
	else
	{
		OLED_Line(6, "State: TURN RIGHT");
		Car_SpinRight(SPEED_TURN); delay_ms(TURN_MS);
	}
	Car_Stop();
	delay_ms(200);                 /* 等舵机回中, 车身稳定 */

	avoid_cnt++;
	Param_SaveAvoid();
	OLED_LineNum(5, "Avoid count: ", avoid_cnt, "");
}

/* ---------------- 主函数 ---------------- */
int main(void)
{
	u8 loop = 0;

	Stm32_Clock_Init(9);       /* 8MHz x 9 = 72MHz */
	delay_init(72);
	uart_init(72, 9600);       /* 串口1 PA9/PA10, 后期接 8266 */
	Board_Init();              /* 先关 JTAG, 再配 PB3/PB4 */
	Motor_Init();
	Car_Stop();
	Servo_Init();
	Ultrasonic_Init();
	IIC_Init();
	OLED_Init();

	Self_Test();
	Wait_Start();
	Servo_SetAngle(SERVO_CENTER);

	while(1)
	{
		dist_now = Ultrasonic_Read();

		if(dist_now != 0 && dist_now < safe_dist)
		{
			/* 单次读数可能是干扰, 再用中值确认一次 */
			Car_Stop();
			dist_now = Ultrasonic_ReadMedian();
			if(dist_now != 0 && dist_now < safe_dist)
				Avoid_Obstacle();
		}
		else
		{
			Car_Forward(SPEED_FAST);
		}

		/* OLED 刷一行约 20ms, 不要每圈都刷, 否则拖慢测距 */
		if(++loop >= 5)
		{
			loop = 0;
			Show_Dist(2, dist_now);
			OLED_Line(6, "State: FORWARD");
		}
		delay_ms(10);
	}
}
