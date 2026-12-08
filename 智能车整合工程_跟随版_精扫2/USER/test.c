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
 *   3. APP_MODE = MODE_AVOID:  简单避障: 前方远就直行; 近了就停车,
 *      舵机左右看, 往空的一侧转; 两边都堵就后退并原地掉头
 *      APP_MODE = MODE_FOLLOW: 跟随慢速移动目标 (中期检查):
 *      舵机在当前方位附近左右小幅扫描, 把最近的物体当作目标,
 *      按目标方位转向, 按距离调速, 让车和目标保持 FOLLOW_DIST
 ************************************************************/
#include "config.h"

/* ---------------- 运行模式 ---------------- */
#define MODE_AVOID         0
#define MODE_FOLLOW        1
#define APP_MODE           MODE_FOLLOW   /* 中期检查用跟随; 改成 MODE_AVOID 恢复避障 */

/* ---------------- 跟随参数 (需上车调) ---------------- */
#define FOLLOW_DIST        30     /* 与目标保持的距离 cm (第一版 20 太近, 来不及反应) */
#define FOLLOW_DEAD        5      /* 距离误差在 ±5cm 内就不前后动 */
#define FOLLOW_TOO_CLOSE   12     /* 比这还近就快速后退 */
#define FOLLOW_LOST_DIST   70     /* 大范围搜索时, 超过这个距离不认为是目标 */
#define FOLLOW_GATE        25     /* 跟踪中允许目标一轮内远离多少 cm (门限 = 上次距离 + 25) */
#define FOLLOW_MAX_DIST    100    /* 跟踪门限的上限 */
#define FOLLOW_LOST_CNT    4      /* 连续几轮没看到目标才算丢失 */
#define MISS_STEP_ADD      10     /* 每多丢一轮, 扫描范围左右各再放宽 10 度 */
#define MISS_SETTLE_ADD    20     /* 扫描范围放宽后, 舵机多等 20ms */
/* CCR 越大越慢, 占空比 = (900 - CCR) / 900. 电机有死区, 占空比太低转不动.
 * 第一版用 600 (33%) 实测车不动, 改为 350 (61%). 还不动就继续调小 */
#define FOLLOW_CCR_SLOW    350    /* 能让车动起来的最慢档 */
#define FOLLOW_CCR_FAST    100    /* 追赶时最快档 */
#define FOLLOW_KP          20     /* 每多 1cm 误差, CCR 减小多少 (加速) */
#define FOLLOW_BACK_CCR    350    /* 稍近时慢慢后退的速度 */
#define FOLLOW_BACK_FAST   150    /* 太近 (< TOO_CLOSE) 时后退的速度 */
#define FOLLOW_SPIN_CCR    SPEED_TURN /* 原地转向速度, 必须和测 FOLLOW_LAP_MS 时一样 */
#define FOLLOW_LAP_MS      2850   /* 原地转一整圈的时间, 2026-12-05 旋转测试模式 4 实测平均值.
                                   * 原来按 TURN_MS(3020ms/90 度) 算, 比实际慢了约 4 倍, 所以转过头 */
#define TURN_GAIN          50     /* 每次只转偏差的 50%, 剩下的下一轮再修 (上一版 40, 跟得慢) */
#define TURN_MAX_DEG       20     /* 一次最多转 20 度 (上一版 15) */
#define TURN_MIN_DEG       5      /* 一次最少转 5 度, 太短轮子起不来 */
#define TURN_COAST_MS      40     /* 估计的惯性滑行时间, 提前这么久停 (上一版 60, 通电时间被扣得太多) */
#define TURN_BRAKE_MS      30     /* 反向刹车时间, 太长会往回转 */
#define TURN_BRAKE_MIN_MS  60     /* 转的时间短于这个就不刹车 */
#define TURN_SETTLE_MS     80     /* 转完等车停稳再扫描 */

/* ---------------- 转向方法 ----------------
 * 1: 边转边看. 舵机回正, 车朝目标一侧原地转, 超声一直测正前方,
 *    连续 2 次测到目标就刹车. 一次到位, 不靠时间换算
 * 2: 精扫后一次转到位. 车停下, 舵机在目标附近每 FINE_STEP 度测一次,
 *    找出目标左右边缘取中间, 按 FOLLOW_LAP_MS 换算时间一次转过去
 * 0: 旧方法, 每次转偏差的 TURN_GAIN%, 多次修正 */
#define TURN_METHOD        2

/* 方法 1 参数 */
#define SEEK_EARLY_DEG     15     /* 转到"偏离角 - 15 度"之前看到的不算 (防止扫到旁边的墙就停) */
#define SEEK_LATE_DEG      30     /* 转过"偏离角 + 30 度"还没看到就停车, 不会一直转 */
#define SEEK_SERVO_MS      120    /* 开始转的前 120ms 舵机还在回正, 这段读数不算 */
#define SEEK_NEAR          15     /* 比上次目标近 15cm 以内才算目标 */
#define SEEK_FAR           25     /* 比上次目标远 25cm 以内才算目标 (目标可能边转边往后走) */
#define SEEK_EXTRA_MS      40     /* 看到目标后再多转多久. 波束有宽度, 刚看到时车头还没正对 */

/* 方法 2 参数 */
#define FINE_SPAN          30     /* 在目标方向左右各 30 度内精扫 */
#define FINE_STEP          5      /* 精扫步距 */
#define FINE_SETTLE_MS     35     /* 舵机每转一步等多久 */
#define FINE_GAIN          90     /* 转偏差的 90% (留一点余量防过头) */
#define FINE_MAX_DEG       60     /* 一次最多转 60 度 */
#define TRACK_STEP         12     /* 跟踪时舵机左右偏多少度扫描 (上一版 8) */
#define TRACK_SETTLE_MS    60     /* 舵机每转 TRACK_STEP 度后等多久再测距 */
#define FOLLOW_MATCH       15     /* 跟踪时, 距离和上次目标距离相差 15cm 内才认作目标 */
#define SEARCH_MATCH       25     /* 大范围搜索时的同一标准, 丢失期间目标可能走远, 放宽些 */
#define CENTER_PULL        4      /* 三个方向都看到目标时, 方向往中位靠多少度 */
#define AIM_DEAD           20     /* 目标偏离车头超过 20 度才停车精扫、原地转 */
#define STEER_DEAD         6      /* 前进时偏差超过 6 度就边走边修正 */
#define STEER_CCR_PER_DEG  15     /* 每偏 1 度, 内侧轮 CCR 加 15 (变慢). 修正太猛就调小 */
#define STEER_MAX          350    /* 内侧轮最多比外侧慢多少 CCR */
#define STEER_INNER_MAX    800    /* 内侧轮 CCR 上限, 再大就基本停转了 */
#define FOLLOW_TURN_INVERT 0      /* 车总往目标的反方向转时改成 1 */
#define SCAN_MIN           30     /* 舵机扫描范围 */
#define SCAN_MAX           150
#define SCAN_STEP          15     /* 丢失目标后大范围搜索的步距 */

/* ---------------- 可调参数 ---------------- */
#define SAFE_DIST_DEFAULT  25     /* 默认安全距离 cm, 小于它就开始避障 */
#define TURN_MS            3020   /* 转 90 度所需时间, 2026-12-05 实测 */
#define UTURN_MS           5100   /* 掉头 180 度所需时间, 2026-12-05 实测 */
/* 注意: delay_ms 最多约 1864ms, 超过会溢出变短, 转弯延时必须用 Delay_Long */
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
		Car_SpinLeft(SPEED_TURN); Delay_Long(UTURN_MS);
	}
	else if(dl >= dr)
	{
		OLED_Line(6, "State: TURN LEFT");
		Car_SpinLeft(SPEED_TURN);  Delay_Long(TURN_MS);
	}
	else
	{
		OLED_Line(6, "State: TURN RIGHT");
		Car_SpinRight(SPEED_TURN); Delay_Long(TURN_MS);
	}
	Car_Stop();
	delay_ms(200);                 /* 等舵机回中, 车身稳定 */

	avoid_cnt++;
	Param_SaveAvoid();
	OLED_LineNum(5, "Avoid count: ", avoid_cnt, "");
}

/* ---------------- 跟随 ---------------- */
/* 舵机角度换算成"目标偏离车头的角度", 正数表示目标在左边.
 * 用 SERVO_LEFT 判断符号, 以后交换 SERVO_LEFT/RIGHT 时这里不用改 */
static s16 Aim_Offset(u8 angle)
{
	s16 off = (s16)angle - SERVO_CENTER;
	off = (SERVO_LEFT > SERVO_CENTER) ? off : (s16)-off;
#if FOLLOW_TURN_INVERT
	off = -off;
#endif
	return off;
}

static u16 Abs_Diff16(u16 a, u16 b) { return a > b ? a - b : b - a; }

static u8 Clamp_Angle(s16 a)
{
	if(a < SCAN_MIN) return SCAN_MIN;
	if(a > SCAN_MAX) return SCAN_MAX;
	return (u8)a;
}

/* 转到某角度测一次; 没回波或超过 maxd 返回 0 */
static u16 Probe(u8 angle, u16 settle_ms, u16 maxd)
{
	u16 d;
	Servo_SetAngle(angle);
	delay_ms(settle_ms);
	d = Ultrasonic_Read();
	if(d > maxd) d = 0;
	return d;
}

/* 在 aim 及其左右各 step 度共测 3 次, 找目标的新方向.
 * 扫描方向每轮交替 (这轮左->中->右, 下轮右->中->左), 舵机每次只转
 * step 度, 不来回大跳.
 *
 * 怎么认目标: 不再"谁最近就是谁", 而是看距离和上次的目标距离 (*dist 传入)
 * 是否接近 (相差不超过 FOLLOW_MATCH). 旁边更近的墙、桌腿和目标距离不同,
 * 不会被当成目标.
 *
 * 怎么定方向: 把认出是目标的几个方向取平均. 目标往左走, 右边那次就测不到
 * 目标, 平均值自然往左挪; 车头转过去后, 外侧那次测不到目标, 方向又会挪回来.
 * 三个方向都测到目标 (目标很宽或很近) 时分不出偏哪边, 就往中位靠一点,
 * 防止方向停在一边让车一直转.
 *
 * maxd 为本轮距离门限; 找到返回 1, 并更新 *aim 和 *dist */
static u8 Track(u8 *aim, u16 *dist, u8 step, u16 settle_ms, u16 maxd)
{
	static u8 dir = 0;
	u8  a[3], i, n = 0;
	u16 d[3], ref = *dist, dmin = 0;
	u16 sum = 0;
	s16 newaim;

	a[1] = *aim;
	a[0] = Clamp_Angle((s16)*aim - step);
	a[2] = Clamp_Angle((s16)*aim + step);

	for(i = 0; i < 3; i++)
	{
		u8 k = dir ? (2 - i) : i;
		d[k] = Probe(a[k], settle_ms, maxd);
	}
	dir = !dir;

	for(i = 0; i < 3; i++)
	{
		if(d[i] == 0) continue;
		if(ref && Abs_Diff16(d[i], ref) > FOLLOW_MATCH) continue;   /* 距离对不上, 不是目标 */
		sum += a[i];
		n++;
		if(dmin == 0 || d[i] < dmin) dmin = d[i];
	}
	if(n == 0) return 0;

	newaim = (s16)(sum / n);
	if(n == 3)
	{
		/* 三个方向都看到目标, 往中位靠 CENTER_PULL 度 */
		if(newaim > SERVO_CENTER + CENTER_PULL)      newaim -= CENTER_PULL;
		else if(newaim < SERVO_CENTER - CENTER_PULL) newaim += CENTER_PULL;
		else                                         newaim = SERVO_CENTER;
	}
	*aim  = Clamp_Angle(newaim);
	*dist = dmin;
	return 1;
}

/* 停车后大范围扫一遍找目标. 找到返回 1.
 * ref 为丢失前的目标距离 (0 表示还没有目标): 有 ref 时优先选距离接近 ref 的,
 * 都对不上才退回到"选最近的". 从上次丢失的那一侧先扫, 那边最可能找到 */
static u8 Search(u8 *aim, u16 *dist, u16 ref)
{
	u16 d, dnear = 0xFFFF, dmatch = 0xFFFF;
	u8  ang, best_near = SERVO_CENTER, best_match = SERVO_CENTER;
	u8  i, n = (SCAN_MAX - SCAN_MIN) / SCAN_STEP + 1;
	u8  from_max = (*aim > SERVO_CENTER);

	Car_Stop();
	for(i = 0; i < n; i++)
	{
		ang = from_max ? (SCAN_MAX - i * SCAN_STEP) : (SCAN_MIN + i * SCAN_STEP);
		d = Probe(ang, (i == 0) ? 300 : 120, FOLLOW_LOST_DIST);   /* 第一个点舵机可能要转很远 */
		if(d == 0) continue;
		if(d < dnear) { dnear = d; best_near = ang; }
		if(ref && Abs_Diff16(d, ref) <= SEARCH_MATCH && Abs_Diff16(d, ref) < Abs_Diff16(dmatch, ref))
		{
			dmatch = d; best_match = ang;
		}
	}
	if(dmatch != 0xFFFF) { *aim = best_match; *dist = dmatch; return 1; }
	if(dnear  != 0xFFFF) { *aim = best_near;  *dist = dnear;  return 1; }
	return 0;
}

#if TURN_METHOD != 1
/* 按角度定时转向: 原地转 deg 度后停下, 返回实际转的度数.
 * 转速来自旋转测试工程模式 4 实测的 FOLLOW_LAP_MS (SPEED_TURN 下转一圈的时间).
 * 上一版是"一直转到下一轮扫描", 一轮要 0.2~0.4s, 车转得比舵机跟得快, 就会转过头 */
static u8 Turn_Pulse(s16 off, u8 gain, u8 max_deg)
{
	s16 deg = (off > 0 ? off : -off);
	u32 ms;

	deg = deg * gain / 100;                 /* 只转偏差的一部分, 剩下的下一轮再修 */
	if(deg > max_deg) deg = max_deg;
	if(deg < TURN_MIN_DEG) deg = TURN_MIN_DEG;
	ms = (u32)deg * FOLLOW_LAP_MS / 360;

	/* 停车后还会滑一点, 提前 TURN_COAST_MS 停; 转的时间很短时最多只提前一半 */
	if(ms > 2 * TURN_COAST_MS) ms -= TURN_COAST_MS;
	else ms = ms / 2;

	if(off > 0) Car_SpinLeft(FOLLOW_SPIN_CCR);
	else        Car_SpinRight(FOLLOW_SPIN_CCR);
	if(ms) Delay_Long((u16)ms);

	/* 反向点一下刹车. Car_Stop 只是断电, 轮子会靠惯性再转一段.
	 * 转的时间太短时车还没转起来, 反向反而会往回转, 就不刹 */
	if(ms >= TURN_BRAKE_MIN_MS)
	{
		if(off > 0) Car_SpinRight(FOLLOW_SPIN_CCR);
		else        Car_SpinLeft(FOLLOW_SPIN_CCR);
		delay_ms(TURN_BRAKE_MS);
	}
	Car_Stop();
	delay_ms(TURN_SETTLE_MS);                     /* 等车停稳再测距 */
	return (u8)deg;
}

#endif

#if TURN_METHOD != 1
/* 方向补偿: 车头转了 turned 度, aim 往中位挪同样的度数 */
static void Aim_Compensate(u8 *aim, u8 turned)
{
	if(*aim > SERVO_CENTER) *aim = (*aim - SERVO_CENTER > turned) ? *aim - turned : SERVO_CENTER;
	else                    *aim = (SERVO_CENTER - *aim > turned) ? *aim + turned : SERVO_CENTER;
	Servo_SetAngle(*aim);
}

#endif

#if TURN_METHOD == 1
/* ---------------- 毫秒计时: TIM1 ----------------
 * TIM2 超声, TIM3 舵机, TIM4 电机, 只剩 TIM1 空闲.
 * TIM1 在 APB2 (72MHz), PSC = 35999 -> 2kHz, 一格 0.5ms. 16 位计数 32.7s 溢出,
 * 每次读时把增量累加到 32 位变量里, 两次读之间不超过 32s 就不会错 */
static u32 tick_total = 0;
static u16 tick_last  = 0;

static void Ms_Init(void)
{
	RCC->APB2ENR |= 1<<11;
	TIM1->CR1 = 0;
	TIM1->PSC = 35999;
	TIM1->ARR = 0xFFFF;
	TIM1->EGR = 1;
	TIM1->SR  = 0;
	TIM1->CR1 = 0x01;
	tick_last  = TIM1->CNT;
	tick_total = 0;
}

static u32 Ms_Now(void)
{
	u16 c = TIM1->CNT;
	tick_total += (u16)(c - tick_last);
	tick_last = c;
	return tick_total / 2;
}

/* 方法 1: 边转边看. 找到返回 1, *found 为看到目标时的距离 */
static u8 Turn_Seek(s16 off, u16 ref, u16 *found)
{
	u16 aoff = (u16)(off > 0 ? off : -off);
	u32 t_min, t_max, now;
	u16 dd = 0;
	u8  hit = 0;

	t_min = (aoff > SEEK_EARLY_DEG) ? (u32)(aoff - SEEK_EARLY_DEG) * FOLLOW_LAP_MS / 360 : 0;
	if(t_min < SEEK_SERVO_MS) t_min = SEEK_SERVO_MS;
	t_max = (u32)(aoff + SEEK_LATE_DEG) * FOLLOW_LAP_MS / 360;

	Servo_SetAngle(SERVO_CENTER);
	Ms_Init();
	if(off > 0) Car_SpinLeft(FOLLOW_SPIN_CCR);
	else        Car_SpinRight(FOLLOW_SPIN_CCR);

	while(1)
	{
		dd  = Ultrasonic_Read();
		now = Ms_Now();
		if(now >= t_min && dd && dd + SEEK_NEAR >= ref && dd <= ref + SEEK_FAR)
		{
			if(++hit >= 2) break;       /* 连续 2 次才算, 防偶发读数 */
		}
		else hit = 0;

		if(now > t_max)
		{
			Car_Stop();                 /* 转过头还没看到: 停车, 交给跟踪/搜索去找 */
			delay_ms(TURN_SETTLE_MS);
			return 0;
		}
		delay_ms(3);
	}

	if(SEEK_EXTRA_MS) delay_ms(SEEK_EXTRA_MS);
	if(off > 0) Car_SpinRight(FOLLOW_SPIN_CCR);   /* 反向刹车 */
	else        Car_SpinLeft(FOLLOW_SPIN_CCR);
	delay_ms(TURN_BRAKE_MS);
	Car_Stop();
	delay_ms(TURN_SETTLE_MS);
	*found = dd;
	return 1;
}

#endif

#if TURN_METHOD == 2
/* 方法 2: 车停着, 舵机在 aim 左右 FINE_SPAN 度内每 FINE_STEP 度测一次,
 * 距离和 ref 对得上的方向里, 取第一个和最后一个的中间作为目标方向.
 * 找到返回 1 */
static u8 Fine_Scan(u8 aim, u16 ref, u8 *out, u16 *found)
{
	u8  a, a0, a1, first = 0, last = 0, got = 0;
	u16 dd, dmin = 0;

	Car_Stop();
	a0 = Clamp_Angle((s16)aim - FINE_SPAN);
	a1 = Clamp_Angle((s16)aim + FINE_SPAN);
	Servo_SetAngle(a0);
	delay_ms(150);                  /* 第一步可能要转 30 多度 */

	for(a = a0; a <= a1; a += FINE_STEP)
	{
		dd = Probe(a, FINE_SETTLE_MS, FOLLOW_MAX_DIST);
		if(dd && dd + FOLLOW_MATCH >= ref && dd <= ref + FOLLOW_GATE)
		{
			if(!got) { first = a; got = 1; }
			last = a;
			if(dmin == 0 || dd < dmin) dmin = dd;
		}
	}
	if(!got) return 0;
	*out   = (u8)(((u16)first + last) / 2);
	*found = dmin;
	return 1;
}

#endif

/* 按目标距离和方位输出电机动作, 返回状态文字供 OLED 显示.
 * 先按 TURN_METHOD 对准方向, 再按距离前进/后退/停.
 * 方法 1 没找到目标时返回 "SEEK FAIL", 由 Follow_Run 进入丢失处理 */
static const char *Follow_Drive(u16 *pd, u8 *aim)
{
	s16 err;
	s16 off = Aim_Offset(*aim);
	s16 ccr;
	u8  turned = 0;

	if(*pd < FOLLOW_TOO_CLOSE)
	{
		Car_Back(FOLLOW_BACK_FAST);         /* 太近先退, 不转向 */
		return "BACK FAST";
	}

	if(off > AIM_DEAD || off < -AIM_DEAD)
	{
#if TURN_METHOD == 1
		u16 nd;
		if(!Turn_Seek(off, *pd, &nd))
		{
			*aim = SERVO_CENTER;
			return "SEEK FAIL";
		}
		*pd  = nd;
		*aim = SERVO_CENTER;                /* 车头已对准目标 */
		turned = 1;
#elif TURN_METHOD == 2
		u8  na;
		u16 nd;
		if(Fine_Scan(*aim, *pd, &na, &nd)) { *aim = na; *pd = nd; off = Aim_Offset(na); }
		if(off > AIM_DEAD || off < -AIM_DEAD)
		{
			turned = Turn_Pulse(off, FINE_GAIN, FINE_MAX_DEG);
			Aim_Compensate(aim, turned);
		}
		else Servo_SetAngle(*aim);
#else
		turned = Turn_Pulse(off, TURN_GAIN, TURN_MAX_DEG);
		Aim_Compensate(aim, turned);
#endif
	}

	err = (s16)*pd - FOLLOW_DIST;
	if(err < -FOLLOW_DEAD)
	{
		Car_Back(FOLLOW_BACK_CCR);
		return "BACK";
	}
	if(err > FOLLOW_DEAD)
	{
		/* 离得远: 误差越大越快 (CCR 越小越快) */
		ccr = FOLLOW_CCR_SLOW - FOLLOW_KP * (err - FOLLOW_DEAD);
		if(ccr < FOLLOW_CCR_FAST) ccr = FOLLOW_CCR_FAST;

		/* 边走边修正: 偏差在 STEER_DEAD ~ AIM_DEAD 之间时不停车精扫,
		 * 只把内侧轮放慢, 偏多少度放慢多少. 原来 20 度以内完全不管, 车会一直斜着走.
		 * 电机 A 在右侧, B 在左侧: 目标在左 (off > 0) 就放慢左轮 B */
		off = Aim_Offset(*aim);            /* 转向后 aim 已补偿, 重新算 */
		if(off > STEER_DEAD || off < -STEER_DEAD)
		{
			s16 slow = (s16)((off > 0 ? off : -off) * STEER_CCR_PER_DEG);
			s16 inner;
			if(slow > STEER_MAX) slow = STEER_MAX;
			inner = ccr + slow;
			if(inner > STEER_INNER_MAX) inner = STEER_INNER_MAX;
			if(off > 0) { Motor_Set(DIR_FWD, (u16)ccr, DIR_FWD, (u16)inner); BL = 0; BR = 1; return "FORWARD L"; }
			else        { Motor_Set(DIR_FWD, (u16)inner, DIR_FWD, (u16)ccr); BL = 1; BR = 0; return "FORWARD R"; }
		}
		Car_Forward((u16)ccr);
		return "FORWARD";
	}

	Car_Stop();
	if(turned) return (off > 0) ? "TURN LEFT" : "TURN RIGHT";
	return "HOLD";
}

static void Show_State(const char *st)
{
	char line[22] = "State: ";
	u8 i = 7, j = 0;
	while(st[j] && i < 21) line[i++] = st[j++];
	line[i] = '\0';
	OLED_Line(6, line);
}

static void Follow_Run(void)
{
	u8  aim  = SERVO_CENTER;
	u8  lost = FOLLOW_LOST_CNT;     /* 一开始先大范围找一次 */
	u8  loop = 0;
	u16 d = 0;                      /* 最近一次看到目标时的距离 */
	u8  last_straight = 0;          /* 上一轮是否在直线前进或后退 */
	const char *st;

	OLED_LineNum(5, "Keep: ", FOLLOW_DIST, " cm");

	while(1)
	{
		if(lost >= FOLLOW_LOST_CNT)
		{
			Show_State("SEARCH");
			Show_Dist(2, 0);
			/* d 是丢失前最后一次看到目标的距离, 开机时为 0 (选最近的) */
			if(!Search(&aim, &d, d)) continue;   /* 没找到就停车继续搜 */
			lost = 0;
			Servo_SetAngle(aim);                 /* 搜索结束时舵机在最边上, 先转回目标方向 */
			Beep(30);
			delay_ms(200);
		}
		else
		{
			/* 距离门限跟着上次距离走: 目标被拉远时, 超过 60cm 也还认 */
			u16 maxd = d + FOLLOW_GATE;
			if(maxd < FOLLOW_LOST_DIST) maxd = FOLLOW_LOST_DIST;
			if(maxd > FOLLOW_MAX_DIST)  maxd = FOLLOW_MAX_DIST;

			if(Track(&aim, &d, TRACK_STEP + MISS_STEP_ADD * lost,
			         TRACK_SETTLE_MS + MISS_SETTLE_ADD * lost, maxd))
			{
				lost = 0;
			}
			else
			{
				/* 这一轮没看到: 上一轮是直行前进或直线后退就继续; 是在转向就停下,
				 * 免得看不见目标还一直转. 下一轮扫描范围放宽;
				 * 连续 FOLLOW_LOST_CNT 轮没看到才停车大范围搜 */
				lost++;
				if(!last_straight) Car_Stop();
				if(lost == 2) Show_State("MISS");
				continue;
			}
		}

		/* 舵机留在扫描终点, 下一轮反向扫回来, 不再额外跳回 aim */
		st = Follow_Drive(&d, &aim);
		if(st[0] == 'S' && st[1] == 'E')
		{
			/* 边转边看没找到: 当作丢了一轮, 下一轮放宽扫描范围找 */
			lost = 1;
			Show_State(st);
			continue;
		}
		/* "FORWARD" / "BACK" / "BACK FAST" 是直线动作 */
		last_straight = (st[0] == 'B') || (st[0] == 'F' && st[1] == 'O');

		if(++loop >= 3)                          /* OLED 刷新慢, 每 3 轮刷一次 */
		{
			loop = 0;
			Show_Dist(2, d);
			OLED_LineNum(3, "Aim: ", aim, " deg");
			Show_State(st);
		}
	}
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

#if APP_MODE == MODE_FOLLOW
	(void)loop;
	Follow_Run();                  /* 不会返回 */
#endif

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
