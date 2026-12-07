#include "config.h"

static volatile u8  us_wait = 0;    /* 1: 正在等回波 */
static volatile u8  us_done = 0;    /* 1: 已收到回波 */
static volatile u16 us_time = 0;    /* 回波时刻的 TIM2 计数值, 单位 us */

void Ultrasonic_Init(void)
{
	RCC->APB2ENR |= 1<<3;        /* PORTB 时钟使能 */
	GPIOB->CRL &= 0XFF00FFFF;
	GPIOB->CRL |= 0X00380000;    /* PB5 推挽输出(TRIG), PB4 上/下拉输入(ECHO), 与例程相同 */
	US_TRIG = 0;

	RCC->APB1ENR |= 1<<0;        /* TIM2 时钟使能 */
	TIM2->CR1 = 0;
	TIM2->PSC = 71;              /* 1MHz, 1us 加 1 */
	TIM2->ARR = 0xFFFF;
	TIM2->EGR = 1;               /* 产生更新事件, 让 PSC 立即生效 */
	TIM2->SR  = 0;

	Ex_NVIC_Config(GPIO_B, 4, FTIR);      /* PB4 下降沿触发 EXTI4 */
	MY_NVIC_Init(2, 2, EXTI4_IRQn, 2);
}

/* 回波中断: 记下时间即可, 计算放到主程序 */
void EXTI4_IRQHandler(void)
{
	if(us_wait)
	{
		us_time = TIM2->CNT;
		us_done = 1;
		us_wait = 0;
	}
	EXTI->PR = 1<<4;             /* 清除 LINE4 中断标志 */
}

u16 Ultrasonic_Read(void)
{
	u8  i;
	u32 cm;

	us_done = 0;
	us_wait = 0;
	EXTI->PR = 1<<4;
	TIM2->CNT = 0;
	TIM2->CR1 |= 0x01;           /* 开始计时 */

	for(i = 0; i < 8; i++)       /* 8 个 24us 周期的方波 (约 40kHz), 与例程相同 */
	{
		US_TRIG = 1;
		delay_us(12);
		US_TRIG = 0;
		delay_us(12);
	}
	EXTI->PR = 1<<4;             /* 丢掉发射期间的干扰沿 */
	us_wait = 1;

	while(!us_done && TIM2->CNT < US_TIMEOUT_US);
	us_wait = 0;
	TIM2->CR1 &= ~0x01;          /* 停止计时 */

	if(!us_done) return 0;

	cm = (u32)us_time * 17 / 1000;
	if(cm > US_OFFSET_CM) cm -= US_OFFSET_CM;
	else cm = 1;
	return (u16)cm;
}

/* 连测 3 次取中值. 两次之间隔 10ms, 等上一次的余波散掉 */
u16 Ultrasonic_ReadMedian(void)
{
	u16 a, b, c, t;
	a = Ultrasonic_Read(); delay_ms(10);
	b = Ultrasonic_Read(); delay_ms(10);
	c = Ultrasonic_Read();
	if(a > b) { t = a; a = b; b = t; }
	if(b > c) { t = b; b = c; c = t; }
	if(a > b) { t = a; a = b; b = t; }
	return b;
}
