#include "config.h"

void Servo_Init(void)
{
	RCC->APB1ENR |= 1<<1;        /* TIM3 时钟使能 */
	RCC->APB2ENR |= 1<<3;        /* PORTB 时钟使能 */
	GPIOB->CRL &= 0XFFFFFFF0;
	GPIOB->CRL |= 0X0000000B;    /* PB0 复用推挽输出 */

	TIM3->ARR = 19999;           /* 20000 个 1us = 20ms */
	TIM3->PSC = 71;              /* 72MHz / 72 = 1MHz */
	TIM3->CCMR2 &= 0xFF00;
	TIM3->CCMR2 |= 6<<4;         /* CH3 PWM1 模式: CNT < CCR 时输出高电平 */
	TIM3->CCMR2 |= 1<<3;         /* CH3 预装载使能 */
	TIM3->CCER  |= 1<<8;         /* OC3 输出使能 */
	SG_PWM_VAL = (SERVO_MIN_US + SERVO_MAX_US) / 2;   /* 上电先回中 */
	TIM3->CR1 = 0x80;            /* ARPE 使能 */
	TIM3->CR1 |= 0x01;           /* 启动 TIM3 */
}

/* 设置舵机角度 0~180 度, 脉宽在 0.5ms~2.5ms 之间线性变化 */
void Servo_SetAngle(u8 deg)
{
	if(deg > 180) deg = 180;
	SG_PWM_VAL = SERVO_MIN_US + (u32)deg * (SERVO_MAX_US - SERVO_MIN_US) / 180;
}
