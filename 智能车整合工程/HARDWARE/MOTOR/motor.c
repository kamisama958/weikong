#include "config.h"

/* 电机 PWM 初始化, 寄存器配置与"小车定时运行"例程的 PWM_Init(900,0) 相同 */
void Motor_Init(void)
{
	RCC->APB1ENR |= 1<<2;        /* TIM4 时钟使能 */
	RCC->APB2ENR |= 1<<3;        /* PORTB 时钟使能 */

	GPIOB->CRH &= 0X00000000;
	GPIOB->CRH |= 0X333333BB;    /* PB8,PB9 复用推挽(PWM); PB10~PB15 推挽输出 */
	GPIOB->ODR &= ~(0x3F<<10);   /* 方向脚和指示灯先全部拉低, 上电不乱转 */

	TIM4->ARR = MOTOR_ARR;
	TIM4->PSC = 0;               /* 不分频, 72MHz 计数 */
	TIM4->CCR3 = SPEED_STOP;
	TIM4->CCR4 = SPEED_STOP;
	TIM4->CCMR2 |= 7<<4;         /* CH3 PWM2 模式 */
	TIM4->CCMR2 |= 1<<3;         /* CH3 预装载使能 */
	TIM4->CCMR2 |= 7<<12;        /* CH4 PWM2 模式 */
	TIM4->CCMR2 |= 1<<11;        /* CH4 预装载使能 */
	TIM4->CCER  |= 1<<8;         /* OC3 输出使能 */
	TIM4->CCER  |= 1<<12;        /* OC4 输出使能 */
	TIM4->CR1 = 0x80;            /* ARPE 使能 */
	TIM4->CR1 |= 0x01;           /* 启动 TIM4 */
}

/* 设置两个电机的方向和速度. IN1/IN2 不能同时为 1 */
void Motor_Set(u8 dirA, u16 ccrA, u8 dirB, u16 ccrB)
{
	if(dirA == DIR_STOP) ccrA = SPEED_STOP;
	if(dirB == DIR_STOP) ccrB = SPEED_STOP;

	Right1 = (dirA == DIR_FWD);
	Right2 = (dirA == DIR_BACK);
	Left1  = (dirB == DIR_FWD);
	Left2  = (dirB == DIR_BACK);

	Pwm_Left  = ccrA;    /* CCR3 -> EN12 -> 电机A */
	Pwm_Right = ccrB;    /* CCR4 -> EN34 -> 电机B */
}

void Car_Forward(u16 speed)   { Motor_Set(DIR_FWD,  speed, DIR_FWD,  speed); BL=1; BR=1; }
void Car_Back(u16 speed)      { Motor_Set(DIR_BACK, speed, DIR_BACK, speed); BL=1; BR=1; }
void Car_Left(u16 speed)      { Motor_Set(DIR_STOP, 0,     DIR_FWD,  speed); BL=0; BR=1; }
void Car_Right(u16 speed)     { Motor_Set(DIR_FWD,  speed, DIR_STOP, 0);     BL=1; BR=0; }
void Car_BackLeft(u16 speed)  { Motor_Set(DIR_STOP, 0,     DIR_BACK, speed); BL=0; BR=1; }
void Car_BackRight(u16 speed) { Motor_Set(DIR_BACK, speed, DIR_STOP, 0);     BL=1; BR=0; }
void Car_SpinLeft(u16 speed)  { Motor_Set(DIR_BACK, speed, DIR_FWD,  speed); BL=0; BR=1; }
void Car_SpinRight(u16 speed) { Motor_Set(DIR_FWD,  speed, DIR_BACK, speed); BL=1; BR=0; }
void Car_Stop(void)           { Motor_Set(DIR_STOP, 0,     DIR_STOP, 0);     BL=0; BR=0; }
