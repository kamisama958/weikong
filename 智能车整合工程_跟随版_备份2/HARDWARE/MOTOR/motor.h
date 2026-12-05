#ifndef __MOTOR_H
#define __MOTOR_H
#include "sys.h"

/*
 * 电机驱动 (L293D)
 *   PB8  EN12 -> TIM4_CH3 (电机A调速)   PB12 IN1, PB13 IN2 (电机A方向)
 *   PB9  EN34 -> TIM4_CH4 (电机B调速)   PB14 IN3, PB15 IN4 (电机B方向)
 *   PB11 BL / PB10 BR 两个指示灯
 *
 * TIM4 工作在 PWM2 模式, ARR = 900, PWM 频率 = 72MHz / 900 = 80kHz
 * PWM2 模式下 CNT < CCR 时输出低电平, 所以占空比 = (ARR - CCR) / ARR
 * 注意: CCR 越小, 占空比越大, 车越快; CCR = 900 时电机停转
 */
#define MOTOR_ARR      900

/* 速度档位 (写入 CCR 的值, 越小越快) */
#define SPEED_FAST     100     /* 前进/后退, 占空比约 89% (原例程为 200) */
#define SPEED_TURN     100     /* 转弯时外侧轮 */
#define SPEED_STOP     900     /* 停止 */

/* 方向引脚 (沿用例程的命名: Right1/2 接 IN1/IN2, Left1/2 接 IN3/IN4) */
#define Right1   PBout(12)
#define Right2   PBout(13)
#define Left1    PBout(14)
#define Left2    PBout(15)
#define BL       PBout(11)
#define BR       PBout(10)

/* 调速寄存器: 例程中 Pwm_Left 写 CCR3(EN12), Pwm_Right 写 CCR4(EN34) */
#define Pwm_Left    TIM4->CCR3
#define Pwm_Right   TIM4->CCR4

/* 单个电机的转向 */
#define DIR_STOP   0
#define DIR_FWD    1
#define DIR_BACK   2

void Motor_Init(void);
void Motor_Set(u8 dirA, u16 ccrA, u8 dirB, u16 ccrB);

/* 整车动作. 2026-12-05 实测原写法左右反了 (舵机朝右时车往左转), 已交换 A/B:
 * 电机 A 在车的右侧, 电机 B 在左侧 */
void Car_Forward(u16 speed);
void Car_Back(u16 speed);
void Car_Left(u16 speed);        /* 左转: A(右轮) 前进, B(左轮) 停 */
void Car_Right(u16 speed);       /* 右转: A 停, B 前进 */
void Car_BackLeft(u16 speed);    /* 左退: A 后退, B 停 */
void Car_BackRight(u16 speed);   /* 右退: A 停, B 后退 */
void Car_SpinLeft(u16 speed);    /* 原地左旋: A 前进, B 后退, 用于掉头 */
void Car_SpinRight(u16 speed);   /* 原地右旋: A 后退, B 前进 */
void Car_Stop(void);

#endif
