#ifndef __SERVO_H
#define __SERVO_H
#include "sys.h"

/*
 * 舵机: PB0 -> TIM3_CH3, PWM1 模式
 * 例程用 PSC=7199 (0.1ms 一格), 角度只能 9 度一步.
 * 这里改为 PSC=71 (1us 一格), ARR=19999, 周期仍为 20ms, 角度可以 1 度一步.
 * 1us 的计数节拍也正好是红外遥控接收 (TIM3_CH4 输入捕获) 需要的, 后期可共用 TIM3.
 */
#define SERVO_MIN_US    500     /* 0 度对应脉宽 0.5ms */
#define SERVO_MAX_US    2500    /* 180 度对应脉宽 2.5ms */

/* 扫描用的三个方位. 哪个是左哪个是右要上车看一下, 反了就交换 */
#define SERVO_CENTER    90
#define SERVO_LEFT      150
#define SERVO_RIGHT     30

#define SG_PWM_VAL      TIM3->CCR3

void Servo_Init(void);
void Servo_SetAngle(u8 deg);

#endif
