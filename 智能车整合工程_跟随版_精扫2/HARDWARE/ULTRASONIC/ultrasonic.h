#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H
#include "sys.h"

/*
 * 超声测距: PB5 TRIG 发脉冲, PB4 ECHO 回波 (EXTI4 下降沿中断)
 * 计时改用 TIM2 (任务书要求), 让出 TIM3 给舵机和红外.
 * TIM2 以 1MHz 自由计数, 发波时清零启动, 回波中断里直接读 CNT,
 * 不再像例程那样每 10us 进一次中断累加 status.
 * 距离 = t(us) * 340m/s / 2 = t * 0.017 cm
 */
#define US_TRIG          PBout(5)
#define US_TIMEOUT_US    25000   /* 25ms 内没回波就认为前方无障碍 (约 4m) */
#define US_OFFSET_CM     5       /* 误差补偿, 沿用例程的 -5, 实测后再调 */

void Ultrasonic_Init(void);
u16  Ultrasonic_Read(void);          /* 单次测距, 单位 cm, 返回 0 表示无回波 */
u16  Ultrasonic_ReadMedian(void);    /* 连测 3 次取中值, 抗干扰 */

#endif
