#ifndef __PWM_H
#define __PWM_H


//通过改变TIM3->CCR2的值来改变占空比
#define SG_PWM_VAL TIM3->CCR3 

void SG_Init(u16 arr,u16 psc);

#endif























