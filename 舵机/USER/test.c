/************************************************************
**	  PWM输出 实验
**  接线  ： 从PB0输出PWM信号。	
*************************************************************/

#include "CONFIG.H"	 	 

int main(void)
{		
 	
 	Stm32_Clock_Init(9);   //系统时钟设置
	delay_init(72);	       //延时初始化
	uart_init(72,9600);    //串口初始化 
	SG_Init(200,7199);      //分频。PWM频率=72000000/7200=10Khz，周期0.1ms
 	while(1)
	{
 		delay_ms(600);	 
    SG_PWM_VAL = 5; //0
		delay_ms(600);	
		SG_PWM_VAL = 10; //45
		delay_ms(600);
		SG_PWM_VAL = 15; //90
		delay_ms(600);
		SG_PWM_VAL = 20;//135
		delay_ms(600);
		SG_PWM_VAL = 25;//180
		
		delay_ms(600);
		SG_PWM_VAL = 25; //0
		delay_ms(600);	
		SG_PWM_VAL = 20; //45
		delay_ms(600);
		SG_PWM_VAL = 15; //90
		delay_ms(600);
		SG_PWM_VAL = 10;//135
		delay_ms(600);
		SG_PWM_VAL = 5;//180
		delay_ms(600);

	}	 
}

























