#include "config.h"

void Board_Init(void)
{
	/* 关闭 JTAG, 保留 SWD 下载. 不关的话 PB3/PB4 被 JTAG 占用, 超声 ECHO(PB4) 收不到 */
	JTAG_Set(SWD_ENABLE);

	RCC->APB2ENR |= 1<<2;        /* PORTA 时钟使能 */
	GPIOA->CRH &= 0XFFFF0FF0;
	GPIOA->CRH |= 0X00003008;    /* PA8 上/下拉输入, PA11 推挽输出 */
	GPIOA->ODR |= 1<<8;          /* PA8 上拉 */
	BEEP = BEEP_OFF;
}

void Beep(u16 ms)
{
	BEEP = BEEP_ON;
	Delay_Long(ms);
	BEEP = BEEP_OFF;
}

void Delay_Long(u16 ms)
{
	while(ms > 1000) { delay_ms(1000); ms -= 1000; }
	if(ms) delay_ms(ms);
}
