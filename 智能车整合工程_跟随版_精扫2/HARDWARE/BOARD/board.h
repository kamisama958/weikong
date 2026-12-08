#ifndef __BOARD_H
#define __BOARD_H
#include "sys.h"

/* 小车板上的按键和蜂鸣器 */
#define KEY        PAin(8)      /* PA8 按键, 内部上拉, 按下为 0 (需实测确认) */
#define BEEP       PAout(11)    /* PA11 蜂鸣器, 高电平响 (需实测确认) */
#define BEEP_ON    1
#define BEEP_OFF   0

void Board_Init(void);
void Beep(u16 ms);
void Delay_Long(u16 ms);        /* delay_ms 最多约 1864ms, 长延时用这个 */

#endif
