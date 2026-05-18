#ifndef __BUZZER_H
#define __BUZZER_H

#include "main.h"

/* 初始化 PB8 蜂鸣器引脚为推挽输出 */
void Buzzer_Init(void);

/* 蜂鸣器开（持续发声） */
void Buzzer_On(void);

/* 蜂鸣器关 */
void Buzzer_Off(void);

/* 蜂鸣器响指定毫秒后自动关闭 */
void Buzzer_Beep(uint16_t ms);

/* 10ms 周期调用，用于处理定时蜂鸣 */
void Buzzer_Loop10ms(void);

#endif
