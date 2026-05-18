#ifndef __BUZZER_H
#define __BUZZER_H

#include "main.h"

/* 初始化蜂鸣器引脚PB8 */
void Buzzer_Init(void);

/* 蜂鸣器开启 */
void Buzzer_On(void);

/* 蜂鸣器关闭 */
void Buzzer_Off(void);

/* 蜂鸣器响指定毫秒后自动关闭 */
void Buzzer_Beep(uint16_t ms);

/* 蜂鸣器定时处理，需要在主循环每10ms调用一次 */
void Buzzer_Loop10ms(void);

#endif
