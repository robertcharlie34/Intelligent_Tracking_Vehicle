#ifndef __STATE_MACHINE_H
#define __STATE_MACHINE_H

#include "main.h"

/* 模式定义 */
#define MODE_BASIC_LINE     1U    /* 基本巡线 */
#define MODE_TIMED_LINE     2U    /* 计时巡线 */
#define MODE_GROUND_BALL    3U    /* 地面追球 */
#define MODE_AIR_BALL       4U    /* 空中追球 */
#define MODE_DYNAMIC_BALL   5U    /* 动态追球 */
#define MODE_DEBUG          6U    /* 传感器调试 */
#define MODE_MAX            6U

/* 应用状态（用于 OLED 显示） */
#define APP_IDLE            0U
#define APP_RUNNING         1U
#define APP_FINISHED        2U

void State_Machine_Init(void);
void State_Machine_ScanKeys10ms(void);
void State_Machine_Run(void);
void State_Emergency_Stop(void);
void Exec_Debug_Turn(float angle_offset);

uint8_t State_GetMode(void);
uint8_t State_GetAppState(void);
uint8_t State_IsIdle(void);
uint16_t State_GetTimeSetting(void);
uint16_t State_GetElapsedTime(void);

#endif
