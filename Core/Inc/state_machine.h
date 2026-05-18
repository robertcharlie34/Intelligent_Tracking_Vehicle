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

/* 应用状态 */
#define APP_IDLE            0U
#define APP_RUNNING         1U
#define APP_FINISHED        2U

/* 初始化状态机 */
void State_Machine_Init(void);

/* 按键扫描，10ms调用一次 */
void State_Machine_ScanKeys10ms(void);

/* 状态机运行，主循环调用 */
void State_Machine_Run(void);

/* 紧急停止 */
void State_Emergency_Stop(void);

/* 调试转向，蓝牙调用 */
void Exec_Debug_Turn(float angle_offset);

/* 获取当前模式 */
uint8_t State_GetMode(void);

/* 获取应用状态 */
uint8_t State_GetAppState(void);

/* 判断是否空闲 */
uint8_t State_IsIdle(void);

/* 获取计时模式设定时间 */
uint16_t State_GetTimeSetting(void);

/* 获取已用时间 */
uint16_t State_GetElapsedTime(void);

#endif
