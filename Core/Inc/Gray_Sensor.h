#ifndef __GRAY_SENSOR_H
#define __GRAY_SENSOR_H

#include "main.h"

/* 黑格阈值，ADC低于此值认为是黑格 */
#define GRAY_BLACK_THRESHOLD        1100U

/* 低于此值仍按黑格候选处理 */
#define GRAY_BLACK_MAX_THRESHOLD    1200U

/* 白格阈值，ADC高于此值认为是白格 */
#define GRAY_WHITE_THRESHOLD        1900U

/* 动态识别窗口：最近若干次采样的最大最小差超过阈值，认为扫到黑白赛道 */
#define GRAY_HISTORY_LEN            6U
#define GRAY_DYNAMIC_THRESHOLD      400U

#define GRAY_CLASS_BACKGROUND       0U
#define GRAY_CLASS_BLACK            1U
#define GRAY_CLASS_WHITE            2U
#define GRAY_CLASS_ERROR            3U

/* 8路灰度传感器原始ADC值 */
extern uint16_t Gray_Value[8];

/* 初始化灰度传感器ADC */
void Gray_Sensor_Init(void);

/* 读取8路灰度原始值到Gray_Value数组 */
void Gray_Sensor_Read(void);

/* 获取某一路最近窗口的波动幅度 */
uint16_t Gray_Sensor_GetChannelDelta(uint8_t channel);

/* 对单路灰度值进行黑/白/背景分类 */
uint8_t Gray_Sensor_Classify(uint16_t value);

/* 获取巡线误差，正常返回偏差值，999表示脱轨 */
float Get_Grayscale_Error(void);

/* 用当前灰度数据计算巡线误差，不重新采样 */
float Gray_Sensor_CalcError(void);

/* 判断当前灰度快照是否为末端黑色停车线 */
uint8_t Gray_Sensor_IsStopLine(void);

/* 获取轨道置信度，返回在轨道上的传感器比例0.0~1.0 */
float Get_Track_Confidence(void);

#endif
