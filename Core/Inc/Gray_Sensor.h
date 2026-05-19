#ifndef __GRAY_SENSOR_H
#define __GRAY_SENSOR_H

#include "main.h"

/* 黑格阈值，ADC低于此值认为是黑格 */
#define GRAY_BLACK_THRESHOLD        1100U

/* 低于此值仍按黑格候选处理 */
#define GRAY_BLACK_MAX_THRESHOLD    1200U

/* 白格阈值，ADC高于此值认为是白格 */
#define GRAY_WHITE_THRESHOLD        1900U

/* 8路灰度传感器原始ADC值 */
extern uint16_t Gray_Value[8];

/* 初始化灰度传感器ADC */
void Gray_Sensor_Init(void);

/* 读取8路灰度原始值到Gray_Value数组 */
void Gray_Sensor_Read(void);

/* 获取巡线误差，正常返回偏差值，888表示停止线，999表示脱轨 */
float Get_Grayscale_Error(void);

/* 用当前灰度数据计算巡线误差，不重新采样 */
float Gray_Sensor_CalcError(void);

/* 获取轨道置信度，返回在轨道上的传感器比例0.0~1.0 */
float Get_Track_Confidence(void);

#endif
