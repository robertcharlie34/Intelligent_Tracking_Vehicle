#ifndef __GRAY_SENSOR_H
#define __GRAY_SENSOR_H

#include "main.h"

/* 8 路灰度传感器的原始 ADC 值 */
extern uint16_t Gray_Value[8];

/* 初始化灰度传感器使用的 ADC3 校准 */
void Gray_Sensor_Init(void);

/* 读取 8 路灰度原始值，结果保存到 Gray_Value 数组 */
void Gray_Sensor_Read(void);

/*
 * 获取巡线误差：
 *   正常值：小车相对轨道中心的偏移（左正右负）
 *   888.0f：检测到停止线
 *   999.0f：完全脱轨
 */
float Get_Grayscale_Error(void);

/* 获取轨道置信度：在轨道上的传感器比例（0.0~1.0） */
float Get_Track_Confidence(void);

#endif
