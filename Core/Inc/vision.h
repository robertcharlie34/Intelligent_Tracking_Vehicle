#ifndef __VISION_H
#define __VISION_H

#include "main.h"

/* K230球体追踪协议帧头帧尾 */
#define BALL_FRAME_HEAD  0xAAU
#define BALL_FRAME_TAIL  0x55U

/* STM32发给K230的命令帧头帧尾 */
#define CMD_FRAME_HEAD   0xBBU
#define CMD_FRAME_TAIL   0xCCU

/* 追踪任务类型 */
#define TASK_GROUND_TRACK   1U    /* 地面球追踪 */
#define TASK_AIR_TRACK      2U    /* 空中球追踪 */
#define TASK_DYNAMIC_TRACK  3U    /* 动态球追踪 */

/* 球体追踪信息结构体 */
typedef struct {
    uint8_t detected;      /* 1=检测到球，0=未检测到 */
    int16_t center_x;      /* 球心X坐标，左负右正 */
    int16_t center_y;      /* 球心Y坐标，上负下正 */
    uint16_t radius;       /* 球半径，用于估算距离 */
    uint32_t frame_count;  /* 累计有效帧数 */
} BallInfo_t;

/* 初始化视觉模块 */
void Vision_Init(void);

/* 串口收到1字节调用一次，解析视觉帧 */
void Vision_OnRxByte(uint8_t byte);

/* 10ms周期调用，定时向K230发送任务命令 */
void Vision_Loop10ms(void);

/* 设置发送给K230的任务类型 */
void Vision_SetTask(uint8_t task);

/* 获取球体追踪信息 */
BallInfo_t Vision_GetBallInfo(void);

/* 判断是否检测到球 */
uint8_t Vision_IsBallDetected(void);

/* 获取球心X坐标 */
int16_t Vision_GetBallX(void);

/* 获取球心Y坐标 */
int16_t Vision_GetBallY(void);

/* 获取球半径 */
uint16_t Vision_GetBallRadius(void);

/* 根据球半径估算距离mm，需要实车标定 */
uint16_t Vision_EstimateDistance(void);

/* 获取串口收到的总字节数 */
uint32_t Vision_GetRxByteCount(void);

/* 获取成功解析的有效帧数 */
uint32_t Vision_GetPacketCount(void);

#endif
