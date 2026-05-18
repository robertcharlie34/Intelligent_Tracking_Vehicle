#ifndef __VISION_H
#define __VISION_H

#include "main.h"

/* K230 球体追踪协议帧定义 */
#define BALL_FRAME_HEAD  0xAAU
#define BALL_FRAME_TAIL  0x55U

/* STM32→K230 命令帧定义 */
#define CMD_FRAME_HEAD   0xBBU
#define CMD_FRAME_TAIL   0xCCU

/* 追踪任务类型 */
#define TASK_GROUND_TRACK   1U    /* 地面球追踪 */
#define TASK_AIR_TRACK      2U    /* 空中球追踪 */
#define TASK_DYNAMIC_TRACK  3U    /* 动态球追踪 */

/* 追踪结果结构体 */
typedef struct {
    uint8_t detected;      /* 1=检测到球，0=未检测到 */
    int16_t center_x;      /* 球心 X 坐标（像素，左负右正） */
    int16_t center_y;      /* 球心 Y 坐标（像素，上负下正） */
    uint16_t radius;       /* 球半径（像素，用于估算距离） */
    uint32_t frame_count;  /* 累计收到的有效帧数 */
} BallInfo_t;

/* 初始化视觉接收状态机 */
void Vision_Init(void);

/* 串口每收到 1 个字节，就调用一次这个函数解析 */
void Vision_OnRxByte(uint8_t byte);

/* 10ms 周期任务，用于定时向 K230 发送当前任务命令 */
void Vision_Loop10ms(void);

/* 设置要发送给 K230 的任务类型 */
void Vision_SetTask(uint8_t task);

/* 获取当前球体追踪信息 */
BallInfo_t Vision_GetBallInfo(void);

/* 判断是否检测到球 */
uint8_t Vision_IsBallDetected(void);

/* 获取球心 X 坐标 */
int16_t Vision_GetBallX(void);

/* 获取球心 Y 坐标 */
int16_t Vision_GetBallY(void);

/* 获取球半径 */
uint16_t Vision_GetBallRadius(void);

/* 根据球半径估算距离（mm），需要根据实际摄像头参数标定 */
uint16_t Vision_EstimateDistance(void);

/* 获取视觉串口收到的总字节数 */
uint32_t Vision_GetRxByteCount(void);

/* 获取成功解析的有效帧数量 */
uint32_t Vision_GetPacketCount(void);

#endif
