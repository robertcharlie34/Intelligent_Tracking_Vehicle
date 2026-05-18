#include "vision.h"
#include "usart.h"

/* K230 接在 USART3 上 */
extern UART_HandleTypeDef huart3;

/* 串口接收状态机 */
static uint8_t rx_state;
static uint8_t rx_buf[8];
static uint8_t rx_index;
static uint8_t rx_checksum;

/* 最新一帧球体信息（volatile 因为在中断回调中更新） */
static volatile uint8_t  ball_detected;
static volatile int16_t  ball_center_x;
static volatile int16_t  ball_center_y;
static volatile uint16_t ball_radius;

/* 统计计数 */
static volatile uint32_t rx_byte_count;
static volatile uint32_t packet_count;

/* 当前要发送给 K230 的任务类型 */
static uint8_t current_task = TASK_GROUND_TRACK;

/* 发送分频计数器，每 5 个 10ms 周期发送一次，约 50ms */
static uint8_t send_tick;

void Vision_Init(void)
{
    rx_state = 0;
    rx_index = 0;
    rx_checksum = 0;

    ball_detected = 0;
    ball_center_x = 0;
    ball_center_y = 0;
    ball_radius = 0;

    rx_byte_count = 0;
    packet_count = 0;

    current_task = TASK_GROUND_TRACK;
    send_tick = 0;
}

void Vision_OnRxByte(uint8_t byte)
{
    rx_byte_count++;

    switch (rx_state) {
    case 0:
        /* 等待帧头 0xAA */
        if (byte == BALL_FRAME_HEAD) {
            rx_state = 1;
            rx_index = 0;
            rx_checksum = 0;
        }
        break;

    case 1:
        /* 接收 7 个数据字节：detected, x_h, x_l, y_h, y_l, radius_h, radius_l */
        rx_buf[rx_index++] = byte;
        rx_checksum ^= byte;
        if (rx_index >= 7) {
            rx_state = 2;
        }
        break;

    case 2:
        /* 校验字节 */
        if (byte == rx_checksum) {
            rx_state = 3;
        } else {
            /* 校验失败，重新等待帧头 */
            rx_state = 0;
        }
        break;

    case 3:
        /* 等待帧尾 0x55 */
        if (byte == BALL_FRAME_TAIL) {
            /* 解析完整帧 */
            ball_detected = rx_buf[0];
            ball_center_x = (int16_t)((rx_buf[1] << 8) | rx_buf[2]);
            ball_center_y = (int16_t)((rx_buf[3] << 8) | rx_buf[4]);
            ball_radius   = (uint16_t)((rx_buf[5] << 8) | rx_buf[6]);
            packet_count++;
        }
        rx_state = 0;
        break;

    default:
        rx_state = 0;
        break;
    }
}

static void Vision_SendCommand(uint8_t task)
{
    uint8_t buf[6];
    buf[0] = CMD_FRAME_HEAD;
    buf[1] = task;
    buf[2] = 0;  /* param1 reserved */
    buf[3] = 0;  /* param2 reserved */
    buf[4] = task ^ 0 ^ 0;  /* checksum = XOR of task, param1, param2 */
    buf[5] = CMD_FRAME_TAIL;

    HAL_UART_Transmit(&huart3, buf, 6, 10);
}

void Vision_Loop10ms(void)
{
    if (++send_tick >= 5) {
        send_tick = 0;
        Vision_SendCommand(current_task);
    }
}

void Vision_SetTask(uint8_t task)
{
    current_task = task;
    /* 立即发送一次新任务 */
    Vision_SendCommand(current_task);
}

BallInfo_t Vision_GetBallInfo(void)
{
    BallInfo_t info;
    info.detected    = ball_detected;
    info.center_x    = ball_center_x;
    info.center_y    = ball_center_y;
    info.radius      = ball_radius;
    info.frame_count = packet_count;
    return info;
}

uint8_t Vision_IsBallDetected(void)
{
    return ball_detected;
}

int16_t Vision_GetBallX(void)
{
    return ball_center_x;
}

int16_t Vision_GetBallY(void)
{
    return ball_center_y;
}

uint16_t Vision_GetBallRadius(void)
{
    return ball_radius;
}

/*
 * 根据球半径估算距离（mm）
 * 使用相似三角形原理：distance = K / radius
 * K 需要根据实际摄像头参数和球的大小标定
 * 乒乓球直径约 40mm，K ≈ 40 * focal_length_pixels
 * 这里假设 QVGA(320x240)、焦距约 200 像素时，K ≈ 8000
 */
uint16_t Vision_EstimateDistance(void)
{
    if (ball_radius == 0) return 9999;

    /* distance_mm = K / radius_pixels */
    uint16_t dist = 8000 / ball_radius;

    /* 限制范围 0~2000mm */
    if (dist > 2000) dist = 2000;
    return dist;
}

uint32_t Vision_GetRxByteCount(void)
{
    return rx_byte_count;
}

uint32_t Vision_GetPacketCount(void)
{
    return packet_count;
}
