#include "vision.h"
#include "usart.h"

/* K230接在USART3上 */
extern UART_HandleTypeDef huart3;

/* 串口接收状态机 */
static uint8_t rx_state;
static uint8_t rx_buf[8];
static uint8_t rx_index;
static uint8_t rx_checksum;

/* 最新一帧球体信息，volatile因为中断中更新 */
static volatile uint8_t  ball_detected;
static volatile int16_t  ball_center_x;
static volatile int16_t  ball_center_y;
static volatile uint16_t ball_radius;

/* 统计计数 */
static volatile uint32_t rx_byte_count;
static volatile uint32_t packet_count;

/* 当前发送给K230的任务类型 */
static uint8_t current_task = TASK_GROUND_TRACK;

/* 发送分频计数器，每5个10ms周期发送一次，约50ms */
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

/**
 * @brief  串口接收解析函数，每收到1字节调用一次
 * @param  byte: 收到的字节
 * @retval 无
 * @note   协议格式：AA [detected] [x_h] [x_l] [y_h] [y_l] [r_h] [r_l] [checksum] 55
 */
void Vision_OnRxByte(uint8_t byte)
{
	rx_byte_count++;
	
	switch (rx_state) {
	case 0:
		/* 等待帧头0xAA */
		if (byte == BALL_FRAME_HEAD) {
			rx_state = 1;
			rx_index = 0;
			rx_checksum = 0;
		}
		break;
	
	case 1:
		/* 接收7个数据字节 */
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
			rx_state = 0;  /* 校验失败，重新等待帧头 */
		}
		break;
	
	case 3:
		/* 等待帧尾0x55 */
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

/**
 * @brief  向K230发送命令帧
 * @param  task: 任务类型
 * @retval 无
 * @note   协议格式：BB [task] [param1] [param2] [checksum] CC
 */
static void Vision_SendCommand(uint8_t task)
{
	uint8_t buf[6];
	buf[0] = CMD_FRAME_HEAD;
	buf[1] = task;
	buf[2] = 0;                 /* param1保留 */
	buf[3] = 0;                 /* param2保留 */
	buf[4] = task ^ 0 ^ 0;     /* 校验=XOR */
	buf[5] = CMD_FRAME_TAIL;
	
	HAL_UART_Transmit(&huart3, buf, 6, 10);
}

void Vision_Loop10ms(void)
{
	/* 每50ms发送一次任务命令 */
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

/**
 * @brief  根据球半径估算距离
 * @param  无
 * @retval 距离mm，9999表示无效
 * @note   原理：distance = K / radius，K需要实车标定
 *         乒乓球直径约40mm，QVGA下K约8000
 */
uint16_t Vision_EstimateDistance(void)
{
	if (ball_radius == 0) return 9999;
	
	/* distance_mm = K / radius_pixels */
	uint16_t dist = 8000 / ball_radius;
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
