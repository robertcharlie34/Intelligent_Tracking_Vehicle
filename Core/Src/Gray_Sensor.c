#include "Gray_Sensor.h"

/* 8路灰度原始ADC值，索引0~7对应8个通道 */
uint16_t Gray_Value[8] = {0};

/* 灰度传感器接在ADC3上 */
extern ADC_HandleTypeDef hadc3;

/* 停止线检测：连续多少个传感器同时压黑才算停止线 */
#define STOP_LINE_COUNT        4U

/* 至少连续几路检测到黑/白轨道才认为不是木板噪声 */
#define TRACK_MIN_WIDTH        2U

void Gray_Sensor_Init(void)
{
	/* 启动ADC3校准 */
	HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
}

void Gray_Sensor_Read(void)
{
	uint8_t i, j;
	uint32_t sum;
	uint8_t valid_count;
	
	/* 依次读取8个灰度通道 */
	for (i = 0; i < 8; i++)
	{
		/* PC5/PC6/PC7组成三位地址，选择当前通道 */
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, (i & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, (i & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, (i & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		
		/* 通道切换后等待电压稳定 */
		for (volatile int delay = 0; delay < 50; delay++);
		
		/* 每路采样3次求平均 */
		sum = 0;
		valid_count = 0;
		for (j = 0; j < 3; j++)
		{
			HAL_ADC_Start(&hadc3);
			if (HAL_ADC_PollForConversion(&hadc3, 1) == HAL_OK)
			{
				sum += HAL_ADC_GetValue(&hadc3);
				valid_count++;
			}
			else
			{
				HAL_ADC_Stop(&hadc3);
				break;
			}
		}
		
		/* 有效采样保存平均值，失败则用9999标记 */
		if (valid_count > 0) Gray_Value[i] = sum / valid_count;
		else Gray_Value[i] = 9999;
	}
}

/**
 * @brief  格子轨道巡线算法
 * @param  无
 * @retval 偏差值：小车相对轨道中心的偏移，左正右负
 *         888.0f：检测到停止线
 *         999.0f：完全脱轨
 */
float Gray_Sensor_CalcError(void)
{
	/* 记录最左和最右"在轨道上"的传感器索引 */
	int leftmost_on = -1;
	int rightmost_on = -1;
	/* 压到黑格的数量，用于检测停止线 */
	int black_count = 0;
	int run_start = -1;
	int run_len = 0;
	int best_start = -1;
	int best_len = 0;
	uint8_t track_mask[8] = {0};

	/* 遍历全部8路传感器 */
	for (int i = 0; i < 8; i++)
	{
		uint16_t raw = Gray_Value[i];
		/* 跳过读取失败的通道 */
		if (raw == 9999) continue;

		uint8_t is_black = (raw < GRAY_BLACK_MAX_THRESHOLD);
		uint8_t is_white = (raw > GRAY_WHITE_THRESHOLD);
		if (is_black || is_white) {
			track_mask[i] = 1U;
			if (is_black && raw < GRAY_BLACK_THRESHOLD) {
				black_count++;
			}
		}
	}

	for (int i = 0; i < 8; i++) {
		if (track_mask[i]) {
			if (run_len == 0) run_start = i;
			run_len++;
			if (run_len > best_len) {
				best_start = run_start;
				best_len = run_len;
			}
		} else {
			run_len = 0;
		}
	}

	/* 完全脱轨：没有连续轨道簇 */
	if (best_len < TRACK_MIN_WIDTH) {
		return 999.0f;
	}

	leftmost_on = best_start;
	rightmost_on = best_start + best_len - 1;

	/* 停止线检测：中间区域至少连续3路压黑，且总黑格数量足够 */
	if (black_count >= STOP_LINE_COUNT) {
		int black_run = 0;
		int max_black_run = 0;
		for (int i = 2; i <= 5; i++) {
			if (Gray_Value[i] < GRAY_BLACK_THRESHOLD) {
				black_run++;
				if (black_run > max_black_run) max_black_run = black_run;
			} else {
				black_run = 0;
			}
		}
		if (max_black_run >= 3) {
			return 888.0f;
		}
	}

	/* 计算轨道中心位置 */
	float track_center = (float)(leftmost_on + rightmost_on) / 2.0f;
	/* 传感器阵列中心是3.5 */
	float sensor_center = 3.5f;
	/* 偏差=轨道中心-传感器中心 */
	float error = track_center - sensor_center;

	return error;
}

float Get_Grayscale_Error(void)
{
	/* 每次计算前先刷新ADC值 */
	Gray_Sensor_Read();
	return Gray_Sensor_CalcError();
}

/**
 * @brief  获取轨道置信度
 * @param  无
 * @retval 0.0~1.0，在轨道上的传感器比例
 */
float Get_Track_Confidence(void)
{
	int run_len = 0;
	int best_len = 0;

	for (int i = 0; i < 8; i++) {
		uint16_t raw = Gray_Value[i];
		uint8_t is_track = 0U;
		if (raw != 9999 && (raw < GRAY_BLACK_MAX_THRESHOLD || raw > GRAY_WHITE_THRESHOLD)) {
			is_track = 1U;
		}

		if (is_track) {
			run_len++;
			if (run_len > best_len) best_len = run_len;
		} else {
			run_len = 0;
		}
	}

	if (best_len < TRACK_MIN_WIDTH) return 0.0f;
	return (float)best_len / 8.0f;
}
