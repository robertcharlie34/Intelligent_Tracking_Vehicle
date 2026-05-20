#include "Gray_Sensor.h"

/* 8路灰度原始ADC值，索引0~7对应8个通道 */
uint16_t Gray_Value[8] = {0};

static uint16_t gray_history[8][GRAY_HISTORY_LEN] = {0};
static uint8_t gray_history_index = 0U;
static uint8_t gray_history_count = 0U;

static void Gray_Sensor_UpdateHistory(void)
{
	for (uint8_t i = 0U; i < 8U; i++) {
		gray_history[i][gray_history_index] = Gray_Value[i];
	}

	gray_history_index++;
	if (gray_history_index >= GRAY_HISTORY_LEN) gray_history_index = 0U;
	if (gray_history_count < GRAY_HISTORY_LEN) gray_history_count++;
}

static uint16_t Gray_Sensor_GetDelta(uint8_t channel)
{
	uint16_t min_value = 0xFFFFU;
	uint16_t max_value = 0U;
	uint8_t valid_count = 0U;

	if (channel >= 8U || gray_history_count < 2U) return 0U;

	for (uint8_t i = 0U; i < gray_history_count; i++) {
		uint16_t value = gray_history[channel][i];
		if (value == 9999U) continue;
		if (value < min_value) min_value = value;
		if (value > max_value) max_value = value;
		valid_count++;
	}

	if (valid_count < 2U) return 0U;
	return max_value - min_value;
}

static int8_t gray_hold_direction = 0;
static uint8_t gray_hold_ticks = 0U;

static void Gray_Sensor_UpdateHold(int8_t direction, uint8_t valid)
{
	if (valid) {
		gray_hold_direction = direction;
		gray_hold_ticks = 4U;
	} else if (gray_hold_ticks > 0U) {
		gray_hold_ticks--;
	}
}

static uint8_t Gray_Sensor_HasHold(void)
{
	return (gray_hold_ticks > 0U) ? 1U : 0U;
}

static int8_t Gray_Sensor_GetHoldDirection(void)
{
	return gray_hold_direction;
}

uint16_t Gray_Sensor_GetChannelDelta(uint8_t channel)
{
	return Gray_Sensor_GetDelta(channel);
}

/* CH4/CH5 对应索引 3/4，CH3/CH6 作为辅助 */
#define GRAY_CENTER_LEFT_CH      3U
#define GRAY_CENTER_RIGHT_CH     4U
#define GRAY_AUX_LEFT_CH         2U
#define GRAY_AUX_RIGHT_CH        5U

static uint8_t Gray_Sensor_GetSignalScore(uint8_t channel)
{
	uint16_t raw = Gray_Value[channel];
	uint16_t delta = Gray_Sensor_GetDelta(channel);

	if (raw == 9999U) return 0U;

	if (channel == GRAY_CENTER_LEFT_CH || channel == GRAY_CENTER_RIGHT_CH) {
		if (raw < GRAY_BLACK_MAX_THRESHOLD || delta >= GRAY_DYNAMIC_THRESHOLD) return 2U;
		return 0U;
	}

	if (channel == GRAY_AUX_LEFT_CH || channel == GRAY_AUX_RIGHT_CH) {
		if (raw < GRAY_BLACK_MAX_THRESHOLD || delta >= GRAY_DYNAMIC_THRESHOLD) return 1U;
		return 0U;
	}

	return 0U;
}

static float Gray_Sensor_GetChannelWeight(uint8_t channel)
{
	if (channel == GRAY_CENTER_LEFT_CH || channel == GRAY_CENTER_RIGHT_CH) return 2.0f;
	if (channel == GRAY_AUX_LEFT_CH || channel == GRAY_AUX_RIGHT_CH) return 1.0f;
	return 0.0f;
}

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

		/* 通道切换后先丢弃一次转换，降低多路复用残留影响 */
		HAL_ADC_Start(&hadc3);
		if (HAL_ADC_PollForConversion(&hadc3, 1) == HAL_OK) {
			(void)HAL_ADC_GetValue(&hadc3);
		}
		HAL_ADC_Stop(&hadc3);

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
				break;
			}
		}
		HAL_ADC_Stop(&hadc3);

		/* 有效采样保存平均值，失败则用9999标记 */
		if (valid_count > 0) Gray_Value[i] = sum / valid_count;
		else Gray_Value[i] = 9999;
	}

	Gray_Sensor_UpdateHistory();
}

uint8_t Gray_Sensor_Classify(uint16_t value)
{
	if (value == 9999U) return GRAY_CLASS_ERROR;
	if (value < GRAY_BLACK_MAX_THRESHOLD) return GRAY_CLASS_BLACK;
	if (value > GRAY_WHITE_THRESHOLD) return GRAY_CLASS_WHITE;
	return GRAY_CLASS_BACKGROUND;
}

/**
 * @brief  格子轨道巡线算法
 * @param  无
 * @retval 偏差值：小车相对轨道中心的偏移，左正右负
 *         999.0f：完全脱轨
 */
float Gray_Sensor_CalcError(void)
{
	uint8_t track_mask[8] = {0};
	uint8_t score_sum = 0U;
	float weighted_sum = 0.0f;
	float weight_total = 0.0f;
	uint8_t center_left = 0U;
	uint8_t center_right = 0U;
	uint8_t aux_left = 0U;
	uint8_t aux_right = 0U;

	for (uint8_t i = 0U; i < 8U; i++) {
		uint8_t score = Gray_Sensor_GetSignalScore(i);
		track_mask[i] = score;
		score_sum += score;
		if (score > 0U) {
			float weight = Gray_Sensor_GetChannelWeight(i);
			weighted_sum += weight * (float)i * (float)score;
			weight_total += weight * (float)score;
		}
	}

	center_left = track_mask[GRAY_CENTER_LEFT_CH];
	center_right = track_mask[GRAY_CENTER_RIGHT_CH];
	aux_left = track_mask[GRAY_AUX_LEFT_CH];
	aux_right = track_mask[GRAY_AUX_RIGHT_CH];

	/* 中心有信号时，更新保持方向 */
	if (center_left > 0U || center_right > 0U) {
		int8_t direction = 0;
		if (center_left > center_right) direction = -1;
		else if (center_right > center_left) direction = 1;
		else if (Gray_Value[GRAY_CENTER_LEFT_CH] <= Gray_Value[GRAY_CENTER_RIGHT_CH]) direction = -1;
		else direction = 1;
		Gray_Sensor_UpdateHold(direction, 1U);
	} else {
		Gray_Sensor_UpdateHold(0, 0U);
	}

	if (score_sum == 0U || weight_total <= 0.0f) {
		if (Gray_Sensor_HasHold()) {
			return 0.2f * (float)Gray_Sensor_GetHoldDirection();
		}
		return 999.0f;
	}

	/* 至少要有中心两路之一参与，边路只做辅助 */
	if (center_left == 0U && center_right == 0U) {
		if (aux_left == 0U && aux_right == 0U) {
			if (Gray_Sensor_HasHold()) {
				return 0.2f * (float)Gray_Sensor_GetHoldDirection();
			}
			return 999.0f;
		}
	}

	/* 连续性检查仍保留，但只作为辅判 */
	uint8_t best_len = 0U;
	uint8_t run_len = 0U;
	for (uint8_t i = 0U; i < 8U; i++) {
		if (track_mask[i]) {
			run_len++;
			if (run_len > best_len) best_len = run_len;
		} else {
			run_len = 0U;
		}
	}

	if (best_len < TRACK_MIN_WIDTH) {
		if (center_left == 0U && center_right == 0U) {
			if (Gray_Sensor_HasHold()) {
				return 0.2f * (float)Gray_Sensor_GetHoldDirection();
			}
			return 999.0f;
		}
	}

	/* 偏差=加权中心-阵列中心 */
	return (weighted_sum / weight_total) - 3.5f;
}

float Get_Grayscale_Error(void)
{
	/* 每次计算前先刷新ADC值 */
	Gray_Sensor_Read();
	return Gray_Sensor_CalcError();
}

uint8_t Gray_Sensor_IsStopLine(void)
{
	uint8_t black_count = 0U;
	uint8_t best_black_run = 0U;
	uint8_t black_run = 0U;

	for (uint8_t i = 0; i < 8U; i++) {
		uint8_t is_black = (Gray_Sensor_Classify(Gray_Value[i]) == GRAY_CLASS_BLACK &&
		                    Gray_Value[i] < GRAY_BLACK_THRESHOLD);
		if (is_black) {
			black_count++;
			black_run++;
			if (black_run > best_black_run) best_black_run = black_run;
		} else {
			black_run = 0U;
		}
	}

	return (black_count >= 5U && best_black_run >= 4U) ? 1U : 0U;
}

/**
 * @brief  获取轨道置信度
 * @param  无
 * @retval 0.0~1.0，在轨道上的传感器比例
 */
float Get_Track_Confidence(void)
{
	uint8_t center_left = Gray_Sensor_GetSignalScore(GRAY_CENTER_LEFT_CH);
	uint8_t center_right = Gray_Sensor_GetSignalScore(GRAY_CENTER_RIGHT_CH);
	uint8_t aux_left = Gray_Sensor_GetSignalScore(GRAY_AUX_LEFT_CH);
	uint8_t aux_right = Gray_Sensor_GetSignalScore(GRAY_AUX_RIGHT_CH);
	float confidence = 0.0f;

	if (center_left > 0U) confidence += 0.5f;
	if (center_right > 0U) confidence += 0.5f;
	if (aux_left > 0U) confidence += 0.15f;
	if (aux_right > 0U) confidence += 0.15f;

	if (confidence > 1.0f) confidence = 1.0f;
	if (center_left == 0U && center_right == 0U && aux_left == 0U && aux_right == 0U) return 0.0f;
	return confidence;
}
