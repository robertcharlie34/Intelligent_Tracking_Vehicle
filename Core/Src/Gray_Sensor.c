#include "Gray_Sensor.h"

/* 8路灰度原始ADC值，索引0~7对应8个通道 */
uint16_t Gray_Value[8] = {0};

/* 灰度传感器接在ADC3上 */
extern ADC_HandleTypeDef hadc3;

/* 黑格阈值，ADC低于此值认为是黑格 */
#define BLACK_THRESHOLD   500U

/* 白格阈值，ADC高于此值认为是木板 */
#define WHITE_THRESHOLD   1200U

/* 停止线检测：连续多少个传感器同时压黑才算停止线 */
#define STOP_LINE_COUNT   4U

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
float Get_Grayscale_Error(void)
{
	/* 每次计算前先刷新ADC值 */
	Gray_Sensor_Read();
	
	/* 统计在轨道上的传感器数量 */
	int on_track_count = 0;
	/* 记录最左和最右"在轨道上"的传感器索引 */
	int leftmost_on = -1;
	int rightmost_on = -1;
	/* 压到黑格的数量，用于检测停止线 */
	int black_count = 0;
	
	/* 遍历全部8路传感器 */
	for (int i = 0; i < 8; i++)
	{
		uint16_t raw = Gray_Value[i];
		/* 跳过读取失败的通道 */
		if (raw == 9999) continue;
		
		if (raw < WHITE_THRESHOLD) {
			/* ADC<1200说明在轨道上 */
			on_track_count++;
			if (leftmost_on < 0) leftmost_on = i;
			rightmost_on = i;
			/* ADC<500说明压到黑格 */
			if (raw < BLACK_THRESHOLD) {
				black_count++;
			}
		}
	}
	
	/* 完全脱轨：没有传感器在轨道上 */
	if (on_track_count == 0) {
		return 999.0f;
	}
	
	/* 停止线检测：多个传感器同时压黑，且集中在中间区域 */
	if (black_count >= STOP_LINE_COUNT) {
		int black_center = 0;
		for (int i = 2; i <= 5; i++) {
			if (Gray_Value[i] < BLACK_THRESHOLD) black_center++;
		}
		/* 中间4路至少3路压黑才算停止线 */
		if (black_center >= 3) {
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

/**
 * @brief  获取轨道置信度
 * @param  无
 * @retval 0.0~1.0，在轨道上的传感器比例
 */
float Get_Track_Confidence(void)
{
	int on_track = 0;
	for (int i = 0; i < 8; i++) {
		if (Gray_Value[i] < WHITE_THRESHOLD && Gray_Value[i] != 9999) {
			on_track++;
		}
	}
	return (float)on_track / 8.0f;
}
