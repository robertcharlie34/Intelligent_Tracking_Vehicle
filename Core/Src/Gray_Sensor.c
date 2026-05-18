#include "Gray_Sensor.h"

/* 8 路灰度原始 ADC 数值，索引 0~7 对应外部多路选择器的 8 个通道 */
uint16_t Gray_Value[8] = {0};

/* 灰度传感器实际接在 ADC3 上，8 路通道通过 PC5/PC6/PC7 外部选择 */
extern ADC_HandleTypeDef hadc3;

/* 阈值定义：区分黑格、白格、木板 */
#define BLACK_THRESHOLD   500U    /* ADC < 500 认为是黑格 */
#define WHITE_THRESHOLD   1200U   /* ADC > 1200 认为是木板，500~1200 是白格 */

/* 停止线检测：连续多少个传感器同时压黑才算停止线 */
#define STOP_LINE_COUNT   4U

void Gray_Sensor_Init(void)
{
    /* 启动 ADC3 校准，提高后续灰度采样稳定性 */
    HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
}

void Gray_Sensor_Read(void)
{
    uint8_t i, j;
    uint32_t sum;
    uint8_t valid_count;

    /* 依次读取外部多路选择器的 8 个灰度通道 */
    for (i = 0; i < 8; i++)
    {
        /* PC5/PC6/PC7 组成三位地址，选择当前要读取的灰度通道 */
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, (i & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, (i & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, (i & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        /* 通道切换后等待一小段时间，让模拟电压稳定 */
        for (volatile int delay = 0; delay < 50; delay++);

        /* 每一路采样 3 次后求平均，兼顾速度和稳定性 */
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

        if (valid_count > 0) Gray_Value[i] = sum / valid_count;
        else Gray_Value[i] = 9999;
    }
}

/*
 * 格子轨道巡线算法：
 * 轨道是 1cm×1cm 黑白格子纸条，宽约 3-4cm
 * 木板底色 ADC > 1200，白格 ADC 500~1200，黑格 ADC < 500
 * 巡线目标：检测轨道边缘，保持小车在轨道中央
 *
 * 返回值：
 *   正常偏差值：小车相对轨道中心的偏移（左正右负）
 *   888.0f：检测到停止线（横向黑线）
 *   999.0f：完全脱轨（所有传感器都在木板上）
 */
float Get_Grayscale_Error(void)
{
    /* 每次计算误差前先刷新 8 路灰度 ADC 数值 */
    Gray_Sensor_Read();

    /* 统计在轨道上的传感器数量（黑格或白格） */
    int on_track_count = 0;

    /* 记录最左侧和最右侧"在轨道上"的传感器索引 */
    int leftmost_on = -1;
    int rightmost_on = -1;

    /* 统计压到黑格的传感器数量，用于检测停止线 */
    int black_count = 0;

    /* 遍历全部 8 路传感器 */
    for (int i = 0; i < 8; i++)
    {
        uint16_t raw = Gray_Value[i];

        /* 跳过读取失败的通道 */
        if (raw == 9999) continue;

        if (raw < WHITE_THRESHOLD) {
            /* ADC < 1200 说明在轨道上（黑格或白格） */
            on_track_count++;
            if (leftmost_on < 0) leftmost_on = i;
            rightmost_on = i;

            /* ADC < 500 说明压到黑格 */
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
        /* 检查黑格是否集中在中间（防止转弯时误判） */
        int black_center = 0;
        for (int i = 2; i <= 5; i++) {
            if (Gray_Value[i] < BLACK_THRESHOLD) black_center++;
        }
        /* 中间 4 路至少 3 路压黑才算停止线 */
        if (black_center >= 3) {
            return 888.0f;
        }
    }

    /* 计算轨道中心位置 */
    float track_center = (float)(leftmost_on + rightmost_on) / 2.0f;

    /* 传感器阵列中心是 3.5（0~7 的中点） */
    float sensor_center = 3.5f;

    /* 偏差 = 轨道中心 - 传感器中心，左正右负 */
    float error = track_center - sensor_center;

    return error;
}

/*
 * 获取轨道置信度：在轨道上的传感器比例
 * 返回 0.0~1.0，用于判断巡线可靠性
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
