/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 智能追踪小车主程序（2026赛题）
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "encoder.h"
#include "bluetooth.h"
#include "MPU6050.h"
#include "Gray_Sensor.h"
#include "state_machine.h"
#include "vision.h"
#include "OLED.h"
#include "buzzer.h"
#include "pid_speed.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* 全局变量：当前航向角 */
float current_yaw = 0.0f;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static void App_ModuleInit(void);
static void App_UpdateYaw10ms(uint32_t dt_ms, int16_t *gz_now);
static void App_UpdateIdleGyroOffset(int16_t gz_now);
static void App_DebugOutput10ms(void);
static void App_UpdateDebugGray10ms(void);
static void App_DebugBluetoothOutput(void);
static void App_OledRefresh(void);
static char App_ClassifyGrayValue(uint16_t value);
static void App_FormatGrayClasses(char *out, uint8_t out_size);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static float debug_gray_error = 999.0f;
static float debug_gray_confidence = 0.0f;
static uint16_t debug_gray_center_delta = 0U;
static uint16_t debug_gray_center_pair_delta = 0U;

static char App_ClassifyGrayValue(uint16_t value)
{
    uint8_t gray_class = Gray_Sensor_Classify(value);
    if (gray_class == GRAY_CLASS_ERROR) return 'E';
    if (gray_class == GRAY_CLASS_BLACK) return 'B';
    if (gray_class == GRAY_CLASS_WHITE) return 'W';
    return 'O';
}

static void App_FormatGrayClasses(char *out, uint8_t out_size)
{
    if (out_size < 9U) return;

    for (uint8_t i = 0; i < 8U; i++) {
        out[i] = App_ClassifyGrayValue(Gray_Value[i]);
    }
    out[8] = '\0';
}

static void App_ModuleInit(void)
{
    Motor_Init();
    Encoder_Init();
    Bluetooth_Init();
    Vision_Init();
    Gray_Sensor_Init();
    MPU6050_Init();
    OLED_Init();
    Buzzer_Init();
    State_Machine_Init();
    MPU6050_Calibration();
}

static void App_UpdateYaw10ms(uint32_t dt_ms, int16_t *gz_now)
{
    int16_t ax, ay, az, gx, gy, gz;
    MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz);
    *gz_now = gz;

    float real_gz = (float)gz - gz_offset;
    if (fabs(real_gz) < 2.0f) real_gz = 0.0f;

    float dt = (float)dt_ms / 1000.0f;
    float gyro_scale = 1.0f;
    current_yaw += (real_gz / 16.4f) * dt * gyro_scale;

    while (current_yaw > 180.0f)  current_yaw -= 360.0f;
    while (current_yaw < -180.0f) current_yaw += 360.0f;
}

static void App_UpdateIdleGyroOffset(int16_t gz_now)
{
    static int idle_count = 0;
    static float sum_gz = 0.0f;

    if (State_IsIdle()) {
        if (idle_count < 200) {
            sum_gz += (float)gz_now;
            idle_count++;
        } else {
            gz_offset = sum_gz / 200.0f;
            sum_gz = 0.0f;
            idle_count = 0;
        }
    } else {
        idle_count = 0;
        sum_gz = 0.0f;
    }
}

static void App_DebugOutput10ms(void)
{
    static uint8_t debug_cnt = 0;

    if (State_GetMode() == MODE_DEBUG) {
        debug_cnt = 0;
        return;
    }

    if (++debug_cnt >= 50) {
        debug_cnt = 0;
        Bluetooth_SendTelemetry(State_GetAppState(), current_yaw, 0.0f);
    }
}

static void App_UpdateDebugGray10ms(void)
{
    if (State_GetMode() != MODE_DEBUG) return;

    Gray_Sensor_Read();
    debug_gray_error = Gray_Sensor_CalcError();
    debug_gray_confidence = Get_Track_Confidence();
    debug_gray_center_delta = Gray_Sensor_GetChannelDelta(3U);
    debug_gray_center_pair_delta = Gray_Sensor_GetChannelDelta(4U);
}

static void App_DebugBluetoothOutput(void)
{
    static uint8_t debug_bt_cnt = 0;

    if (State_GetMode() != MODE_DEBUG || State_GetAppState() != APP_RUNNING) {
        debug_bt_cnt = 0;
        return;
    }

    if (++debug_bt_cnt < 20U) return;
    debug_bt_cnt = 0;

    Bluetooth_SendDebugData(Gray_Value,
                            (int)(debug_gray_error * 10.0f),
                            (int)(debug_gray_confidence * 100.0f),
                            (int)(current_yaw * 10.0f),
                            debug_gray_center_delta,
                            debug_gray_center_pair_delta);
}

static void App_OledRefresh(void)
{
    static uint8_t oled_cnt = 0;

    if (++oled_cnt >= 100) {
        oled_cnt = 0;

        OLED_Clear();

        /* 模式名称 */
        const char *mode_names[] = {"", "BASIC", "TIMED", "GND", "AIR", "DYN", "DEBUG"};
        uint8_t mode = State_GetMode();
        if (mode > MODE_MAX) mode = MODE_BASIC_LINE;
        OLED_Printf(0, 0, OLED_6X8, "Mode: %s", mode_names[mode]);

        /* 状态 */
        const char *state_names[] = {"IDLE", "RUN", "DONE"};
        uint8_t app_state = State_GetAppState();
        if (app_state > APP_FINISHED) app_state = APP_IDLE;
        OLED_Printf(0, 12, OLED_6X8, "State: %s", state_names[app_state]);

        /* 调试模式显示巡线诊断信息 */
        if (State_GetMode() == MODE_DEBUG) {
            char gray_classes[9];
            App_FormatGrayClasses(gray_classes, sizeof(gray_classes));

            OLED_Printf(0, 24, OLED_6X8, "G:%s", gray_classes);
            OLED_Printf(0, 36, OLED_6X8, "E:%.1f Y:%.1f", debug_gray_error, current_yaw);
            OLED_Printf(0, 48, OLED_6X8, "C:%d D:%u/%u", (int)(debug_gray_confidence * 100.0f),
                        debug_gray_center_delta, debug_gray_center_pair_delta);
        }
        /* 追球模式显示球信息 */
        else if (State_GetMode() >= MODE_GROUND_BALL) {
            OLED_Printf(0, 24, OLED_6X8, "Ball X:%d R:%d",
                       Vision_GetBallX(), Vision_GetBallRadius());
            OLED_Printf(0, 36, OLED_6X8, "Dist:%dmm Det:%d",
                       Vision_EstimateDistance(), Vision_IsBallDetected());
        }
        /* 计时模式显示时间 */
        else if (State_GetMode() == MODE_TIMED_LINE) {
            OLED_Printf(0, 24, OLED_6X8, "Set:%dms", State_GetTimeSetting());
            OLED_Printf(0, 36, OLED_6X8, "Elap:%dms", State_GetElapsedTime());
        }
        /* 基本模式显示巡线信息 */
        else {
            float err = Gray_Sensor_CalcError();
            OLED_Printf(0, 24, OLED_6X8, "Err: %.1f", err);
            OLED_Printf(0, 36, OLED_6X8, "Yaw: %.1f", current_yaw);
        }

        /* K230 帧计数 */
        if (State_GetMode() != MODE_DEBUG) {
            OLED_Printf(0, 48, OLED_6X8, "PKT:%lu K2:GO", Vision_GetPacketCount());
        }

        OLED_Update();
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  */
int main(void)
{
  MPU_Config();
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_ADC3_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  App_ModuleInit();
  /* USER CODE END 2 */

  uint32_t last_tick = HAL_GetTick();
  int16_t gz_now = 0;

  while (1)
  {
      Bluetooth_Loop();

      uint32_t current_tick = HAL_GetTick();
      uint32_t dt_ms = current_tick - last_tick;

      /* 每 10ms 执行一次核心任务 */
      if (dt_ms >= 10)
      {
          last_tick = current_tick;

          /* 更新航向角 */
          App_UpdateYaw10ms(dt_ms, &gz_now);

          /* 空闲时追踪陀螺仪零漂 */
          App_UpdateIdleGyroOffset(gz_now);

          /* 按键扫描 */
          State_Machine_ScanKeys10ms();

          /* K230 通信 */
          Vision_Loop10ms();

          /* 蜂鸣器定时 */
          Buzzer_Loop10ms();

          /* 状态机运行 */
          State_Machine_Run();

          /* 速度环执行 */
          PID_Speed_Execute();

          /* 蓝牙调试输出 */
          App_UpdateDebugGray10ms();
          App_DebugOutput10ms();
          App_DebugBluetoothOutput();

          /* OLED 刷新 */
          App_OledRefresh();
      }
  }
}

/* System Clock and MPU Configuration (保持不变) */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) { Error_Handler(); }
}

static void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  HAL_MPU_Disable();
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x24000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_512KB;
  MPU_InitStruct.SubRegionDisable = 0x0;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif
