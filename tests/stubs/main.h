#ifndef __MAIN_H
#define __MAIN_H

#include <stdint.h>

typedef struct { int dummy; } ADC_HandleTypeDef;
typedef int GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;

#define ADC_CALIB_OFFSET 0
#define ADC_SINGLE_ENDED 0
#define HAL_OK 0
#define GPIO_PIN_5 5
#define GPIO_PIN_6 6
#define GPIO_PIN_7 7

extern GPIO_TypeDef *GPIOC;

static inline int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *hadc, int offset, int single)
{
    (void)hadc;
    (void)offset;
    (void)single;
    return HAL_OK;
}

static inline void HAL_GPIO_WritePin(GPIO_TypeDef *port, int pin, GPIO_PinState state)
{
    (void)port;
    (void)pin;
    (void)state;
}

static inline void HAL_ADC_Start(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
}

static inline int HAL_ADC_PollForConversion(ADC_HandleTypeDef *hadc, int timeout)
{
    (void)hadc;
    (void)timeout;
    return HAL_OK;
}

uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *hadc);

static inline void HAL_ADC_Stop(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
}

#endif
