#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include "Gray_Sensor.h"

ADC_HandleTypeDef hadc3;
GPIO_TypeDef gpio_c_instance;
GPIO_TypeDef *GPIOC = &gpio_c_instance;

static uint16_t fake_gray[8];

uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    static uint8_t channel = 0;
    static uint8_t sample = 0;
    uint32_t value = fake_gray[channel];

    sample++;
    if (sample >= 3U) {
        sample = 0;
        channel = (uint8_t)((channel + 1U) % 8U);
    }

    return value;
}

static void set_gray(const uint16_t values[8])
{
    for (uint8_t i = 0; i < 8U; i++) {
        fake_gray[i] = values[i];
    }
}

static int assert_float_close(const char *name, float actual, float expected)
{
    if (fabsf(actual - expected) > 0.01f) {
        printf("FAIL %s: expected %.2f got %.2f\n", name, expected, actual);
        return 1;
    }
    return 0;
}

static int test_static_white_line_is_not_black_track(void)
{
    const uint16_t values[8] = {1400, 1400, 1400, 2300, 2300, 1400, 1400, 1400};
    set_gray(values);

    float err = Get_Grayscale_Error();
    return assert_float_close("static white line should not become black track", err, 999.0f);
}

static int test_single_center_channel_is_centered(void)
{
    const uint16_t center_left[8] = {1400, 1400, 1400, 900, 1400, 1400, 1400, 1400};
    const uint16_t center_right[8] = {1400, 1400, 1400, 1400, 900, 1400, 1400, 1400};
    int failed = 0;

    set_gray(center_left);
    failed += assert_float_close("CH4 alone should be center band", Get_Grayscale_Error(), 0.0f);

    set_gray(center_right);
    failed += assert_float_close("CH5 alone should be center band", Get_Grayscale_Error(), 0.0f);

    return failed;
}

static int test_wood_with_single_low_outlier_is_not_track(void)
{
    const uint16_t values[8] = {1400, 1400, 850, 1400, 1400, 1400, 2050, 1400};
    set_gray(values);

    float err = Get_Grayscale_Error();
    return assert_float_close("wood outliers should not become track", err, 999.0f);
}

static int test_black_white_alternating_line_is_detected(void)
{
    const uint16_t values[8] = {1400, 1400, 900, 2300, 900, 2300, 1400, 1400};
    set_gray(values);

    float err = Get_Grayscale_Error();
    return assert_float_close("black-white line should be centered track", err, 0.0f);
}

static int test_center_gap_should_hold_not_drop(void)
{
    const uint16_t on_line[8] = {1400, 1400, 1400, 900, 2300, 1400, 1400, 1400};
    const uint16_t gap_frame[8] = {1400, 1400, 1400, 1400, 1400, 1400, 1400, 1400};

    set_gray(on_line);
    (void)Get_Grayscale_Error();

    set_gray(gap_frame);
    float err = Get_Grayscale_Error();
    if (fabsf(err) > 0.35f) {
        printf("FAIL center gap should hold: got %.2f\n", err);
        return 1;
    }
    return 0;
}

static int test_curve_takeover_recovers_gradually(void)
{
    const uint16_t aux_left[8] = {1400, 1400, 900, 1400, 1400, 1400, 1400, 1400};
    const uint16_t center[8] = {1400, 1400, 1400, 900, 1400, 1400, 1400, 1400};
    int failed = 0;

    set_gray(aux_left);
    failed += assert_float_close("left aux should take over bend", Get_Grayscale_Error(), -0.8f);

    set_gray(center);
    failed += assert_float_close("center recovery should decay bend", Get_Grayscale_Error(), -0.3f);

    return failed;
}

static int test_curve_gap_uses_curve_direction(void)
{
    const uint16_t aux_right[8] = {1400, 1400, 1400, 1400, 1400, 900, 1400, 1400};
    const uint16_t gap_frame[8] = {1400, 1400, 1400, 1400, 1400, 1400, 1400, 1400};
    int failed = 0;

    set_gray(aux_right);
    failed += assert_float_close("right aux should take over bend", Get_Grayscale_Error(), 0.8f);

    set_gray(gap_frame);
    failed += assert_float_close("curve gap should keep direction", Get_Grayscale_Error(), 0.3f);

    return failed;
}

int main(void)
{
    int failed = 0;
    failed += test_static_white_line_is_not_black_track();
    failed += test_single_center_channel_is_centered();
    failed += test_wood_with_single_low_outlier_is_not_track();
    failed += test_black_white_alternating_line_is_detected();
    failed += test_center_gap_should_hold_not_drop();
    failed += test_curve_takeover_recovers_gradually();
    failed += test_curve_gap_uses_curve_direction();

    if (failed == 0) {
        printf("PASS gray sensor logic tests\n");
    }
    return failed;
}
