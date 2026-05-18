#include "buzzer.h"

/* 蜂鸣器剩余发声时间，单位10ms，减到0时关闭 */
static uint16_t beep_timer = 0;

void Buzzer_Init(void)
{
	/* 开启GPIOB时钟 */
	__HAL_RCC_GPIOB_CLK_ENABLE();
	
	/* 配置PB8为推挽输出 */
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	GPIO_InitStruct.Pin = GPIO_PIN_8;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
	
	/* 初始状态关闭蜂鸣器 */
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
}

void Buzzer_On(void)
{
	/* PB8输出高电平，蜂鸣器响 */
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
}

void Buzzer_Off(void)
{
	/* PB8输出低电平，蜂鸣器停 */
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
	beep_timer = 0;
}

void Buzzer_Beep(uint16_t ms)
{
	/* 立即开启蜂鸣器 */
	Buzzer_On();
	/* 将毫秒转换为10ms计数值 */
	beep_timer = ms / 10;
	if (beep_timer == 0) beep_timer = 1;
}

void Buzzer_Loop10ms(void)
{
	if (beep_timer > 0) {
		beep_timer--;
		if (beep_timer == 0) {
			Buzzer_Off();
		}
	}
}
