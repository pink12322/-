#include "stm32f10x.h"
#include "Delay.h"

void buzzer_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);   // GPIOA

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;                // PA4
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_SetBits(GPIOB, GPIO_Pin_9);                         // 初始关
}

void buzzer_on(void)
{
    GPIO_ResetBits(GPIOB, GPIO_Pin_9);   // 高电平，三极管导通，蜂鸣器响
}
void buzzer_off(void)
{
    GPIO_SetBits(GPIOB, GPIO_Pin_9); // 低电平，三极管截止，蜂鸣器不响
}

void buzzer_turn(void)
{
    buzzer_on();
    Delay_ms(100);
    buzzer_off();
}
