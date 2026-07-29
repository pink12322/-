#include "stm32f10x.h"
#include "Delay.h"

void LED_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);   // ¸ÄÎª GPIOA

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;                // PA5
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_SetBits(GPIOA, GPIO_Pin_5);                         // ³õÊ¼Ï¨Ãð
}

void LED1_ON(void)
{
    GPIO_ResetBits(GPIOA, GPIO_Pin_5);
}

void LED1_OFF(void)
{
    GPIO_SetBits(GPIOA, GPIO_Pin_5);
}

void LED1_Turn(void)
{
    LED1_OFF();
    Delay_ms(100);
    LED1_ON();
}
