#include "stm32f10x.h"
#include "Delay.h"

void Key_Init(void)
{
    // 使能 GPIOC 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    // 使能 PWR 和 BKP 时钟（特殊引脚需要）
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);           // 允许访问备份域
    BKP_TamperPinCmd(DISABLE);             // 禁用 TAMPER 引脚功能，释放为 GPIO

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;           // 上拉输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
}

uint8_t Key_GetNum(void)
{
    uint8_t KeyNum = 0;
    if (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_15) == 0)     // PC15 = 按键1
    {
        Delay_ms(20);
        while (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_15) == 0);
        Delay_ms(20);
        KeyNum = 1;
    }
    return KeyNum;
}
