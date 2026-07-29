#include "stm32f10x.h"
#include "PWM.h"

void PWM_Init(void)
{
    // 使能定时器1时钟（APB2）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    
    // PA8 = TIM1_CH1 (PWMB)  复用推挽
    // PA11 = TIM1_CH4 (PWMA) 复用推挽
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // 时基配置：频率 10kHz (PSC=71, ARR=99, 72MHz/(72*100)=10kHz)
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;      // 72MHz/72=1MHz
    TIM_TimeBaseInitStructure.TIM_Period = 100 - 1;        // 1MHz/100=10kHz
    TIM_TimeBaseInitStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);
    
    // 配置输出比较通道1（PA8）和通道4（PA11）
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;  // 初始占空比0
    
    TIM_OC1Init(TIM1, &TIM_OCInitStructure);   // CH1 -> PA8
    TIM_OC4Init(TIM1, &TIM_OCInitStructure);   // CH4 -> PA11
    
    // 高级定时器必须使能主输出
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    
    TIM_Cmd(TIM1, ENABLE);
}
