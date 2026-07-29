#ifndef __PWM_H
#define __PWM_H

#define PWM_MAX  50
#define PWM_MIN -50

#define PWM_TIMX          TIM1
#define PWM_TIM_CLK       RCC_APB2Periph_TIM1
#define PWM_PIN_A         GPIO_Pin_8   // PWMB (但根据后续定位，需与电机对应)
#define PWM_PIN_B         GPIO_Pin_11  // PWMA
// (实际情况中 PWMA 是左电机还是右电机取决于驱动板接线，建议用函数名体现)

void PWM_Init(void);

#endif
