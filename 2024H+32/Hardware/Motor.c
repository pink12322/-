#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "Encoder.h"

void Motor_Init(void)
{
    // 使能 GPIOB 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    
    // 调用 PWM 初始化（已修改为 TIM1）
    PWM_Init();
		Encoder_Init();
		right_encoder = Encoder_GetRight();
}

int myabs(int a)//取绝对值函数
{
	int temp;
	if(a>=0)  temp=a;
	else      temp=-a;
	return temp;

}

void Limit(int *motor_left,int *motor_right)
{
	if (*motor_left>PWM_MAX)  *motor_left=PWM_MAX;
	if (*motor_left<PWM_MIN)  *motor_left=PWM_MIN;
	
    if (*motor_right>PWM_MAX)  *motor_right=PWM_MAX;
	if (*motor_right<PWM_MIN)  *motor_right=PWM_MIN;

}
	
void Set_Speed(int motor_l, int motor_r)
{
    // 左电机 (PB12=AIN2, PB13=AIN1)
    if (motor_l >= 0) {
        GPIO_SetBits(GPIOB, GPIO_Pin_13);   // AIN1=1
        GPIO_ResetBits(GPIOB, GPIO_Pin_12); // AIN2=0
        TIM_SetCompare4(TIM1, motor_l);     // PWMA = PA11 (TIM1_CH4)
    } else {
        GPIO_SetBits(GPIOB, GPIO_Pin_12);   // AIN2=1
        GPIO_ResetBits(GPIOB, GPIO_Pin_13); // AIN1=0
        TIM_SetCompare4(TIM1, -motor_l);    // 取绝对值
    }
    
    // 右电机 (PB14=BIN1, PB15=BIN2)
    if (motor_r >= 0) {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);   // BIN1=1
        GPIO_SetBits(GPIOB, GPIO_Pin_15); // BIN2=0
        TIM_SetCompare1(TIM1, motor_r);     // PWMB = PA8 (TIM1_CH1)
    } else {
        GPIO_ResetBits(GPIOB, GPIO_Pin_15);   // BIN2=1
        GPIO_SetBits(GPIOB, GPIO_Pin_14); // BIN1=0
        TIM_SetCompare1(TIM1, -motor_r);
    }
}
