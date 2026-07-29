#include "stm32f10x.h"
#include "Delay.h"
#include "Motor.h"
#include "Key.h"
#include "TRACK.h"
#include "Cnotorl.h"
#include "Encoder.h"
#include "OLED.h"
#include "buzzer.h"
#include "LED.h"

#define LAP_DISTANCE_MM       6142.0f
#define BASE_SPEED            20
#define CONTROL_PERIOD_MS     5U
#define DWT_CTRL_REG          (*(volatile uint32_t *)0xE0001000UL)
#define DWT_CYCCNT_REG        (*(volatile uint32_t *)0xE0001004UL)

static void CycleCounter_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT_CYCCNT_REG = 0U;
    DWT_CTRL_REG |= 1U;
}

static int32_t Abs32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static void OLED_ShowTime(uint32_t elapsed_ms)
{
    uint32_t seconds = elapsed_ms / 1000U;
    uint32_t milliseconds = elapsed_ms % 1000U;

    OLED_ShowString(2, 1, "TIME:");
    OLED_ShowNum(2, 6, seconds, 3);
    OLED_ShowChar(2, 9, '.');
    OLED_ShowNum(2, 10, milliseconds, 3);
    OLED_ShowChar(2, 13, 's');
}

static uint32_t RunOneLap(void)
{
    uint32_t start_ms;
    float travelled_mm = 0.0f;

    Encoder_Update();
    Clear_PID();
    OLED_Clear();
    OLED_ShowString(1, 1, "RUNNING");
    start_ms = DWT_CYCCNT_REG;

    while (travelled_mm < LAP_DISTANCE_MM)
    {
        int steering;

        steering = PID_out(Track_err(), 0);
        Final_Speed(steering, BASE_SPEED);

        Encoder_Update();
        travelled_mm += (Abs32(left_encoder->delta) +
                         Abs32(right_encoder->delta)) * MM_PER_COUNT * 0.5f;
        Delay_ms(CONTROL_PERIOD_MS);
    }

    Set_Speed(0, 0);
    Clear_PID();
    return (DWT_CYCCNT_REG - start_ms) / (SystemCoreClock / 1000U);
}

int main(void)
{
    uint32_t elapsed_ms;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Track_Init();
    LED_Init();
    buzzer_Init();
    Motor_Init();
    Key_Init();
    OLED_Init();
    CycleCounter_Init();

    Set_Speed(0, 0);
    buzzer_off();
    LED1_ON();
    OLED_Clear();
    OLED_ShowString(1, 1, "A POINT READY");
    OLED_ShowString(2, 1, "PRESS KEY");

    while (Key_GetNum() == 0U)
    {
        Delay_ms(10);
    }

    elapsed_ms = RunOneLap();

    LED1_OFF();
    buzzer_on();
    Delay_ms(200);
    buzzer_off();
    OLED_Clear();
    OLED_ShowString(1, 1, "LAP FINISHED");
    OLED_ShowTime(elapsed_ms);

    while (1)
    {
        Set_Speed(0, 0);
    }
}
