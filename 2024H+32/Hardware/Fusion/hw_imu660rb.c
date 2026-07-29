/*******************************************************************************************************************
* 文件名称          imu660rb
* 开发环境          MDK 5.42a
* 适用平台          MSPM0G3507
*
* 修改记录
* 日期              作者                备注
* 2025-07-28     SeekInDream         first version
********************************************************************************************************************/

#include "zf_device_imu660rb.h"
#include "Delay.h"
#include "Fusion.h"
#include <stdio.h>
#include "Encoder.h"

/* 采样率设置 */
#define SAMPLE_RATE     (50)   // Hz, 根据实际配置设置

/* 零偏校准采样次数 */
#define OFFSET_CAL_TIME (50)

/* 传感器数据缓存 */
float acceleration_g[3];               /* 加速度数据(g) */
float angular_rate_dps[3];             /* 角速度数据(dps) */

/* 陀螺仪校准参数 */
static FusionMatrix gyroscopeMisalignment = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
static FusionVector gyroscopeSensitivity = {1.0f, 1.0f, 1.0f};
static FusionVector gyroscopeOffset = {0.0f, 0.0f, 0.0f};

/* 姿态解算相关变量 */
FusionAhrs ahrs;
FusionEuler euler;
static FusionOffset offset;
static float yaw_offset = 0.0f;     // Yaw角度偏移量

/* 多圈角度跟踪 */
static float continuous_yaw = 0.0f; // 解缠后的连续Yaw累计值(不限幅)
static float prev_wrapped_yaw;      // 上一周期原始Yaw值(用于跨边界检测)

/* IMU初始化函数 */
void IMU660RB_Init(void)
{
    uint8_t offset_cnt;  // 零偏校准计数器
    // 初始化IMU660RB
    if(imu660rb_init() != 0)
    {
        while(1);
    }

    // 初始化姿态解算算法
    FusionAhrsInitialise(&ahrs);
    FusionOffsetInitialise(&offset, SAMPLE_RATE);

    // 等待传感器稳定
    Delay_ms(2000);

    // 执行陀螺仪零偏校准
    gyroscopeOffset.array[0] = 0;
    gyroscopeOffset.array[1] = 0;
    gyroscopeOffset.array[2] = 0;

    for(offset_cnt=0; offset_cnt<OFFSET_CAL_TIME; offset_cnt++)
    {
        // 获取陀螺仪数据
        imu660rb_get_gyro();

        // 转换原始数据到dps
        angular_rate_dps[0] = -imu660rb_gyro_transition(imu660rb_gyro_x);
        angular_rate_dps[1] = imu660rb_gyro_transition(imu660rb_gyro_y);
        angular_rate_dps[2] = imu660rb_gyro_transition(imu660rb_gyro_z);

        // 累加零偏计算
        gyroscopeOffset.array[0] += angular_rate_dps[0];
        gyroscopeOffset.array[1] += angular_rate_dps[1];
        gyroscopeOffset.array[2] += angular_rate_dps[2];

        Delay_ms(1000/SAMPLE_RATE); // 等待下一个采样周期
    }

    // 计算平均零偏
    gyroscopeOffset.array[0] /= OFFSET_CAL_TIME;
    gyroscopeOffset.array[1] /= OFFSET_CAL_TIME;
    gyroscopeOffset.array[2] /= OFFSET_CAL_TIME;

    // 初始化解缠参考值, 避免首帧误跳变
    {
        FusionQuaternion init_quat = FusionAhrsGetQuaternion(&ahrs);
        FusionEuler init_euler = FusionQuaternionToEuler(init_quat);
        prev_wrapped_yaw = init_euler.angle.yaw;
    }
		
		
		TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;
    NVIC_InitTypeDef NVIC_InitStruct;
    
    // 修正1：使能TIM3时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	
    // 定时器时基参数配置
    TIM_TimeBaseInitStruct.TIM_Period = 199;     // 自动重装值ARR
    TIM_TimeBaseInitStruct.TIM_Prescaler = 7199;  // 预分频系数PSC
    TIM_TimeBaseInitStruct.TIM_ClockDivision = 0; // 时钟分割
    TIM_TimeBaseInitStruct.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式
    // 修正2：初始化TIM3
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStruct);
	
    // 修正3：使能TIM3的更新（溢出）中断
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
	
    // 中断优先级配置
    NVIC_InitStruct.NVIC_IRQChannel = TIM3_IRQn;   // TIM3对应的中断通道
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;   // 使能该中断通道
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 1; // 抢占优先级1（需配合中断分组）
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 3;    // 子优先级3
    NVIC_Init(&NVIC_InitStruct);

   
    TIM_Cmd(TIM3, ENABLE);	  // 使能定时器3
}

/* 读取IMU数据并更新姿态 */
void Read_IMU660RB(void)
{
    float yaw_delta;

    // 获取加速度计和陀螺仪数据
    imu660rb_get_acc();
    imu660rb_get_gyro();

    // 转换加速度原始数据到g
    acceleration_g[0] = -imu660rb_acc_transition(imu660rb_acc_x);
    acceleration_g[1] = imu660rb_acc_transition(imu660rb_acc_y);
    acceleration_g[2] = imu660rb_acc_transition(imu660rb_acc_z);

    // 转换陀螺仪原始数据到dps
    angular_rate_dps[0] = imu660rb_gyro_transition(imu660rb_gyro_x);
    angular_rate_dps[1] = imu660rb_gyro_transition(imu660rb_gyro_y);
    angular_rate_dps[2] = imu660rb_gyro_transition(imu660rb_gyro_z);

    // 转换为Fusion库格式
    FusionVector accelerometer = {acceleration_g[0], acceleration_g[1], acceleration_g[2]};
    FusionVector gyroscope = {angular_rate_dps[0], angular_rate_dps[1], angular_rate_dps[2]};

    // 应用陀螺仪校准
    gyroscope = FusionCalibrationInertial(gyroscope, gyroscopeMisalignment, gyroscopeSensitivity, gyroscopeOffset);

    // 更新零偏校正
    gyroscope = FusionOffsetUpdate(&offset, gyroscope);

    // 更新姿态解算(无磁力计)
    FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer, 1.0/SAMPLE_RATE);

    // 获取欧拉角姿态
    euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs));

    // 多圈角度解缠: 消除±180°边界跳变, 连续累积真实转动角度
    yaw_delta = euler.angle.yaw - prev_wrapped_yaw;
    if (yaw_delta > 180.0f) {
        yaw_delta -= 360.0f;
    } else if (yaw_delta < -180.0f) {
        yaw_delta += 360.0f;
    }
    continuous_yaw += yaw_delta;
    prev_wrapped_yaw = euler.angle.yaw;
}

/* 获取欧拉角姿态（Yaw为多圈连续值） */
FusionEuler Get_Euler_Angles(void)
{
    FusionEuler adjusted_euler = euler;
    adjusted_euler.angle.yaw = continuous_yaw + yaw_offset;
    return adjusted_euler;
}

void Reset_Yaw_Angle(void)
{
    // 获取当前四元数
    FusionQuaternion current_quat = FusionAhrsGetQuaternion(&ahrs);

    // 转换为欧拉角获取当前实际Yaw值
    FusionEuler current_euler = FusionQuaternionToEuler(current_quat);

    // 设置Yaw偏移量为当前实际Yaw值（负号表示补偿）
    yaw_offset = -current_euler.angle.yaw;

    // 复位多圈累计值, 使复位后输出归零
    continuous_yaw = -yaw_offset;
    prev_wrapped_yaw = current_euler.angle.yaw;
}

void TIM3_IRQHandler(void)
{
		if(TIM_GetITStatus(TIM3,TIM_IT_Update) != RESET)
		{
			TIM_ClearFlag(TIM3,TIM_IT_Update);
			Read_IMU660RB();
			 Encoder_Update();                     // ★ 新增：更新编码器delta与累计值
		}	
}

