#include "stm32f10x.h"                  // Device header
#include "Motor.h"
#include "Timer.h"
#include "TRACK.h"
#include <math.h>
#include "Encoder.h"
#include "hw_imu660rb.h"
#include "Cnotorl.h"



extern EncoderObject* left_encoder;
extern EncoderObject* right_encoder;
FusionEuler Angle;

float error;

#define Kp    2.5
#define Kd    3.5
  
u8 last_infrared_state = 0;	
	
float Track_err(void)
{
    // 读取红外状态，拆解为 8 个探头值
	uint8_t state = ~Get_Infrared_State();  // 按位取反，使黑线=1，白=0 变为 黑=0，白=1（或相反，需实测）
    uint8_t x1 = (state >> 7) & 0x01;   // 假设最高位 D7 为最左探头
    uint8_t x2 = (state >> 6) & 0x01;
    uint8_t x3 = (state >> 5) & 0x01;
    uint8_t x4 = (state >> 4) & 0x01;
    uint8_t x5 = (state >> 3) & 0x01;
    uint8_t x6 = (state >> 2) & 0x01;
    uint8_t x7 = (state >> 1) & 0x01;
    uint8_t x8 = (state >> 0) & 0x01;   // 最低位 D0 为最右探头
    // 若实际方向相反，可交换：x1 取 bit0，x8 取 bit7

    static int8_t err = 0;   // 记忆上次误差，未匹配时保持

    // ----- 最高优先级：锐角/直角特殊情况（去除 delay_ms，保留转向量）-----
    // 注意：新代码中 0 代表黑线，1 代表白底
    if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) // 0000 0111
    {
        err = -15;
    }
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0) // 1110 0000
    {
        err = 15;
    }
    // ----- 居中直行：两边探头都检测到黑线（或特定对称状态）-----
    else if (x1 == 0 && x2 == 0 && x7 == 0 && x8 == 0) // 两边都亮（黑线），直跑
    {
        err = 0;
    }
    // ----- 左偏（线在右侧）-----
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) // 1110 1111
    {
        err = -1;
    }
    else if (x1 == 1 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) // 1100 1111
    {
        err = -2;
    }
    else if (x1 == 1 && x2 == 0 && x3 == 0 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) // 1001 1111
    {
        err = -8;
    }
    else if (x1 == 0 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1) // 0111 1111
    {
        err = -10;
    }
    // ----- 右偏（线在左侧）-----
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) // 1111 0111
    {
        err = 1;
    }
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 0 && x7 == 1 && x8 == 1) // 1111 0011
    {
        err = 2;
    }
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 0 && x7 == 0 && x8 == 1) // 1111 1001
    {
        err = 8;
    }
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 && x8 == 0) // 1111 1110
    {
        err = 10;
    }
    // ----- 特殊对称状态：直行 -----
    else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) // 1100 0011? 原代码中是 1110 0111? 看原注释为直走
    {
        err = 0;
    }
    // 没有匹配到任何条件，保持上一次误差
    // （err 保留之前的值，因为 static）

    return (float)err;
}


int PID_out(float error, int Target)      //位置环
{
    static int last_err = 0;  // 保留原有静态变量，不新增全局变量
    
    int err = (int)error;
    int out;
    
    // 优化点3：抑制微分项初始跳变（角度环切换后首次循迹，避免输出突变）
    int diff = err - last_err;
    if (last_err == 0 && err != 0) {
        diff = err / 2;  // 微分项减半，减少初始冲击
    }
    
    // 保留原有PD计算逻辑，仅替换微分项为优化后的diff
    out = Kp * err + Kd * diff;
    
    // 优化点4：增加极简输出限幅，避免超出电机有效范围
    if (out > 25) out = 25;    // 上限从20提升到25，释放输出空间
    if (out < -25) out = -25;  // 下限对称提升，保持转向平衡
    
    last_err = err;  // 保留原有历史误差更新
    return out;
}


void Final_Speed(int pid_out ,int base_speed)
{
    int left_speed = base_speed - pid_out;
    int right_speed = base_speed + pid_out;
    
    // 软过渡：限制电机速度变化幅度，避免爆冲
    #define MIN_SPEED 0
    #define MAX_SPEED 40
    
    // 左电机限幅
    left_speed = left_speed < MIN_SPEED ? MIN_SPEED : left_speed;
    left_speed = left_speed > MAX_SPEED ? MAX_SPEED : left_speed;
    // 右电机限幅
    right_speed = right_speed < MIN_SPEED ? MIN_SPEED : right_speed;
    right_speed = right_speed > MAX_SPEED ? MAX_SPEED : right_speed;
    
    Set_Speed(left_speed, right_speed);
}


/* 控制配置*/

PID_type Left_Velocity_PID = {
					.kp = 6.0f,
					.ki = 0.05f,
					.kd	= 6.0f
};

PID_type Right_Velocity_PID = {
					.kp = 6.0f,
					.ki = 0.05f,
					.kd	= 6.0f
};

//直行角度环
PID_type Angle_PID = {
					.kp = 1.0f,
					.ki = 0.0f,
					.kd	= 2.0f
};

//角度转向环
PID_type Turn_PID = {
					.kp = 3.0f,
					.ki = 0.0f,
					.kd	= 3.0f
};

//循迹转向环
PID_type Trace_PID = {
					.kp = 20.0f,
					.ki = 0.0f,
					.kd = 3.0f
};

void VelocityPI(int8_t except_left,int8_t except_right) 
{
		//写入当前编码器速度
		Left_Velocity_PID.Actual = left_encoder->delta;
		Right_Velocity_PID.Actual = right_encoder->delta;
		
		//写入期望值
		Left_Velocity_PID.Target = except_left;
		Right_Velocity_PID.Target = except_right;
	
		//计算速度环PID(运用积分限幅，防止深度饱和)   限制值一般取 MAX控制值/Ki
		ControlI_PID(&Right_Velocity_PID,20);
		ControlI_PID(&Left_Velocity_PID,20);
	
		//限辐后设置电机
		Set_Speed(-xianfu(Left_Velocity_PID.out,50), -xianfu(Right_Velocity_PID.out,50));  
}

void AnglePD(int16_t except_angle)
{
	Angle = Get_Euler_Angles();          // ★ 每次调用都读取最新角度
		//写入当前角度
		Angle_PID.Actual = Angle.angle.yaw;
		
		//写入期望角度
		Angle_PID.Target = except_angle;
	
		//计算角度环
		Position_PID(&Angle_PID);
	
		Set_Speed(-xianfu(Angle_PID.out,3)+30,xianfu(Angle_PID.out,3)+30);
		
}

void TurnToAngle(int16_t except_angle)
{
    Angle_PID.Actual = Angle.angle.yaw;
    Angle_PID.Target = except_angle;
    Position_PID(&Angle_PID);
	
		Set_Speed(-xianfu(Angle_PID.out,30),xianfu(Angle_PID.out,30));
}


void Clear_PID(void)
{
	PID_clear(&Left_Velocity_PID);
	PID_clear(&Right_Velocity_PID);
	PID_clear(&Angle_PID);
}
