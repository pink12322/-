#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

// 编码器对象结构体
typedef struct {
    int32_t delta;          // 本次更新的脉冲变化量
    int32_t total_count;    // 累计脉冲数
    float   distance;       // 累计行走距离（mm）
    int16_t last_raw;       // 上一次硬件计数器值
    int32_t offset;         // 32位扩展偏移量
    int32_t last_count;     // 上一次扩展后的32位计数值
} EncoderObject;

// 每脉冲对应实际距离(mm)
// TI12四倍频 * 13线霍尔 * 28减速比 = 1456脉冲/轮转
// 轮周长 = PI * 65mm, 每脉冲 = 0.1402mm
#define MM_PER_COUNT  ((3.14159265f * 65.0f) / (13.0f * 4.0f * 28.0f))

// 全局编码器实例指针（外部可见）
extern EncoderObject* left_encoder;
extern EncoderObject* right_encoder;

void Encoder_Init(void);
void Encoder_Update(void);
EncoderObject* Encoder_GetLeft(void);
EncoderObject* Encoder_GetRight(void);

#endif
