#include "Encoder.h"

// 两个全局编码器实例（模块内部静态）
static EncoderObject enc_left;
static EncoderObject enc_right;

// 外部可用的指针
EncoderObject* left_encoder  = &enc_left;
EncoderObject* right_encoder = &enc_right;

/* 内部函数：读取 TIM2 扩展后的32位计数值 ----------------------------- */
static int32_t Encoder_GetCount_TIM2(void) {
    static uint16_t last_raw = 0;
    static int32_t offset = 0;

    uint16_t now = TIM_GetCounter(TIM2);
    int16_t diff = now - last_raw;          // 有符号差分，利用16位溢出自动回绕
    offset += diff;
    last_raw = now;
    return offset;
}

/* 内部函数：读取 TIM4 扩展后的32位计数值 ----------------------------- */
static int32_t Encoder_GetCount_TIM4(void) {
    static uint16_t last_raw = 0;
    static int32_t offset = 0;

    uint16_t now = TIM_GetCounter(TIM4);
    int16_t diff = now - last_raw;
    offset += diff;
    last_raw = now;
    return offset;
}

/* 硬件初始化：TIM2 (PA0/PA1) 和 TIM4 (PB6/PB7) 编码器模式 -------------- */
static void Encoder_Hardware_Init(void) {
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    // 开启 GPIO 和定时器时钟（无需 AFIO，未使用重映射）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM4, ENABLE);

    // ---- 左编码器 TIM2：PA0(TIM2_CH1), PA1(TIM2_CH2) 上拉输入 ----
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_EncoderInterfaceConfig(TIM2, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period        = 65535;     // 16位最大值
    TIM_TimeBaseInitStructure.TIM_Prescaler     = 0;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICFilter = 0x0F;     // 轻度滤波
    TIM_ICInit(TIM2, &TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_2;
    TIM_ICInit(TIM2, &TIM_ICInitStructure);

    TIM_Cmd(TIM2, ENABLE);

    // ---- 右编码器 TIM4：PB6(TIM4_CH1), PB7(TIM4_CH2) 上拉输入 ----
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period        = 65535;
    TIM_TimeBaseInitStructure.TIM_Prescaler     = 0;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICFilter = 0x0F;
    TIM_ICInit(TIM4, &TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_2;
    TIM_ICInit(TIM4, &TIM_ICInitStructure);

    TIM_Cmd(TIM4, ENABLE);
}

/* 对象初始化：清零所有字段，并绑定初始计数值 ------------------------- */
static void Encoder_Object_Init(EncoderObject *obj,
                                int32_t (*get_count)(void)) {
    obj->delta = 0;
    obj->total_count = 0;
    obj->distance = 0.0f;
    obj->last_raw = 0;
    obj->offset = 0;
    obj->last_count = 0;

    if (get_count) {
        obj->last_count = get_count();   // 记录初始扩展值
    }
}

/* 公开接口：硬件初始化 + 对象初始化 ----------------------------------- */
void Encoder_Init(void) {
    Encoder_Hardware_Init();

    Encoder_Object_Init(&enc_left,  Encoder_GetCount_TIM2);
    Encoder_Object_Init(&enc_right, Encoder_GetCount_TIM4);
}

/* 公开接口：更新编码器数据（应在固定定时中断中调用） ------------------ */
void Encoder_Update(void) {
    // 左编码器
    int32_t cur_left = Encoder_GetCount_TIM2();
    enc_left.delta = -(cur_left - enc_left.last_count);   // ★ 取反，使前进变为正
    enc_left.total_count += enc_left.delta;
    enc_left.distance += enc_left.delta * MM_PER_COUNT;
    enc_left.last_count = cur_left;

    // 右编码器
    int32_t cur_right = Encoder_GetCount_TIM4();
    enc_right.delta = -(cur_right - enc_right.last_count); // ★ 取反，使前进变为正
    enc_right.total_count += enc_right.delta;
    enc_right.distance += enc_right.delta * MM_PER_COUNT;
    enc_right.last_count = cur_right;
}

/* 返回对象指针 ------------------------------------------------------- */
EncoderObject* Encoder_GetLeft(void) {
    return &enc_left;
}

EncoderObject* Encoder_GetRight(void) {
    return &enc_right;
}
