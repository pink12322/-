#include "stm32f10x.h"
#include "TRACK.h"
#include "Delay.h"

// 串口接收缓冲区（环形缓冲区，用于中断接收）
#define RX_BUF_SIZE  64
static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_head = 0, rx_tail = 0;

// 解析后的红外状态（8位，bit0对应x1，bit7对应x8，可根据需要调整位序）
static volatile uint8_t infrared_state = 0;

// 发送一个字符串到 USART2
static void USART2_SendString(const char *str)
{
    while (*str) {
        while ((USART2->SR & USART_FLAG_TXE) == 0);
        USART2->DR = *str++;
    }
}

// USART2 初始化（PA2=TX, PA3=RX）
static void USART2_Init(uint32_t baud)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    // TX: PA2 复用推挽输出
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // RX: PA3 浮空输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStructure);

    // 使能接收中断
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);
}

// 串口中断服务函数（接收 + 简单状态机解析）
void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        uint8_t data = USART_ReceiveData(USART2);
        
        // 将字节存入环形缓冲区
        uint8_t next = (rx_head + 1) % RX_BUF_SIZE;
        if (next != rx_tail) {      // 防止溢出
            rx_buf[rx_head] = data;
            rx_head = next;
        }
    }
}

// 从缓冲区读取一个字节，返回0表示无数据
static uint8_t ReadByteFromBuf(void)
{
    if (rx_tail == rx_head) return 0;
    uint8_t data = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
    return data;
}

// 解析一帧数字型数据：$D,x1:0,x2:0,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0#
// 提取8个数字，组合成红外状态
static void ParseDigitalFrame(const char *frame)
{
    uint8_t state = 0;
    int i;
    const char *p = frame;
    // 跳过 "$D,"
    while (*p && *p != ',') p++;  // 跳过 $D
    if (*p != ',') return;
    p++; // 跳过逗号
    
    for (i = 0; i < 8; i++) {
        // 查找 "x%d:" 格式
        // 实际我们直接找冒号后面的数字
        while (*p && *p != ':') p++;
        if (*p != ':') return;
        p++; // 跳过冒号
        // 读取数字（0或1）
        if (*p == '0') {
            state |= (1 << i);   // bit0对应x1，bit7对应x8
        }
        p++; // 跳到下一个x或结尾
        // 跳过逗号（如果还有）
        if (*p == ',') p++;
    }
    infrared_state = state;
}

// 尝试从缓冲区提取一帧并解析
static void ProcessRxData(void)
{
    static uint8_t state = 0;         // 0:等待$   1:接收帧内容
    static uint8_t frame_buf[64];
    static uint8_t frame_len = 0;
    
    uint8_t ch;
    while ((ch = ReadByteFromBuf()) != 0) {
        if (state == 0) {
            if (ch == '$') {
                state = 1;
                frame_len = 0;
                frame_buf[frame_len++] = ch;
            }
        } else {
            if (ch == '#') {
                frame_buf[frame_len++] = ch;
                frame_buf[frame_len] = '\0';
                if (frame_len >= 5 && frame_buf[1] == 'D') {
                    ParseDigitalFrame((const char*)frame_buf);
                }
                state = 0;   // 等待下一帧
            } else if (frame_len < sizeof(frame_buf) - 1) {
                frame_buf[frame_len++] = ch;
            } else {
                state = 0;   // 缓冲区溢出，丢弃
            }
        }
    }
}

// 初始化红外模块
void Track_Init(void)
{
    USART2_Init(115200);                     // 初始化串口，波特率根据模块设定
    Delay_ms(50);                            // 等待模块上电稳定
    USART2_SendString("$0,0,1#");            // 命令：只发送数字型数据
}

// 获取红外状态（在主循环中调用）
u8 Get_Infrared_State(void)
{
    ProcessRxData();
    return infrared_state;
}
