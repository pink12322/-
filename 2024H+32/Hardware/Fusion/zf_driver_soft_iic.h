/*********************************************************************************************************************
* 基于逐飞科技开源库修改，适配STM32F103C8T6，无逐飞库依赖
* 原始版权：成都逐飞科技有限公司
* 修改内容：底层GPIO替换为STM32标准库，保留全部API
********************************************************************************************************************/

#ifndef _ZF_DRIVER_SOFT_IIC_H_
#define _ZF_DRIVER_SOFT_IIC_H_

#include "stm32f10x.h"

// 端口索引定义
#define GPIO_PORT_A     0
#define GPIO_PORT_B     1
#define GPIO_PORT_C     2
#define GPIO_PORT_D     3

// 引脚号定义（与STM32标准库一致）
#define GPIO_PIN_0      0x0001
#define GPIO_PIN_1      0x0002
#define GPIO_PIN_2      0x0004
#define GPIO_PIN_3      0x0008
#define GPIO_PIN_4      0x0010
#define GPIO_PIN_5      0x0020
#define GPIO_PIN_6      0x0040
#define GPIO_PIN_7      0x0080
#define GPIO_PIN_8      0x0100
#define GPIO_PIN_9      0x0200
#define GPIO_PIN_10     0x0400
#define GPIO_PIN_11     0x0800
#define GPIO_PIN_12     0x1000
#define GPIO_PIN_13     0x2000
#define GPIO_PIN_14     0x4000
#define GPIO_PIN_15     0x8000

// 编码/解码引脚
// 端口放在 bit16+ 避免与 STM32 16bit 引脚掩码（如 GPIO_Pin_10=0x0400）冲突
#define GPIO_ENCODE(port, pin)  (((uint32_t)(port) << 16) | (pin))
#define GPIO_PORT_CODE(code)    (((code) >> 16) & 0xFF)
#define GPIO_PIN_CODE(code)     ((code) & 0xFFFF)

typedef uint32_t gpio_pin_enum;

// GPIO 模式定义（与原逐飞库兼容）
#define GPO             0
#define GPI             1
#define GPO_PUSH_PULL   0
#define GPO_OPEN_DTAIN  1
#define GPI_FLOATING_IN 0

// 软件IIC控制结构体
typedef struct {
    uint32_t scl_pin;       // 编码后的SCL引脚
    uint32_t sda_pin;       // 编码后的SDA引脚
    uint8_t  addr;          // 7位从机地址
    uint32_t delay;         // 延时基数（影响时钟频率）
} soft_iic_info_struct;

// API 函数声明（与原库完全一致）
void soft_iic_start(soft_iic_info_struct *soft_iic_obj);
void soft_iic_stop(soft_iic_info_struct *soft_iic_obj);

uint8_t soft_iic_send_data(soft_iic_info_struct *soft_iic_obj, const uint8_t data);
uint8_t soft_iic_read_data(soft_iic_info_struct *soft_iic_obj, uint8_t ack);

void soft_iic_write_8bit(soft_iic_info_struct *soft_iic_obj, const uint8_t data);
void soft_iic_write_8bit_array(soft_iic_info_struct *soft_iic_obj, const uint8_t *data, uint32_t len);

void soft_iic_write_16bit(soft_iic_info_struct *soft_iic_obj, const uint16_t data);
void soft_iic_write_16bit_array(soft_iic_info_struct *soft_iic_obj, const uint16_t *data, uint32_t len);

void soft_iic_write_8bit_register(soft_iic_info_struct *soft_iic_obj, const uint8_t register_name, const uint8_t data);
void soft_iic_write_8bit_registers(soft_iic_info_struct *soft_iic_obj, const uint8_t register_name, const uint8_t *data, uint32_t len);

void soft_iic_write_16bit_register(soft_iic_info_struct *soft_iic_obj, const uint16_t register_name, const uint16_t data);
void soft_iic_write_16bit_registers(soft_iic_info_struct *soft_iic_obj, const uint16_t register_name, const uint16_t *data, uint32_t len);

uint8_t soft_iic_read_8bit(soft_iic_info_struct *soft_iic_obj);
void soft_iic_read_8bit_array(soft_iic_info_struct *soft_iic_obj, uint8_t *data, uint32_t len);

uint16_t soft_iic_read_16bit(soft_iic_info_struct *soft_iic_obj);
void soft_iic_read_16bit_array(soft_iic_info_struct *soft_iic_obj, uint16_t *data, uint32_t len);

uint8_t soft_iic_read_8bit_register(soft_iic_info_struct *soft_iic_obj, const uint8_t register_name);
void soft_iic_read_8bit_registers(soft_iic_info_struct *soft_iic_obj, const uint8_t register_name, uint8_t *data, uint32_t len);

uint16_t soft_iic_read_16bit_register(soft_iic_info_struct *soft_iic_obj, const uint16_t register_name);
void soft_iic_read_16bit_registers(soft_iic_info_struct *soft_iic_obj, const uint16_t register_name, uint16_t *data, uint32_t len);

void soft_iic_transfer_8bit_array(soft_iic_info_struct *soft_iic_obj, const uint8_t *write_data, uint32_t write_len, uint8_t *read_data, uint32_t read_len);
void soft_iic_transfer_16bit_array(soft_iic_info_struct *soft_iic_obj, const uint16_t *write_data, uint32_t write_len, uint16_t *read_data, uint32_t read_len);

void soft_iic_sccb_write_register(soft_iic_info_struct *soft_iic_obj, const uint8_t register_name, uint8_t data);
uint8_t soft_iic_sccb_read_register(soft_iic_info_struct *soft_iic_obj, const uint8_t register_name);

void soft_iic_write_splicing_array(soft_iic_info_struct *soft_iic_obj, const uint8_t *part1_data, uint32_t part1_len, const uint8_t *part2_data, uint32_t part2_len);

void soft_iic_init(soft_iic_info_struct *soft_iic_obj, uint8_t addr, uint32_t delay, gpio_pin_enum scl_pin, gpio_pin_enum sda_pin);

#endif
