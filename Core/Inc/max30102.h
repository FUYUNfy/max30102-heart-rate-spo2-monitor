#ifndef __MAX30102_H
#define __MAX30102_H

#include "main.h"
#include <stdint.h>

/* MAX30102 的 7 位 I2C 地址是 0x57，HAL 接口需要左移 1 位。 */
#define MAX30102_ADDR        (0x57 << 1)

/* MAX30102 常用寄存器地址。 */
#define REG_INTR_STATUS_1    0x00
#define REG_INTR_ENABLE_1    0x02
#define REG_FIFO_WR_PTR      0x04
#define REG_OVF_COUNTER      0x05
#define REG_FIFO_RD_PTR      0x06
#define REG_FIFO_DATA        0x07
#define REG_FIFO_CONFIG      0x08
#define REG_MODE_CONFIG      0x09
#define REG_SPO2_CONFIG      0x0A
#define REG_LED1_PA          0x0C
#define REG_LED2_PA          0x0D
#define REG_PART_ID          0xFF

/* 写 1 个 MAX30102 寄存器。 */
HAL_StatusTypeDef max30102_write(uint8_t reg, uint8_t value);

/* 读 1 个 MAX30102 寄存器。 */
HAL_StatusTypeDef max30102_read(uint8_t reg, uint8_t *value);

/* 初始化 MAX30102 的 FIFO、采样模式、采样率、LED 电流等参数。 */
void max30102_init(void);

/* 同时设置红光 LED 和红外 LED 的发光电流。 */
HAL_StatusTypeDef max30102_set_led_current(uint8_t current);

/* 从 FIFO 读取一组 red/ir 原始采样值。 */
HAL_StatusTypeDef max30102_read_fifo(uint32_t *red, uint32_t *ir);

#endif
