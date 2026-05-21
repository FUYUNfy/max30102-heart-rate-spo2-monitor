#ifndef __OLED_H
#define __OLED_H

#include "main.h"
#include <stdint.h>

/* SSD1306 OLED 分辨率和 I2C 地址。 */
#define OLED_WIDTH          128
#define OLED_HEIGHT         64
#define OLED_I2C_ADDR       (0x3C << 1)

/* OLED 基础控制接口。 */
HAL_StatusTypeDef oled_init(void);
void oled_clear(void);
void oled_update(void);
void oled_set_cursor(uint8_t x, uint8_t y);
void oled_write_char(char ch);
void oled_write_string(const char *str);

/* 显示基础心率/血氧页面。 */
void oled_show_values(uint8_t bpm, uint8_t spo2, uint8_t finger_on);

/* 像素和直线绘制接口，用于绘制 PPG 波形。 */
void oled_draw_pixel(uint8_t x, uint8_t y, uint8_t color);
void oled_draw_line(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t color);

/* 显示心率、血氧、信号质量、报警状态和 PPG 波形。 */
void oled_show_values_wave(uint8_t bpm, uint8_t spo2, uint8_t finger_on, uint8_t quality,
                           uint8_t alarm_on, const int32_t *wave, uint8_t len);

#endif
