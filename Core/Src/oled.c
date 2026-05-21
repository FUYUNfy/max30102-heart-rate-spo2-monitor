#include "oled.h"
#include <stdio.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c2;

/* OLED 显存缓冲区：SSD1306 是按页组织的，1 字节对应竖向 8 个像素。 */
static uint8_t oled_buffer[OLED_WIDTH * OLED_HEIGHT / 8];
static uint8_t cursor_x;
static uint8_t cursor_y;

/* 5x7 数字字模。 */
static const uint8_t digit_font[10][5] = {
  {0x3E, 0x51, 0x49, 0x45, 0x3E},
  {0x00, 0x42, 0x7F, 0x40, 0x00},
  {0x42, 0x61, 0x51, 0x49, 0x46},
  {0x21, 0x41, 0x45, 0x4B, 0x31},
  {0x18, 0x14, 0x12, 0x7F, 0x10},
  {0x27, 0x45, 0x45, 0x45, 0x39},
  {0x3C, 0x4A, 0x49, 0x49, 0x30},
  {0x01, 0x71, 0x09, 0x05, 0x03},
  {0x36, 0x49, 0x49, 0x49, 0x36},
  {0x06, 0x49, 0x49, 0x29, 0x1E}
};

/* 5x7 英文字母字模。 */
static const uint8_t letter_font[26][5] = {
  {0x7E, 0x11, 0x11, 0x11, 0x7E},
  {0x7F, 0x49, 0x49, 0x49, 0x36},
  {0x3E, 0x41, 0x41, 0x41, 0x22},
  {0x7F, 0x41, 0x41, 0x22, 0x1C},
  {0x7F, 0x49, 0x49, 0x49, 0x41},
  {0x7F, 0x09, 0x09, 0x09, 0x01},
  {0x3E, 0x41, 0x49, 0x49, 0x7A},
  {0x7F, 0x08, 0x08, 0x08, 0x7F},
  {0x00, 0x41, 0x7F, 0x41, 0x00},
  {0x20, 0x40, 0x41, 0x3F, 0x01},
  {0x7F, 0x08, 0x14, 0x22, 0x41},
  {0x7F, 0x40, 0x40, 0x40, 0x40},
  {0x7F, 0x02, 0x0C, 0x02, 0x7F},
  {0x7F, 0x04, 0x08, 0x10, 0x7F},
  {0x3E, 0x41, 0x41, 0x41, 0x3E},
  {0x7F, 0x09, 0x09, 0x09, 0x06},
  {0x3E, 0x41, 0x51, 0x21, 0x5E},
  {0x7F, 0x09, 0x19, 0x29, 0x46},
  {0x46, 0x49, 0x49, 0x49, 0x31},
  {0x01, 0x01, 0x7F, 0x01, 0x01},
  {0x3F, 0x40, 0x40, 0x40, 0x3F},
  {0x1F, 0x20, 0x40, 0x20, 0x1F},
  {0x3F, 0x40, 0x38, 0x40, 0x3F},
  {0x63, 0x14, 0x08, 0x14, 0x63},
  {0x07, 0x08, 0x70, 0x08, 0x07},
  {0x61, 0x51, 0x49, 0x45, 0x43}
};

static HAL_StatusTypeDef oled_write_command(uint8_t cmd)
{
  /* 控制字节 0x00 表示后面跟的是命令。 */
  uint8_t data[2] = {0x00, cmd};
  return HAL_I2C_Master_Transmit(&hi2c2, OLED_I2C_ADDR, data, 2, 100);
}

static const uint8_t *oled_get_glyph(char ch)
{
  /* 常用符号字模；没有定义的字符默认显示为空格。 */
  static const uint8_t space[5] = {0, 0, 0, 0, 0};
  static const uint8_t colon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};
  static const uint8_t percent[5] = {0x62, 0x64, 0x08, 0x13, 0x23};
  static const uint8_t dash[5] = {0x08, 0x08, 0x08, 0x08, 0x08};

  if ((ch >= '0') && (ch <= '9'))
  {
    return digit_font[ch - '0'];
  }
  if ((ch >= 'A') && (ch <= 'Z'))
  {
    return letter_font[ch - 'A'];
  }
  if ((ch >= 'a') && (ch <= 'z'))
  {
    return letter_font[ch - 'a'];
  }
  if (ch == ':')
  {
    return colon;
  }
  if (ch == '%')
  {
    return percent;
  }
  if (ch == '-')
  {
    return dash;
  }
  return space;
}

HAL_StatusTypeDef oled_init(void)
{
  HAL_Delay(100);

  /* SSD1306 初始化序列：寻址模式、扫描方向、对比度、电荷泵等。 */
  if (oled_write_command(0xAE) != HAL_OK) return HAL_ERROR;
  oled_write_command(0x20);
  oled_write_command(0x00);
  oled_write_command(0xB0);
  oled_write_command(0xC8);
  oled_write_command(0x00);
  oled_write_command(0x10);
  oled_write_command(0x40);
  oled_write_command(0x81);
  oled_write_command(0x7F);
  oled_write_command(0xA1);
  oled_write_command(0xA6);
  oled_write_command(0xA8);
  oled_write_command(0x3F);
  oled_write_command(0xA4);
  oled_write_command(0xD3);
  oled_write_command(0x00);
  oled_write_command(0xD5);
  oled_write_command(0x80);
  oled_write_command(0xD9);
  oled_write_command(0xF1);
  oled_write_command(0xDA);
  oled_write_command(0x12);
  oled_write_command(0xDB);
  oled_write_command(0x40);
  oled_write_command(0x8D);
  oled_write_command(0x14);
  oled_write_command(0xAF);

  oled_clear();
  oled_update();
  return HAL_OK;
}

void oled_clear(void)
{
  /* 清空本地显存，真正显示到屏幕需要再调用 oled_update。 */
  memset(oled_buffer, 0, sizeof(oled_buffer));
  cursor_x = 0;
  cursor_y = 0;
}

void oled_update(void)
{
  uint8_t data[OLED_WIDTH + 1];
  data[0] = 0x40;

  /* 逐页把本地显存刷新到 OLED。 */
  for (uint8_t page = 0; page < 8; page++)
  {
    oled_write_command(0xB0 + page);
    oled_write_command(0x00);
    oled_write_command(0x10);
    memcpy(&data[1], &oled_buffer[OLED_WIDTH * page], OLED_WIDTH);
    HAL_I2C_Master_Transmit(&hi2c2, OLED_I2C_ADDR, data, sizeof(data), 100);
  }
}

void oled_set_cursor(uint8_t x, uint8_t y)
{
  /* y 是页坐标，1 页高度是 8 像素。 */
  cursor_x = x;
  cursor_y = y;
}

void oled_write_char(char ch)
{
  const uint8_t *glyph = oled_get_glyph(ch);

  /* 超出屏幕边界时直接丢弃，避免写越界。 */
  if ((cursor_x + 6 > OLED_WIDTH) || (cursor_y >= 8))
  {
    return;
  }

  for (uint8_t i = 0; i < 5; i++)
  {
    oled_buffer[cursor_y * OLED_WIDTH + cursor_x + i] = glyph[i];
  }
  oled_buffer[cursor_y * OLED_WIDTH + cursor_x + 5] = 0x00;
  cursor_x += 6;
}

void oled_write_string(const char *str)
{
  while (*str)
  {
    oled_write_char(*str++);
  }
}

void oled_draw_pixel(uint8_t x, uint8_t y, uint8_t color)
{
  /* 根据像素坐标找到所在页和页内 bit。 */
  if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT))
  {
    return;
  }

  if (color)
  {
    oled_buffer[x + (y / 8) * OLED_WIDTH] |= (uint8_t)(1 << (y % 8));
  }
  else
  {
    oled_buffer[x + (y / 8) * OLED_WIDTH] &= (uint8_t)~(1 << (y % 8));
  }
}

void oled_draw_line(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t color)
{
  /* Bresenham 直线算法，用整数计算连接波形点。 */
  int16_t dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
  int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t dy = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
  int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = dx + dy;

  while (1)
  {
    oled_draw_pixel(x0, y0, color);
    if ((x0 == x1) && (y0 == y1))
    {
      break;
    }

    int16_t e2 = 2 * err;
    if (e2 >= dy)
    {
      err += dy;
      x0 = (uint8_t)((int16_t)x0 + sx);
    }
    if (e2 <= dx)
    {
      err += dx;
      y0 = (uint8_t)((int16_t)y0 + sy);
    }
  }
}

void oled_show_values(uint8_t bpm, uint8_t spo2, uint8_t finger_on)
{
  char line[22];

  /* 简单数值页面，保留给不需要波形显示的场景。 */
  oled_clear();
  oled_set_cursor(0, 0);
  oled_write_string("MAX30102");

  oled_set_cursor(0, 2);
  if (finger_on)
  {
    snprintf(line, sizeof(line), "HR:%3u BPM", bpm);
  }
  else
  {
    snprintf(line, sizeof(line), "HR:--- BPM");
  }
  oled_write_string(line);

  oled_set_cursor(0, 4);
  if (finger_on && (spo2 > 0))
  {
    snprintf(line, sizeof(line), "SPO2:%3u%%", spo2);
  }
  else
  {
    snprintf(line, sizeof(line), "SPO2:---%%");
  }
  oled_write_string(line);

  oled_set_cursor(0, 6);
  oled_write_string(finger_on ? "FINGER:ON" : "FINGER:OFF");
  oled_update();
}

void oled_show_values_wave(uint8_t bpm, uint8_t spo2, uint8_t finger_on, uint8_t quality,
                           uint8_t alarm_on, const int32_t *wave, uint8_t len)
{
  char line[22];
  const char *quality_text = "NONE";
  int32_t min_v = 0;
  int32_t max_v = 0;
  int32_t range;
  uint8_t prev_y = 44;
  uint8_t have_prev = 0;

  /* 顶部显示数值，中间显示质量/报警，下方显示 PPG 波形。 */
  oled_clear();

  oled_set_cursor(0, 0);
  if (finger_on && (spo2 > 0))
  {
    snprintf(line, sizeof(line), "HR:%3u  O2:%3u%%", bpm, spo2);
  }
  else if (finger_on)
  {
    snprintf(line, sizeof(line), "HR:%3u  O2:---%%", bpm);
  }
  else
  {
    snprintf(line, sizeof(line), "HR:---  O2:---%%");
  }
  oled_write_string(line);

  oled_set_cursor(0, 1);
  if (quality >= 2)
  {
    quality_text = "GOOD";
  }
  else if (quality == 1)
  {
    quality_text = "WEAK";
  }
  snprintf(line, sizeof(line), "Q:%s %s", quality_text, alarm_on ? "ALM" : "OK");
  oled_write_string(line);

  for (uint8_t x = 0; x < OLED_WIDTH; x++)
  {
    /* 分隔线，把文字区和波形区隔开。 */
    oled_draw_pixel(x, 23, 1);
  }

  if (!finger_on || (wave == NULL) || (len == 0))
  {
    oled_set_cursor(18, 5);
    oled_write_string("NO SIGNAL");
    oled_update();
    return;
  }

  min_v = wave[0];
  max_v = wave[0];
  /* 动态寻找波形最小值/最大值，让不同幅度都能铺满显示区域。 */
  for (uint8_t i = 1; i < len; i++)
  {
    if (wave[i] < min_v)
    {
      min_v = wave[i];
    }
    if (wave[i] > max_v)
    {
      max_v = wave[i];
    }
  }

  range = max_v - min_v;
  if (range < 20)
  {
    range = 20;
  }

  for (uint8_t i = 0; (i < len) && (i < OLED_WIDTH); i++)
  {
    /* 把采样值按 min/max 映射到 OLED 下半屏的 y 坐标。 */
    uint8_t x = (uint8_t)(OLED_WIDTH - len + i);
    uint8_t y = (uint8_t)(62 - (((wave[i] - min_v) * 36) / range));

    if (y < 25)
    {
      y = 25;
    }
    if (y > 62)
    {
      y = 62;
    }

    if (have_prev)
    {
      oled_draw_line((uint8_t)(x - 1), prev_y, x, y, 1);
    }
    else
    {
      oled_draw_pixel(x, y, 1);
      have_prev = 1;
    }
    prev_y = y;
  }

  oled_update();
}
