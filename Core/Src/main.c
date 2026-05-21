/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "max30102.h"
#include "oled.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* MAX30102 LED 电流调节范围，单位是芯片寄存器值。 */
#define MAX30102_LED_DEFAULT     0x24U
#define MAX30102_LED_MIN         0x12U
#define MAX30102_LED_MAX         0x40U

/* 手指检测阈值使用滞回，避免刚放手指时 ON/OFF 来回抖。 */
#define FINGER_IR_ON_THRESHOLD   8000U
#define FINGER_IR_OFF_THRESHOLD  5000U
#define FINGER_ON_CONFIRM        3U
#define FINGER_OFF_CONFIRM       8U

/* PPG 波形幅度评价阈值，用来判断信号质量。 */
#define GOOD_AC_RANGE            120
#define WEAK_AC_RANGE            50

/* 报警阈值：血氧偏低或心率超出范围时闪烁报警 LED。 */
#define SPO2_ALARM_LOW           94U
#define BPM_ALARM_LOW            50U
#define BPM_ALARM_HIGH           120U

/* 外接报警 LED 接在 PA8，当前配置为高电平点亮。 */
#define ALARM_LED_ACTIVE_LOW     0U

/* 运动干扰检测参数：手指刚放上去先等待基线稳定，再启用突变检测。 */
#define MOTION_HOLD_MS           1200U
#define MOTION_STARTUP_GRACE_MS  2500U
#define MOTION_AC_JUMP_MIN       1200
#define MOTION_IR_JUMP           8000U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* MAX30102 原始采样值和芯片 ID。 */
uint32_t red = 0;
uint32_t ir = 0;
uint8_t id = 0;

/* 心率算法状态：DC 基线、上一次 AC、动态阈值和最近心跳时间。 */
int32_t ir_dc = 0;
int32_t prev_ac = 0;
int32_t ac_max = -1000000;
int32_t ac_min = 1000000;
int32_t beat_threshold = 100;
uint32_t last_beat_ms = 0;
uint32_t last_print_ms = 0;
uint32_t last_oled_ms = 0;
uint32_t last_sample_ms = 0;
uint32_t last_finger_ms = 0;
uint16_t sample_count = 0;

/* 对外显示的心率、手指状态和血氧值。 */
uint8_t bpm = 0;
uint8_t finger_on = 0;
uint8_t spo2 = 0;

/* 血氧算法窗口统计值。 */
uint16_t spo2_count = 0;
uint8_t spo2_warmup_windows = 0;
uint32_t red_sum = 0;
uint32_t ir_sum = 0;
uint32_t red_max = 0;
uint32_t ir_max = 0;
uint32_t red_min = 0xFFFFFFFF;
uint32_t ir_min = 0xFFFFFFFF;

/* OLED 波形显示缓存，保存最近 128 个 PPG AC 采样点。 */
int32_t ir_ac_value = 0;
int32_t ppg_wave[128] = {0};
uint8_t ppg_wave_len = 0;
uint8_t ppg_sample_div = 0;

/* 信号质量、报警、自适应 LED 电流和异常恢复统计。 */
int32_t ppg_ac_range = 0;
uint8_t signal_quality = 0;
uint8_t alarm_on = 0;
uint8_t led_current = MAX30102_LED_DEFAULT;
uint32_t last_control_ms = 0;
uint32_t restart_count = 0;
uint32_t fifo_lost_count = 0;

/* 运动干扰和手指检测的状态变量。 */
uint32_t motion_until_ms = 0;
uint32_t prev_ir_sample = 0;
uint8_t finger_on_count = 0;
uint8_t finger_off_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void uart_send(const char *s)
{
  /* 直接用 HAL 发送字符串，比 printf 重定向更简单可靠。 */
  HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void uart_printf(const char *fmt, ...)
{
  char buffer[96];
  va_list args;

  /* 先格式化到小缓冲区，再通过串口发出调试信息。 */
  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  uart_send(buffer);
}

static uint8_t motion_is_active(void)
{
  /* 当前时间小于 motion_until_ms 时，说明仍处在运动冻结期。 */
  return (uint8_t)(HAL_GetTick() < motion_until_ms);
}

static uint8_t motion_can_detect(uint32_t now)
{
  /* 手指刚放上去时基线还没稳定，这段时间不做运动干扰判断。 */
  if (last_finger_ms == 0)
  {
    return 0;
  }
  if (now - last_finger_ms < MOTION_STARTUP_GRACE_MS)
  {
    return 0;
  }
  return (uint8_t)(ppg_ac_range > 0);
}

static void measurement_window_reset(uint32_t ir_sample)
{
  /* 手指状态刚变化时，清空心率/血氧/波形窗口，避免旧数据污染新测量。 */
  bpm = 0;
  spo2 = 0;
  ir_dc = (int32_t)ir_sample;
  prev_ac = 0;
  ac_max = -1000000;
  ac_min = 1000000;
  beat_threshold = 100;
  last_beat_ms = 0;
  sample_count = 0;
  spo2_count = 0;
  spo2_warmup_windows = 0;
  red_sum = 0;
  ir_sum = 0;
  red_max = 0;
  ir_max = 0;
  red_min = 0xFFFFFFFF;
  ir_min = 0xFFFFFFFF;
  ir_ac_value = 0;
  ppg_ac_range = 0;
  signal_quality = 1;
  motion_until_ms = 0;
  prev_ir_sample = ir_sample;
  ppg_wave_len = 0;
  ppg_sample_div = 0;
  memset(ppg_wave, 0, sizeof(ppg_wave));
}

static uint8_t finger_detect_process(uint32_t ir_sample)
{
  uint32_t now = HAL_GetTick();
  uint8_t raw_on;

  /* 已经确认有手指时使用较低的离开阈值，形成滞回。 */
  if (finger_on)
  {
    raw_on = (uint8_t)(ir_sample > FINGER_IR_OFF_THRESHOLD);
  }
  else
  {
    raw_on = (uint8_t)(ir_sample > FINGER_IR_ON_THRESHOLD);
  }

  if (raw_on)
  {
    /* 连续多次达到阈值才确认手指放上，防止偶发噪声误触发。 */
    if (finger_on_count < FINGER_ON_CONFIRM)
    {
      finger_on_count++;
    }
    finger_off_count = 0;
  }
  else
  {
    /* 连续多次低于阈值才确认手指拿开，防止轻微松动导致误清零。 */
    if (finger_off_count < FINGER_OFF_CONFIRM)
    {
      finger_off_count++;
    }
    finger_on_count = 0;
  }

  if (!finger_on && (finger_on_count >= FINGER_ON_CONFIRM))
  {
    /* 刚确认手指放上时，重新开始一次干净的测量。 */
    finger_on = 1;
    last_finger_ms = now;
    measurement_window_reset(ir_sample);
    return 1;
  }
  else if (finger_on && (finger_off_count >= FINGER_OFF_CONFIRM))
  {
    /* 确认手指拿开，主流程会清空显示值和算法状态。 */
    finger_on = 0;
    return 1;
  }

  return 0;
}

static void heart_rate_process(uint32_t ir_sample)
{
  uint32_t now = HAL_GetTick();
  int32_t ac;
  int32_t ac_jump;
  int32_t motion_limit;
  uint32_t ir_jump = 0;

  if (ir_dc == 0)
  {
    /* 第一次进入时直接把当前 IR 当作 DC 初值，避免 AC 一开始过大。 */
    ir_dc = (int32_t)ir_sample;
  }

  /* 一阶低通估计 IR DC 分量，AC 分量用于波形和心跳检测。 */
  ir_dc += ((int32_t)ir_sample - ir_dc) / 16;
  ac = (int32_t)ir_sample - ir_dc;
  ir_ac_value = ac;

  /* 先更新手指状态；如果刚发生状态切换，本轮不继续做心率判断。 */
  if (finger_detect_process(ir_sample))
  {
    return;
  }
  if (!finger_on)
  {
    /* 没有手指时不输出旧心率，并清掉心跳检测窗口。 */
    bpm = 0;
    last_beat_ms = 0;
    last_finger_ms = 0;
    sample_count = 0;
    ac_max = -1000000;
    ac_min = 1000000;
    prev_ac = ac;
    ir_ac_value = 0;
    ppg_ac_range = 0;
    prev_ir_sample = 0;
    motion_until_ms = 0;
    return;
  }

  if (last_finger_ms == 0)
  {
    /* 兼容保护：如果手指时间戳为空，就重新建立起点。 */
    last_finger_ms = now;
    last_beat_ms = 0;
    bpm = 0;
    prev_ac = ac;
    prev_ir_sample = ir_sample;
    return;
  }

  if (motion_can_detect(now))
  {
    /* AC 或原始 IR 突变过大，认为是手指移动/按压力变化。 */
    ac_jump = ac - prev_ac;
    if (ac_jump < 0)
    {
      ac_jump = -ac_jump;
    }

    if (prev_ir_sample != 0)
    {
      ir_jump = (ir_sample > prev_ir_sample) ? (ir_sample - prev_ir_sample) : (prev_ir_sample - ir_sample);
    }

    motion_limit = ppg_ac_range * 4;
    if (motion_limit < MOTION_AC_JUMP_MIN)
    {
      motion_limit = MOTION_AC_JUMP_MIN;
    }

    if ((ac_jump > motion_limit) || (ir_jump > MOTION_IR_JUMP))
    {
      /* 运动冻结期内不更新心率/血氧，避免把抖动当作心跳。 */
      motion_until_ms = now + MOTION_HOLD_MS;
      last_beat_ms = 0;
      sample_count = 0;
      ac_max = -1000000;
      ac_min = 1000000;
    }
  }
  prev_ir_sample = ir_sample;

  if (motion_is_active())
  {
    prev_ac = ac;
    return;
  }

  if (ac > ac_max)
  {
    /* 统计一个短窗口内的 AC 最大/最小值，用来动态调整心跳阈值。 */
    ac_max = ac;
  }
  if (ac < ac_min)
  {
    ac_min = ac;
  }

  sample_count++;
  if (sample_count >= 100)
  {
    /* 每 100 个采样点更新一次动态阈值。 */
    ppg_ac_range = ac_max - ac_min;
    beat_threshold = ppg_ac_range / 6;
    if (beat_threshold < 30)
    {
      beat_threshold = 30;
    }
    ac_max = -1000000;
    ac_min = 1000000;
    sample_count = 0;
  }

  if ((prev_ac <= beat_threshold) && (ac > beat_threshold))
  {
    /* AC 上穿阈值时认为可能出现一次心跳。 */
    uint32_t interval = now - last_beat_ms;

    if ((last_beat_ms != 0) && (interval > 300) && (interval < 1500))
    {
      /* 只接受 40-200 BPM 左右的合理心跳间隔。 */
      uint8_t new_bpm = (uint8_t)(60000 / interval);

      if ((bpm == 0) || ((new_bpm + 30 >= bpm) && (new_bpm <= bpm + 30)))
      {
        /* 心率做轻度平滑，避免显示值一跳一跳。 */
        if (bpm == 0)
        {
          bpm = new_bpm;
        }
        else
        {
          bpm = (uint8_t)((bpm * 2 + new_bpm) / 3);
        }
      }
    }

    last_beat_ms = now;
  }

  prev_ac = ac;
}

static void spo2_process(uint32_t red_sample, uint32_t ir_sample)
{
  if (!finger_on || motion_is_active())
  {
    /* 没有手指或运动干扰时暂停血氧窗口，避免算出假血氧。 */
    if (!finger_on)
    {
      spo2 = 0;
    }
    spo2_count = 0;
    if (!finger_on)
    {
      spo2_warmup_windows = 0;
    }
    red_sum = 0;
    ir_sum = 0;
    red_max = 0;
    ir_max = 0;
    red_min = 0xFFFFFFFF;
    ir_min = 0xFFFFFFFF;
    return;
  }

  red_sum += red_sample;
  ir_sum += ir_sample;

  /* 统计窗口内 red/ir 的 DC 平均值和 AC 峰峰值。 */
  if (red_sample > red_max)
  {
    red_max = red_sample;
  }
  if (ir_sample > ir_max)
  {
    ir_max = ir_sample;
  }
  if (red_sample < red_min)
  {
    red_min = red_sample;
  }
  if (ir_sample < ir_min)
  {
    ir_min = ir_sample;
  }

  spo2_count++;
  if (spo2_count >= 100)
  {
    /* 一个窗口约 1 秒，使用 ratio-of-ratios 近似估算 SpO2。 */
    uint32_t red_dc = red_sum / spo2_count;
    uint32_t ir_dc = ir_sum / spo2_count;
    uint32_t red_ac = red_max - red_min;
    uint32_t ir_ac = ir_max - ir_min;

    if (spo2_warmup_windows < 3)
    {
      /* 前几个窗口只预热，不显示低可信度血氧。 */
      spo2_warmup_windows++;
    }
    else if ((red_dc > 0) && (ir_dc > 0) && (red_ac > 20) && (ir_ac > 20) &&
             ((red_ac * 1000U) / red_dc >= 1U) &&
             ((ir_ac * 1000U) / ir_dc >= 1U))
    {
      uint64_t numerator = (uint64_t)red_ac * ir_dc * 100;
      uint64_t denominator = (uint64_t)ir_ac * red_dc;
      uint32_t r100 = (uint32_t)(numerator / denominator);
      /* 简化标定公式，适合项目展示，不作为医疗测量依据。 */
      int32_t spo2_calc = 110 - (int32_t)((25 * r100) / 100);

      if (spo2_calc > 100)
      {
        spo2_calc = 100;
      }
      if (spo2_calc < 70)
      {
        spo2_calc = 70;
      }

      if (spo2 == 0)
      {
        /* 第一次有效结果直接赋值。 */
        spo2 = (uint8_t)spo2_calc;
      }
      else if (spo2_calc > (int32_t)spo2 + 2)
      {
        /* 大变化时限速，避免血氧显示突然跳动。 */
        spo2 += 1;
      }
      else if (spo2_calc + 2 < (int32_t)spo2)
      {
        spo2 -= 1;
      }
      else
      {
        spo2 = (uint8_t)((spo2 * 2 + (uint8_t)spo2_calc) / 3);
      }
    }

    spo2_count = 0;
    red_sum = 0;
    ir_sum = 0;
    red_max = 0;
    ir_max = 0;
    red_min = 0xFFFFFFFF;
    ir_min = 0xFFFFFFFF;
  }
}

static void waveform_process(void)
{
  /* 原始采样约 100Hz，OLED 波形每 2 个点取一次，显示约 50Hz。 */
  ppg_sample_div++;
  if (ppg_sample_div < 2)
  {
    return;
  }
  ppg_sample_div = 0;

  if (!finger_on)
  {
    /* 没手指时清空波形，OLED 显示 NO SIGNAL。 */
    ppg_wave_len = 0;
    memset(ppg_wave, 0, sizeof(ppg_wave));
    return;
  }
  if (motion_is_active())
  {
    /* 运动期间不把尖峰塞进波形缓存。 */
    return;
  }

  if (ppg_wave_len < 128)
  {
    /* 缓存未满时直接追加。 */
    ppg_wave[ppg_wave_len++] = ir_ac_value;
  }
  else
  {
    /* 缓存满后左移滚动，形成实时波形。 */
    memmove(&ppg_wave[0], &ppg_wave[1], sizeof(ppg_wave) - sizeof(ppg_wave[0]));
    ppg_wave[127] = ir_ac_value;
  }
}

static void signal_quality_process(void)
{
  /* 0=无信号，1=弱/稳定中，2=质量较好。 */
  if (!finger_on)
  {
    signal_quality = 0;
    return;
  }
  if (motion_is_active())
  {
    signal_quality = 1;
    return;
  }

  if ((ppg_ac_range >= GOOD_AC_RANGE) && (bpm > 0) && (spo2 > 0))
  {
    signal_quality = 2;
  }
  else if (ppg_ac_range >= WEAK_AC_RANGE)
  {
    signal_quality = 1;
  }
  else
  {
    signal_quality = 1;
  }
}

static void adaptive_led_process(void)
{
  uint32_t now = HAL_GetTick();

  /* LED 电流每 1 秒最多调整一次，避免光强来回震荡。 */
  if (now - last_control_ms < 1000)
  {
    return;
  }
  last_control_ms = now;

  if (!finger_on)
  {
    /* 没手指时恢复默认电流。 */
    if (led_current != MAX30102_LED_DEFAULT)
    {
      led_current = MAX30102_LED_DEFAULT;
      max30102_set_led_current(led_current);
    }
    return;
  }
  if (motion_is_active())
  {
    return;
  }

  if ((ir > 240000U) && (led_current > MAX30102_LED_MIN))
  {
    /* IR 太强说明可能接近饱和，降低 LED 电流。 */
    led_current -= 2;
    max30102_set_led_current(led_current);
  }
  else if ((ir < 50000U) && (led_current < MAX30102_LED_MAX))
  {
    /* IR 太弱说明信号不足，适当提高 LED 电流。 */
    led_current += 2;
    max30102_set_led_current(led_current);
  }
}

static void alarm_led_set(uint8_t on)
{
  /* 兼容高电平点亮和低电平点亮两种 LED 接法。 */
#if ALARM_LED_ACTIVE_LOW
  HAL_GPIO_WritePin(ALARM_LED_GPIO_Port, ALARM_LED_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
  HAL_GPIO_WritePin(ALARM_LED_GPIO_Port, ALARM_LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

static void alarm_led_self_test(void)
{
  /* 开机闪 3 下，确认报警 LED 引脚和极性是否正确。 */
  for (uint8_t i = 0; i < 3; i++)
  {
    alarm_led_set(1);
    HAL_Delay(120);
    alarm_led_set(0);
    HAL_Delay(120);
  }
}

static void alarm_process(void)
{
  static uint32_t last_blink_ms = 0;
  static uint8_t blink_state = 0;
  uint32_t now = HAL_GetTick();

  alarm_on = 0;
  if (motion_is_active())
  {
    /* 运动干扰时也闪灯，提示当前数据不稳定。 */
    alarm_on = 1;
  }
  else if (finger_on)
  {
    if (((spo2 > 0) && (spo2 < SPO2_ALARM_LOW)) ||
        ((bpm > 0) && ((bpm < BPM_ALARM_LOW) || (bpm > BPM_ALARM_HIGH))))
    {
      /* 血氧偏低或心率超出范围时触发报警。 */
      alarm_on = 1;
    }
  }

  if (!alarm_on)
  {
    blink_state = 0;
    alarm_led_set(0);
    return;
  }

  if (now - last_blink_ms >= 250)
  {
    /* 250ms 翻转一次，形成 2Hz 左右的闪烁。 */
    last_blink_ms = now;
    blink_state = !blink_state;
    alarm_led_set(blink_state);
  }
}

static void signal_reset(void)
{
  /* 传感器重启、长时间无采样等情况调用，清空所有算法和显示状态。 */
  bpm = 0;
  spo2 = 0;
  finger_on = 0;
  ir_dc = 0;
  prev_ac = 0;
  ac_max = -1000000;
  ac_min = 1000000;
  beat_threshold = 100;
  last_beat_ms = 0;
  last_finger_ms = 0;
  sample_count = 0;
  spo2_count = 0;
  spo2_warmup_windows = 0;
  red_sum = 0;
  ir_sum = 0;
  red_max = 0;
  ir_max = 0;
  red_min = 0xFFFFFFFF;
  ir_min = 0xFFFFFFFF;
  ir_ac_value = 0;
  ppg_ac_range = 0;
  signal_quality = 0;
  alarm_on = 0;
  motion_until_ms = 0;
  prev_ir_sample = 0;
  finger_on_count = 0;
  finger_off_count = 0;
  ppg_wave_len = 0;
  ppg_sample_div = 0;
  memset(ppg_wave, 0, sizeof(ppg_wave));
  alarm_led_set(0);
}

static uint8_t max30102_samples_available(void)
{
  uint8_t wr = 0;
  uint8_t rd = 0;
  uint8_t ovf = 0;

  if (max30102_read(REG_FIFO_WR_PTR, &wr) != HAL_OK)
  {
    /* I2C 读取失败时按无数据处理，主循环会触发重启恢复。 */
    return 0;
  }
  if (max30102_read(REG_FIFO_RD_PTR, &rd) != HAL_OK)
  {
    return 0;
  }
  if ((max30102_read(REG_OVF_COUNTER, &ovf) == HAL_OK) && ((ovf & 0x1F) != 0))
  {
    /* 记录 FIFO 溢出次数，便于串口调试采样是否丢失。 */
    fifo_lost_count += (ovf & 0x1F);
    max30102_write(REG_OVF_COUNTER, 0x00);
  }

  wr &= 0x1F;
  rd &= 0x1F;
  /* FIFO 深度是 32，写指针和读指针都按 0-31 循环。 */
  if (wr >= rd)
  {
    return (uint8_t)(wr - rd);
  }
  return (uint8_t)(32 + wr - rd);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(100);
  uart_send("BOOT\r\n");

  /* OLED 上电自检显示，确认 I2C2 和屏幕工作正常。 */
  if (oled_init() == HAL_OK)
  {
    oled_clear();
    oled_set_cursor(0, 0);
    oled_write_string("MAX30102");
    oled_set_cursor(0, 2);
    oled_write_string("OLED OK");
    oled_update();
  }

  /* 读取 MAX30102 ID，正常应为 0x15。 */
  max30102_read(REG_PART_ID, &id);
  uart_printf("MAX30102 ID=0x%02X\r\n", id);

  /* 初始化传感器并设置当前 LED 电流。 */
  max30102_init();
  max30102_set_led_current(led_current);

  /* 报警灯开机闪烁自检，确认 PA8 LED 能被控制。 */
  alarm_led_self_test();
  last_sample_ms = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (max30102_samples_available() > 0)
    {
      /* FIFO 中有新样本时读取 red/ir，并依次更新算法、波形和显示状态。 */
      if (max30102_read_fifo(&red, &ir) == HAL_OK)
      {
        last_sample_ms = HAL_GetTick();
        heart_rate_process(ir);
        spo2_process(red, ir);
        signal_quality_process();
        adaptive_led_process();
        waveform_process();
        alarm_process();
        if (HAL_GetTick() - last_print_ms >= 500)
        {
          /* 串口每 500ms 打印一次状态，便于调试阈值和算法稳定性。 */
          uart_printf("red=%lu ir=%lu bpm=%u spo2=%u finger=%u q=%u motion=%u alarm=%u led=0x%02X lost=%lu\r\n",
                      red, ir, bpm, spo2, finger_on, signal_quality, motion_is_active(), alarm_on,
                      led_current, fifo_lost_count);
          last_print_ms = HAL_GetTick();
        }
      }
    }
    else if (HAL_GetTick() - last_sample_ms > 1000)
    {
      /* 超过 1 秒没有采样，认为 MAX30102/FIFO 状态异常，重新初始化恢复。 */
      signal_reset();
      max30102_init();
      max30102_set_led_current(led_current);
      restart_count++;
      last_sample_ms = HAL_GetTick();
      uart_printf("MAX30102 restart %lu\r\n", restart_count);
    }
    alarm_process();

    if (HAL_GetTick() - last_oled_ms >= 200)
    {
      /* OLED 约 5Hz 刷新，既够流畅，也不会长时间占用 I2C。 */
      oled_show_values_wave(bpm, spo2, finger_on, signal_quality, alarm_on, ppg_wave, ppg_wave_len);
      last_oled_ms = HAL_GetTick();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ALARM_LED_GPIO_Port, ALARM_LED_Pin,
                    ALARM_LED_ACTIVE_LOW ? GPIO_PIN_SET : GPIO_PIN_RESET);

  /*Configure GPIO pin : ALARM_LED_Pin */
  GPIO_InitStruct.Pin = ALARM_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ALARM_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PC11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
