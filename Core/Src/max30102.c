#include "max30102.h"

/* MAX30102 接在 I2C1 上，句柄由 main.c 生成。 */
extern I2C_HandleTypeDef hi2c1;

HAL_StatusTypeDef max30102_write(uint8_t reg, uint8_t value)
{
  /* 使用 HAL 的寄存器写接口：设备地址、寄存器地址、数据地址、长度。 */
  return HAL_I2C_Mem_Write(&hi2c1, MAX30102_ADDR, reg,
                           I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

HAL_StatusTypeDef max30102_read(uint8_t reg, uint8_t *value)
{
  /* 读取单个寄存器，用于读 ID、FIFO 指针、状态寄存器等。 */
  return HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, reg,
                          I2C_MEMADD_SIZE_8BIT, value, 1, 100);
}

void max30102_init(void)
{
  uint8_t dummy;

  /* 先软复位，让 FIFO 和配置寄存器回到稳定状态。 */
  max30102_write(REG_MODE_CONFIG, 0x40);
  HAL_Delay(100);

  /* 读取一次中断状态寄存器，用来清掉上电后的旧中断标志。 */
  max30102_read(REG_INTR_STATUS_1, &dummy);

  /* 清空 FIFO 读写指针和溢出计数。 */
  max30102_write(REG_FIFO_WR_PTR, 0x00);
  max30102_write(REG_OVF_COUNTER, 0x00);
  max30102_write(REG_FIFO_RD_PTR, 0x00);

  /* 打开 PPG_READY 中断，FIFO 平均 4 点，SpO2 模式，100Hz/411us/18bit。 */
  max30102_write(REG_INTR_ENABLE_1, 0x40);
  max30102_write(REG_FIFO_CONFIG, 0x4F);
  max30102_write(REG_MODE_CONFIG, 0x03);
  max30102_write(REG_SPO2_CONFIG, 0x27);

  /* LED1 是红光，LED2 是红外光，默认电流 0x24。 */
  max30102_write(REG_LED1_PA, 0x24);
  max30102_write(REG_LED2_PA, 0x24);
}

HAL_StatusTypeDef max30102_set_led_current(uint8_t current)
{
  HAL_StatusTypeDef status;

  /* 红光和红外光使用相同电流，便于后面的自适应调光。 */
  status = max30102_write(REG_LED1_PA, current);
  if (status != HAL_OK)
  {
    return status;
  }

  return max30102_write(REG_LED2_PA, current);
}

HAL_StatusTypeDef max30102_read_fifo(uint32_t *red, uint32_t *ir)
{
  uint8_t data[6];
  HAL_StatusTypeDef status;

  /* FIFO 中一组数据共 6 字节：3 字节红光 + 3 字节红外。 */
  status = HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, REG_FIFO_DATA,
                            I2C_MEMADD_SIZE_8BIT, data, 6, 100);
  if (status != HAL_OK)
  {
    return status;
  }

  /* MAX30102 有效数据是 18 bit，所以需要屏蔽高位无效位。 */
  *red = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
  *red &= 0x03FFFF;

  *ir = ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 8) | data[5];
  *ir &= 0x03FFFF;

  return HAL_OK;
}
