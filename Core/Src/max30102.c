#include "max30102.h"

extern I2C_HandleTypeDef hi2c1;

HAL_StatusTypeDef max30102_write(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1, MAX30102_ADDR, reg,
                           I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

HAL_StatusTypeDef max30102_read(uint8_t reg, uint8_t *value)
{
  return HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, reg,
                          I2C_MEMADD_SIZE_8BIT, value, 1, 100);
}

void max30102_init(void)
{
  uint8_t dummy;

  max30102_write(REG_MODE_CONFIG, 0x40);
  HAL_Delay(100);

  max30102_read(REG_INTR_STATUS_1, &dummy);

  max30102_write(REG_FIFO_WR_PTR, 0x00);
  max30102_write(REG_OVF_COUNTER, 0x00);
  max30102_write(REG_FIFO_RD_PTR, 0x00);

  max30102_write(REG_INTR_ENABLE_1, 0x40);
  max30102_write(REG_FIFO_CONFIG, 0x4F);
  max30102_write(REG_MODE_CONFIG, 0x03);
  max30102_write(REG_SPO2_CONFIG, 0x27);
  max30102_write(REG_LED1_PA, 0x24);
  max30102_write(REG_LED2_PA, 0x24);
}

HAL_StatusTypeDef max30102_set_led_current(uint8_t current)
{
  HAL_StatusTypeDef status;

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

  status = HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, REG_FIFO_DATA,
                            I2C_MEMADD_SIZE_8BIT, data, 6, 100);
  if (status != HAL_OK)
  {
    return status;
  }

  *red = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
  *red &= 0x03FFFF;

  *ir = ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 8) | data[5];
  *ir &= 0x03FFFF;

  return HAL_OK;
}
