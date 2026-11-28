#include "mpu6050.h"

static uint8_t deviceAddress;
static uint32_t cyclesPerUs;

static void delay_us(uint32_t microseconds)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t cycles = cyclesPerUs * microseconds;
  while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
}

static void sda(GPIO_PinState state)
{
  HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, state);
}

static void scl_low(void)
{
  HAL_GPIO_WritePin(IMU_SCL_GPIO_Port, IMU_SCL_Pin, GPIO_PIN_RESET);
}

static HAL_StatusTypeDef scl_high(void)
{
  uint32_t start;
  HAL_GPIO_WritePin(IMU_SCL_GPIO_Port, IMU_SCL_Pin, GPIO_PIN_SET);
  start = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(IMU_SCL_GPIO_Port, IMU_SCL_Pin) == GPIO_PIN_RESET)
  {
    if ((uint32_t)(DWT->CYCCNT - start) >= cyclesPerUs * 1000U)
    {
      return HAL_TIMEOUT;
    }
  }
  return HAL_OK;
}

static HAL_StatusTypeDef start(void)
{
  sda(GPIO_PIN_SET);
  delay_us(5U);
  if (scl_high() != HAL_OK) return HAL_TIMEOUT;
  delay_us(5U);
  if (HAL_GPIO_ReadPin(IMU_SDA_GPIO_Port, IMU_SDA_Pin) == GPIO_PIN_RESET)
    return HAL_ERROR;
  sda(GPIO_PIN_RESET);
  delay_us(5U);
  scl_low();
  return HAL_OK;
}

static void stop(void)
{
  sda(GPIO_PIN_RESET);
  delay_us(5U);
  (void)scl_high();
  delay_us(5U);
  sda(GPIO_PIN_SET);
  delay_us(5U);
}

static HAL_StatusTypeDef write_byte(uint8_t value)
{
  for (uint8_t bit = 0U; bit < 8U; bit++)
  {
    sda((value & 0x80U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    delay_us(5U);
    if (scl_high() != HAL_OK) return HAL_TIMEOUT;
    delay_us(5U);
    scl_low();
    value <<= 1;
  }
  sda(GPIO_PIN_SET);
  delay_us(5U);
  if (scl_high() != HAL_OK) return HAL_TIMEOUT;
  delay_us(5U);
  GPIO_PinState ack = HAL_GPIO_ReadPin(IMU_SDA_GPIO_Port, IMU_SDA_Pin);
  scl_low();
  return (ack == GPIO_PIN_RESET) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef read_byte(uint8_t *value, uint8_t ack)
{
  uint8_t result = 0U;
  sda(GPIO_PIN_SET);
  for (uint8_t bit = 0U; bit < 8U; bit++)
  {
    result <<= 1;
    delay_us(5U);
    if (scl_high() != HAL_OK) return HAL_TIMEOUT;
    delay_us(5U);
    if (HAL_GPIO_ReadPin(IMU_SDA_GPIO_Port, IMU_SDA_Pin) == GPIO_PIN_SET)
      result |= 1U;
    scl_low();
  }
  sda(ack ? GPIO_PIN_RESET : GPIO_PIN_SET);
  delay_us(5U);
  if (scl_high() != HAL_OK) return HAL_TIMEOUT;
  delay_us(5U);
  scl_low();
  sda(GPIO_PIN_SET);
  *value = result;
  return HAL_OK;
}

static HAL_StatusTypeDef write_reg(uint8_t reg, uint8_t value)
{
  HAL_StatusTypeDef status = start();
  if (status == HAL_OK) status = write_byte((uint8_t)(deviceAddress << 1));
  if (status == HAL_OK) status = write_byte(reg);
  if (status == HAL_OK) status = write_byte(value);
  stop();
  return status;
}

static HAL_StatusTypeDef read_regs(uint8_t reg, uint8_t *buffer, uint8_t length)
{
  HAL_StatusTypeDef status = start();
  if (status == HAL_OK) status = write_byte((uint8_t)(deviceAddress << 1));
  if (status == HAL_OK) status = write_byte(reg);
  if (status == HAL_OK) status = start();
  if (status == HAL_OK) status = write_byte((uint8_t)((deviceAddress << 1) | 1U));
  for (uint8_t index = 0U; (index < length) && (status == HAL_OK); index++)
    status = read_byte(&buffer[index], (uint8_t)(index + 1U < length));
  stop();
  return status;
}

void MPU6050_BusInit(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cyclesPerUs = HAL_RCC_GetHCLKFreq() / 1000000U;
  sda(GPIO_PIN_SET);
  for (uint8_t pulse = 0U; pulse < 9U; pulse++)
  {
    if (HAL_GPIO_ReadPin(IMU_SDA_GPIO_Port, IMU_SDA_Pin) == GPIO_PIN_SET) break;
    scl_low();
    delay_us(5U);
    if (scl_high() != HAL_OK) return;
    delay_us(5U);
  }
  stop();
}

HAL_StatusTypeDef MPU6050_Init(void)
{
  uint8_t identity = 0U;
  HAL_Delay(100U);
  deviceAddress = 0x68U;
  if (read_regs(0x75U, &identity, 1U) != HAL_OK || identity != 0x68U)
  {
    deviceAddress = 0x69U;
    if (read_regs(0x75U, &identity, 1U) != HAL_OK || identity != 0x68U)
      return HAL_ERROR;
  }
  if (write_reg(0x6BU, 0x01U) != HAL_OK) return HAL_ERROR;
  HAL_Delay(50U);
  if (write_reg(0x1AU, 0x03U) != HAL_OK) return HAL_ERROR;
  if (write_reg(0x19U, 0x04U) != HAL_OK) return HAL_ERROR;
  if (write_reg(0x1BU, 0x08U) != HAL_OK) return HAL_ERROR;
  if (write_reg(0x1CU, 0x00U) != HAL_OK) return HAL_ERROR;
  if (write_reg(0x37U, 0x00U) != HAL_OK) return HAL_ERROR;
  return write_reg(0x38U, 0x01U);
}

static int16_t signed_word(const uint8_t *data)
{
  return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

HAL_StatusTypeDef MPU6050_ReadRaw(MPU6050_RawData *sample)
{
  uint8_t data[14];
  if (sample == NULL || read_regs(0x3BU, data, sizeof(data)) != HAL_OK)
    return HAL_ERROR;
  sample->accel_x = signed_word(&data[0]);
  sample->accel_y = signed_word(&data[2]);
  sample->accel_z = signed_word(&data[4]);
  sample->temperature = signed_word(&data[6]);
  sample->gyro_x = signed_word(&data[8]);
  sample->gyro_y = signed_word(&data[10]);
  sample->gyro_z = signed_word(&data[12]);
  return HAL_OK;
}
