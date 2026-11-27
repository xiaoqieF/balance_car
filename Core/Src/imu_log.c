#include "imu_log.h"
#include "imu_service.h"
#include <stdio.h>
#include <string.h>

static const osThreadAttr_t imuLogTaskAttributes = {
  .name = "imuLogTask",
  .stack_size = 1024,
  .priority = osPriorityLow,
};

static void ImuPrint(UART_HandleTypeDef *uart, const char *message)
{
  (void)HAL_UART_Transmit(uart, (const uint8_t *)message,
                          (uint16_t)strlen(message), 100U);
}

static void FormatImuValue(char *buffer, size_t size, float value)
{
  long scaled = (long)(value * 100.0f);
  unsigned long magnitude = (unsigned long)(scaled < 0 ? -scaled : scaled);
  (void)snprintf(buffer, size, "%s%lu.%02lu", scaled < 0 ? "-" : "",
                 magnitude / 100U, magnitude % 100U);
}

static void StartImuLogTask(void *argument)
{
  UART_HandleTypeDef *uart = argument;
  char line[160];
  char roll[16], pitch[16], gyroX[16], gyroY[16], gyroZ[16];
  uint32_t previousSamples = 0U;
  IMU_Status previousStatus = IMU_STATUS_STARTING;
  uint32_t lastStatusPrint = 0U;
  for (;;)
  {
    IMU_Snapshot snapshot;
    osDelay(100U);
    IMU_ServiceGetSnapshot(&snapshot);
    if (snapshot.status != previousStatus ||
        ((snapshot.status != IMU_STATUS_STARTING && snapshot.status != IMU_STATUS_READY) &&
         (HAL_GetTick() - lastStatusPrint >= 1000U)))
    {
      previousStatus = snapshot.status;
      lastStatusPrint = HAL_GetTick();
      if (snapshot.status == IMU_STATUS_INIT_FAILED) ImuPrint(uart, "MPU6050 init failed; retrying\r\n");
      if (snapshot.status == IMU_STATUS_READY) ImuPrint(uart, "MPU6050 ready; keep vehicle still for calibration\r\n");
      if (snapshot.status == IMU_STATUS_INTERRUPT_TIMEOUT) ImuPrint(uart, "MPU6050 interrupt timeout; retrying\r\n");
      if (snapshot.status == IMU_STATUS_READ_FAILED) ImuPrint(uart, "MPU6050 read failed; retrying\r\n");
    }
    if (snapshot.sample_count == previousSamples) continue;
    previousSamples = snapshot.sample_count;
    FormatImuValue(roll, sizeof(roll), snapshot.attitude.roll_deg);
    FormatImuValue(pitch, sizeof(pitch), snapshot.attitude.pitch_deg);
    FormatImuValue(gyroX, sizeof(gyroX), snapshot.attitude.gyro_x_dps);
    FormatImuValue(gyroY, sizeof(gyroY), snapshot.attitude.gyro_y_dps);
    FormatImuValue(gyroZ, sizeof(gyroZ), snapshot.attitude.gyro_z_dps);
    (void)snprintf(line, sizeof(line), "imu samples=%lu calibrated=%u roll=%s deg pitch=%s deg gyro=%s,%s,%s deg/s\r\n",
                   (unsigned long)snapshot.sample_count, snapshot.attitude.calibrated,
                   roll, pitch, gyroX, gyroY, gyroZ);
    ImuPrint(uart, line);
  }
}

osStatus_t IMU_LogStart(UART_HandleTypeDef *uart)
{
  if (uart == NULL) return osErrorParameter;
  return osThreadNew(StartImuLogTask, uart, &imuLogTaskAttributes) != NULL ? osOK : osError;
}
