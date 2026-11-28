#include "imu_log.h"
#include "imu_service.h"
#include "balance_service.h"
#include <string.h>

#define VOFA_INTERVAL_TICKS 20U
#define VOFA_CHANNELS 16U

static const osThreadAttr_t imuLogTaskAttributes = {
  .name = "imuLogTask",
  .stack_size = 1024,
  .priority = osPriorityLow,
};

static void StartImuLogTask(void *argument)
{
  UART_HandleTypeDef *uart = argument;
  uint32_t next_tick = osKernelGetTickCount();
  uint32_t send_errors = 0U;
  for (;;)
  {
    IMU_Snapshot imu;
    BalanceSnapshot balance;
    float channels[VOFA_CHANNELS];
    uint8_t frame[sizeof(channels) + 4U];
    static const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7fU};

    next_tick += VOFA_INTERVAL_TICKS;
    osDelayUntil(next_tick);
    IMU_ServiceGetSnapshot(&imu);
    BalanceService_GetSnapshot(&balance);
    channels[0] = imu.attitude.roll_deg;
    channels[1] = imu.attitude.gyro_x_dps;
    channels[2] = balance.control_output;
    channels[3] = (float)balance.command_a;
    channels[4] = (float)balance.command_b;
    channels[5] = (float)balance.delta_a;
    channels[6] = (float)balance.delta_b;
    channels[7] = (float)balance.interval_ms;
    channels[8] = (float)balance.status;
    channels[9] = (float)imu.status;
    channels[10] = balance.speed_a;
    channels[11] = balance.speed_b;
    channels[12] = balance.speed_filtered;
    channels[13] = balance.target_speed;
    channels[14] = balance.target_angle;
    channels[15] = (float)send_errors;
    memcpy(frame, channels, sizeof(channels));
    memcpy(frame + sizeof(channels), tail, sizeof(tail));
    if (HAL_UART_Transmit(uart, frame, sizeof(frame), 30U) != HAL_OK) send_errors++;
    if ((int32_t)(osKernelGetTickCount() - next_tick) >= (int32_t)VOFA_INTERVAL_TICKS)
      next_tick = osKernelGetTickCount();
  }
}

osStatus_t IMU_LogStart(UART_HandleTypeDef *uart)
{
  if (uart == NULL) return osErrorParameter;
  return osThreadNew(StartImuLogTask, uart, &imuLogTaskAttributes) != NULL ? osOK : osError;
}
