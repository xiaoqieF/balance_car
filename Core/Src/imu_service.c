#include "imu_service.h"
#include "FreeRTOS.h"
#include "task.h"

#define IMU_DATA_READY_FLAG 1U

static osThreadId_t imuTaskHandle;
static IMU_Snapshot imuSnapshot;

static const osThreadAttr_t imuTaskAttributes = {
  .name = "imuTask",
  .stack_size = 1024,
  .priority = osPriorityAboveNormal,
};

static void SetStatus(IMU_Status status)
{
  taskENTER_CRITICAL();
  imuSnapshot.status = status;
  if (status != IMU_STATUS_READY) imuSnapshot.attitude.calibrated = 0U;
  taskEXIT_CRITICAL();
}

static void StartImuTask(void *argument)
{
  MPU6050_RawData sample;
  IMU_Filter filter;
  IMU_Attitude attitude;
  (void)argument;

  IMU_FilterReset(&filter);
  for (;;)
  {
    MPU6050_BusInit();
    if (MPU6050_Init() != HAL_OK)
    {
      SetStatus(IMU_STATUS_INIT_FAILED);
      osDelay(1000U);
      continue;
    }

    SetStatus(IMU_STATUS_READY);
    for (;;)
    {
      uint32_t flags = osThreadFlagsWait(IMU_DATA_READY_FLAG, osFlagsWaitAny, 100U);
      if ((flags & osFlagsError) != 0U)
      {
        SetStatus(IMU_STATUS_INTERRUPT_TIMEOUT);
        break;
      }
      if (MPU6050_ReadRaw(&sample) != HAL_OK)
      {
        SetStatus(IMU_STATUS_READ_FAILED);
        break;
      }
      IMU_FilterUpdate(&filter, &sample, DWT->CYCCNT,
                       HAL_RCC_GetHCLKFreq(), &attitude);
      taskENTER_CRITICAL();
      imuSnapshot.attitude = attitude;
      imuSnapshot.sample_count++;
      taskEXIT_CRITICAL();
    }
    IMU_FilterReset(&filter);
    osDelay(1000U);
  }
}

osStatus_t IMU_ServiceStart(void)
{
  imuTaskHandle = osThreadNew(StartImuTask, NULL, &imuTaskAttributes);
  return imuTaskHandle != NULL ? osOK : osError;
}

void IMU_ServiceNotifyDataReady(void)
{
  if (imuTaskHandle != NULL) (void)osThreadFlagsSet(imuTaskHandle, IMU_DATA_READY_FLAG);
}

void IMU_ServiceGetSnapshot(IMU_Snapshot *snapshot)
{
  if (snapshot == NULL) return;
  taskENTER_CRITICAL();
  *snapshot = imuSnapshot;
  taskEXIT_CRITICAL();
}
