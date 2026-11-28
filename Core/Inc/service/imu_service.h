#ifndef IMU_SERVICE_H
#define IMU_SERVICE_H

#include "imu_filter.h"
#include "cmsis_os.h"

typedef enum
{
  IMU_STATUS_STARTING,
  IMU_STATUS_INIT_FAILED,
  IMU_STATUS_READY,
  IMU_STATUS_INTERRUPT_TIMEOUT,
  IMU_STATUS_READ_FAILED
} IMU_Status;

typedef struct
{
  IMU_Attitude attitude;
  uint32_t sample_count;
  IMU_Status status;
} IMU_Snapshot;

osStatus_t IMU_ServiceStart(void);
void IMU_ServiceNotifyDataReady(void);
void IMU_ServiceGetSnapshot(IMU_Snapshot *snapshot);

#endif
