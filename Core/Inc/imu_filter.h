#ifndef IMU_FILTER_H
#define IMU_FILTER_H

#include "mpu6050.h"

typedef struct
{
  float roll_deg;
  float pitch_deg;
  float gyro_x_dps;
  float gyro_y_dps;
  float gyro_z_dps;
  uint8_t calibrated;
} IMU_Attitude;

typedef struct
{
  float gyro_sum[3];
  float gyro_bias[3];
  float roll_deg;
  float pitch_deg;
  uint32_t last_cycles;
  uint16_t calibration_samples;
  uint8_t initialized;
} IMU_Filter;

void IMU_FilterReset(IMU_Filter *filter);
void IMU_FilterUpdate(IMU_Filter *filter, const MPU6050_RawData *sample,
                      uint32_t timestamp_cycles, uint32_t clock_hz,
                      IMU_Attitude *attitude);

#endif
