#include "imu_filter.h"
#include <math.h>
#include <string.h>

#define CALIBRATION_SAMPLES 400U
#define GYRO_SCALE 65.5f
#define ACCEL_SCALE 16384.0f
#define RAD_TO_DEG 57.2957795f
#define FILTER_TIME_CONSTANT 0.5f

void IMU_FilterReset(IMU_Filter *filter)
{
  memset(filter, 0, sizeof(*filter));
}

void IMU_FilterUpdate(IMU_Filter *filter, const MPU6050_RawData *sample,
                      uint32_t timestamp_cycles, uint32_t clock_hz,
                      IMU_Attitude *attitude)
{
  float accel_x = sample->accel_x / ACCEL_SCALE;
  float accel_y = sample->accel_y / ACCEL_SCALE;
  float accel_z = sample->accel_z / ACCEL_SCALE;
  float gyro[3] = { sample->gyro_x / GYRO_SCALE, sample->gyro_y / GYRO_SCALE,
                    sample->gyro_z / GYRO_SCALE };
  float accel_norm_squared = accel_x * accel_x + accel_y * accel_y + accel_z * accel_z;
  float roll = atan2f(accel_y, accel_z) * RAD_TO_DEG;
  float pitch = atan2f(-accel_x, sqrtf(accel_y * accel_y + accel_z * accel_z)) * RAD_TO_DEG;

  memset(attitude, 0, sizeof(*attitude));
  if (filter->calibration_samples < CALIBRATION_SAMPLES)
  {
    if (accel_norm_squared < 0.81f || accel_norm_squared > 1.21f ||
        fabsf(gyro[0]) > 5.0f || fabsf(gyro[1]) > 5.0f || fabsf(gyro[2]) > 5.0f)
    {
      filter->calibration_samples = 0U;
      memset(filter->gyro_sum, 0, sizeof(filter->gyro_sum));
      return;
    }
    for (unsigned int axis = 0U; axis < 3U; axis++) filter->gyro_sum[axis] += gyro[axis];
    filter->calibration_samples++;
    if (filter->calibration_samples < CALIBRATION_SAMPLES) return;
    for (unsigned int axis = 0U; axis < 3U; axis++)
      filter->gyro_bias[axis] = filter->gyro_sum[axis] / CALIBRATION_SAMPLES;
    filter->roll_deg = roll;
    filter->pitch_deg = pitch;
    filter->last_cycles = timestamp_cycles;
    filter->initialized = 1U;
  }
  else
  {
    float dt = (float)(uint32_t)(timestamp_cycles - filter->last_cycles) / (float)clock_hz;
    filter->last_cycles = timestamp_cycles;
    if (dt <= 0.0f || dt > 0.05f)
    {
      IMU_FilterReset(filter);
      return;
    }
    float alpha = FILTER_TIME_CONSTANT / (FILTER_TIME_CONSTANT + dt);
    filter->roll_deg = alpha * (filter->roll_deg + (gyro[0] - filter->gyro_bias[0]) * dt)
                       + (1.0f - alpha) * roll;
    filter->pitch_deg = alpha * (filter->pitch_deg + (gyro[1] - filter->gyro_bias[1]) * dt)
                        + (1.0f - alpha) * pitch;
  }
  attitude->roll_deg = filter->roll_deg;
  attitude->pitch_deg = filter->pitch_deg;
  attitude->gyro_x_dps = gyro[0] - filter->gyro_bias[0];
  attitude->gyro_y_dps = gyro[1] - filter->gyro_bias[1];
  attitude->gyro_z_dps = gyro[2] - filter->gyro_bias[2];
  attitude->calibrated = filter->initialized;
}
