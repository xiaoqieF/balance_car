#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"

typedef struct
{
  int16_t accel_x;
  int16_t accel_y;
  int16_t accel_z;
  int16_t temperature;
  int16_t gyro_x;
  int16_t gyro_y;
  int16_t gyro_z;
} MPU6050_RawData;

void MPU6050_BusInit(void);
HAL_StatusTypeDef MPU6050_Init(void);
HAL_StatusTypeDef MPU6050_ReadRaw(MPU6050_RawData *sample);

#endif
