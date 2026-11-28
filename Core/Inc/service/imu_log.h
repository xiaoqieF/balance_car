#ifndef IMU_LOG_H
#define IMU_LOG_H

#include "cmsis_os.h"
#include "stm32f1xx_hal.h"

osStatus_t IMU_LogStart(UART_HandleTypeDef *uart);

#endif
