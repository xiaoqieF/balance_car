#ifndef BLUETOOTH_PID_H
#define BLUETOOTH_PID_H

#include "cmsis_os.h"
#include "stm32f1xx_hal.h"

osStatus_t BluetoothPid_Start(UART_HandleTypeDef *uart);

#endif
