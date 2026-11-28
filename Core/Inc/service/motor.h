#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f1xx_hal.h"

#define MOTOR_COMMAND_MAX 1000

HAL_StatusTypeDef Motor_Init(TIM_HandleTypeDef *pwm);
/* A (CN3, CH1/CH2): positive forward, negative backward.
 * B (CN2, CH3/CH4): negative forward, positive backward.
 * Magnitudes are PWM per mille, limited to MOTOR_COMMAND_MAX; zero stops. */
void Motor_SetCommands(int16_t command_a, int16_t command_b);

#endif
