#include "motor.h"

static TIM_HandleTypeDef *motorPwm;

static void SetMotor(uint32_t first, uint32_t second, int16_t command)
{
  int32_t limited = command;
  uint32_t magnitude;
  uint32_t pulse;
  if (limited > MOTOR_COMMAND_MAX) limited = MOTOR_COMMAND_MAX;
  if (limited < -MOTOR_COMMAND_MAX) limited = -MOTOR_COMMAND_MAX;
  magnitude = (uint32_t)(limited < 0 ? -limited : limited);
  pulse = magnitude * (__HAL_TIM_GET_AUTORELOAD(motorPwm) + 1U) / MOTOR_COMMAND_MAX;
  __HAL_TIM_SET_COMPARE(motorPwm, first, 0U);
  __HAL_TIM_SET_COMPARE(motorPwm, second, 0U);
  if (limited > 0) __HAL_TIM_SET_COMPARE(motorPwm, first, pulse);
  if (limited < 0) __HAL_TIM_SET_COMPARE(motorPwm, second, pulse);
}

void Motor_SetCommands(int16_t command_a, int16_t command_b)
{
  if (motorPwm == NULL) return;
  SetMotor(TIM_CHANNEL_1, TIM_CHANNEL_2, command_a);
  SetMotor(TIM_CHANNEL_3, TIM_CHANNEL_4, command_b);
}

HAL_StatusTypeDef Motor_Init(TIM_HandleTypeDef *pwm)
{
  if (pwm == NULL) return HAL_ERROR;
  motorPwm = pwm;
  Motor_SetCommands(0, 0);
  if (HAL_TIM_PWM_Start(pwm, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(pwm, TIM_CHANNEL_2) != HAL_OK ||
      HAL_TIM_PWM_Start(pwm, TIM_CHANNEL_3) != HAL_OK ||
      HAL_TIM_PWM_Start(pwm, TIM_CHANNEL_4) != HAL_OK) return HAL_ERROR;
  return HAL_OK;
}
