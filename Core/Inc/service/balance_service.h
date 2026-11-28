#ifndef BALANCE_SERVICE_H
#define BALANCE_SERVICE_H

#include "cmsis_os.h"
#include "stm32f1xx_hal.h"

typedef enum
{
  BALANCE_WAITING,
  BALANCE_ACTIVE,
  BALANCE_FAULT
} BalanceStatus;

typedef struct
{
  float kp;
  float ki;
  float kd;
} BalancePidGains;

typedef enum
{
  BALANCE_PID_UPRIGHT,
  BALANCE_PID_SPEED
} BalancePidLoop;

typedef struct
{
  float control_output;
  float speed_a;
  float speed_b;
  float speed_filtered;
  float target_speed;
  float target_angle;
  int16_t command_a;
  int16_t command_b;
  int16_t delta_a;
  int16_t delta_b;
  uint32_t interval_ms;
  BalanceStatus status;
} BalanceSnapshot;

osStatus_t BalanceService_Start(TIM_HandleTypeDef *pwm, TIM_HandleTypeDef *encoder_a,
                                TIM_HandleTypeDef *encoder_b);
void BalanceService_GetSnapshot(BalanceSnapshot *snapshot);
int BalanceService_SetPidGains(BalancePidLoop loop, const BalancePidGains *gains);
int BalanceService_GetPidGains(BalancePidLoop loop, BalancePidGains *gains);
int BalanceService_SetMotion(float speed_mps, float turn);
void BalanceService_StopMotion(void);

#endif
