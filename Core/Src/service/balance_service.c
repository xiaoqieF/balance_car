#include "balance_service.h"
#include "imu_service.h"
#include "motor.h"
#include "pid.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define ENCODER_INTERVAL_MS 10U
#define BALANCE_MAX_ANGLE_DEG 20.0f
#define BALANCE_ARM_ANGLE_DEG 5.0f
#define BALANCE_IMU_TIMEOUT_MS 50U
#define BALANCE_KP 100.0f
#define BALANCE_KD 2.3f
#define BALANCE_OUTPUT_LIMIT 950.0f
#define BALANCE_MOTOR_DEADZONE 550.0f
#define BALANCE_COMMAND_DEADBAND 30.0f
#define SPEED_METERS_PER_COUNT (0.20420352f / 60000.0f)
#define SPEED_FILTER_TIME_CONSTANT 0.05f
#define MOTION_SPEED_LIMIT_MPS 0.2f
#define MOTION_TURN_LIMIT 80.0f
#define MOTION_TIMEOUT_MS 300U
#define SPEED_KP 20.0f
#define SPEED_KI 0.2f
#define SPEED_ANGLE_LIMIT 3.0f

static TIM_HandleTypeDef *encoderA;
static TIM_HandleTypeDef *encoderB;
static BalanceSnapshot balanceSnapshot;
static BalancePidGains pidGains[] = {
  {BALANCE_KP, 0.0f, BALANCE_KD},
  {SPEED_KP, SPEED_KI, 0.0f}
};
static uint32_t pidVersion[2];
static float requestedSpeed;
static float requestedTurn;
static uint32_t motionUpdateTime;
static uint8_t motionValid;

static const osThreadAttr_t balanceTaskAttributes = {
  .name = "balanceTask",
  .stack_size = 768,
  .priority = osPriorityNormal,
};

static void ApplyCommand(float control_output, int16_t command_a, int16_t command_b)
{
  /* A: CN3, positive forward; B: CN2, negative forward. Zero stops. */
  Motor_SetCommands(command_a, command_b);
  taskENTER_CRITICAL();
  balanceSnapshot.control_output = control_output;
  balanceSnapshot.command_a = command_a;
  balanceSnapshot.command_b = command_b;
  taskEXIT_CRITICAL();
}

static float MotorOutput(float output)
{
  float magnitude;
  if (fabsf(output) <= BALANCE_COMMAND_DEADBAND) return 0.0f;
  magnitude = BALANCE_MOTOR_DEADZONE +
    (fabsf(output) - BALANCE_COMMAND_DEADBAND) *
    (BALANCE_OUTPUT_LIMIT - BALANCE_MOTOR_DEADZONE) /
    (BALANCE_OUTPUT_LIMIT - BALANCE_COMMAND_DEADBAND);
  return output > 0.0f ? magnitude : -magnitude;
}

static void StartBalanceTask(void *argument)
{
  uint16_t previous_a = (uint16_t)__HAL_TIM_GET_COUNTER(encoderA);
  uint16_t previous_b = (uint16_t)__HAL_TIM_GET_COUNTER(encoderB);
  uint32_t last_sample = HAL_GetTick();
  uint32_t last_imu_update = last_sample;
  uint32_t previous_imu_samples = 0U;
  uint32_t previous_control_time = last_sample;
  BalanceStatus status = BALANCE_WAITING;
  PID_Controller balance_pid;
  PID_Controller speed_pid;
  float speed_filtered = 0.0f;
  float target_angle = 0.0f;
  float previous_speed = 0.0f;
  uint32_t applied_version[2] = {0U, 0U};
  (void)argument;

  PID_Init(&balance_pid, BALANCE_KP, 0.0f, BALANCE_KD,
           -BALANCE_OUTPUT_LIMIT, BALANCE_OUTPUT_LIMIT);
  PID_Init(&speed_pid, SPEED_KP, SPEED_KI, 0.0f,
           -SPEED_ANGLE_LIMIT, SPEED_ANGLE_LIMIT);

  for (;;)
  {
    IMU_Snapshot imu;
    uint32_t now = HAL_GetTick();
    uint8_t new_sample;
    uint8_t valid;
    BalancePidGains gains[2];
    uint32_t versions[2];
    float target_speed;
    float target_turn;
    uint32_t motion_time;
    uint8_t motion_valid;
    taskENTER_CRITICAL();
    gains[0] = pidGains[0];
    gains[1] = pidGains[1];
    versions[0] = pidVersion[0];
    versions[1] = pidVersion[1];
    target_speed = requestedSpeed;
    target_turn = requestedTurn;
    motion_time = motionUpdateTime;
    motion_valid = motionValid;
    taskEXIT_CRITICAL();
    now = HAL_GetTick();
    if (!motion_valid || now - motion_time >= MOTION_TIMEOUT_MS || status != BALANCE_ACTIVE)
    {
      target_speed = 0.0f;
      target_turn = 0.0f;
    }
    if (versions[0] != applied_version[0])
    {
      balance_pid.kp = gains[0].kp;
      balance_pid.ki = gains[0].ki;
      balance_pid.kd = gains[0].kd;
      PID_Reset(&balance_pid);
      applied_version[0] = versions[0];
    }
    if (versions[1] != applied_version[1])
    {
      speed_pid.kp = gains[1].kp;
      speed_pid.ki = gains[1].ki;
      speed_pid.kd = gains[1].kd;
      PID_Reset(&speed_pid);
      previous_speed = speed_filtered;
      applied_version[1] = versions[1];
    }
    IMU_ServiceGetSnapshot(&imu);
    new_sample = imu.sample_count != previous_imu_samples;
    if (new_sample)
    {
      previous_imu_samples = imu.sample_count;
      last_imu_update = now;
    }
    valid = imu.status == IMU_STATUS_READY && imu.attitude.calibrated &&
            isfinite(imu.attitude.roll_deg) && isfinite(imu.attitude.gyro_x_dps) &&
            now - last_imu_update < BALANCE_IMU_TIMEOUT_MS;
    if (status == BALANCE_WAITING && new_sample && valid &&
        fabsf(imu.attitude.roll_deg) < BALANCE_ARM_ANGLE_DEG)
    {
      status = BALANCE_ACTIVE;
      previous_control_time = now;
    }
    if (status == BALANCE_ACTIVE &&
        (!valid || fabsf(imu.attitude.roll_deg) >= BALANCE_MAX_ANGLE_DEG))
    {
      status = BALANCE_FAULT;
      PID_Reset(&balance_pid);
      PID_Reset(&speed_pid);
      target_angle = 0.0f;
      speed_filtered = 0.0f;
      previous_speed = 0.0f;
      ApplyCommand(0.0f, 0, 0);
    }
    else if (status == BALANCE_ACTIVE && new_sample)
    {
      float dt = (float)(now - previous_control_time) / 1000.0f;
      float output = PID_Update(&balance_pid, target_angle - imu.attitude.roll_deg,
                                -imu.attitude.gyro_x_dps, dt);
      float control_output = output;
      float turn_limit = BALANCE_OUTPUT_LIMIT - fabsf(output);
      previous_control_time = now;
      if (target_turn > turn_limit) target_turn = turn_limit;
      if (target_turn < -turn_limit) target_turn = -turn_limit;
      ApplyCommand(control_output, (int16_t)MotorOutput(output + target_turn),
                   (int16_t)-MotorOutput(output - target_turn));
    }
    taskENTER_CRITICAL();
    balanceSnapshot.status = status;
    balanceSnapshot.target_angle = target_angle;
    balanceSnapshot.speed_filtered = speed_filtered;
    balanceSnapshot.target_speed = target_speed;
    taskEXIT_CRITICAL();
    if (now - last_sample >= ENCODER_INTERVAL_MS)
    {
      uint16_t current_a = (uint16_t)__HAL_TIM_GET_COUNTER(encoderA);
      uint16_t current_b = (uint16_t)__HAL_TIM_GET_COUNTER(encoderB);
      int16_t delta_a = (int16_t)(uint16_t)(current_a - previous_a);
      int16_t delta_b = (int16_t)(uint16_t)(current_b - previous_b);
      float dt = (float)(now - last_sample) / 1000.0f;
      float speed_a = (float)delta_a * SPEED_METERS_PER_COUNT / dt;
      float speed_b = -(float)delta_b * SPEED_METERS_PER_COUNT / dt;
      if (status == BALANCE_ACTIVE)
      {
        float speed = (speed_a + speed_b) * 0.5f;
        speed_filtered += dt / (SPEED_FILTER_TIME_CONSTANT + dt) * (speed - speed_filtered);
        target_angle = PID_Update(&speed_pid, speed_filtered - target_speed,
                                  (speed_filtered - previous_speed) / dt, dt);
        previous_speed = speed_filtered;
      }
      taskENTER_CRITICAL();
      balanceSnapshot.delta_a = delta_a;
      balanceSnapshot.delta_b = delta_b;
      balanceSnapshot.interval_ms = now - last_sample;
      balanceSnapshot.speed_a = speed_a;
      balanceSnapshot.speed_b = speed_b;
      balanceSnapshot.speed_filtered = speed_filtered;
      balanceSnapshot.target_angle = target_angle;
      taskEXIT_CRITICAL();
      previous_a = current_a;
      previous_b = current_b;
      last_sample = now;
    }
    osDelay(1U);
  }
}

osStatus_t BalanceService_Start(TIM_HandleTypeDef *pwm, TIM_HandleTypeDef *encoder_a,
                                TIM_HandleTypeDef *encoder_b)
{
  if (pwm == NULL || encoder_a == NULL || encoder_b == NULL) return osErrorParameter;
  encoderA = encoder_a;
  encoderB = encoder_b;
  if (Motor_Init(pwm) != HAL_OK ||
      HAL_TIM_Encoder_Start(encoderA, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_Encoder_Start(encoderB, TIM_CHANNEL_ALL) != HAL_OK) return osError;
  return osThreadNew(StartBalanceTask, NULL, &balanceTaskAttributes) != NULL ? osOK : osError;
}

void BalanceService_GetSnapshot(BalanceSnapshot *snapshot)
{
  if (snapshot == NULL) return;
  taskENTER_CRITICAL();
  *snapshot = balanceSnapshot;
  taskEXIT_CRITICAL();
}

int BalanceService_SetPidGains(BalancePidLoop loop, const BalancePidGains *gains)
{
  if ((loop != BALANCE_PID_UPRIGHT && loop != BALANCE_PID_SPEED) || gains == NULL ||
      !isfinite(gains->kp) || !isfinite(gains->ki) || !isfinite(gains->kd) ||
      gains->kp < 0.0f || gains->kp > 1000.0f ||
      gains->ki < 0.0f || gains->ki > 1000.0f ||
      gains->kd < 0.0f || gains->kd > 1000.0f) return 0;
  taskENTER_CRITICAL();
  pidGains[loop] = *gains;
  pidVersion[loop]++;
  taskEXIT_CRITICAL();
  return 1;
}

int BalanceService_GetPidGains(BalancePidLoop loop, BalancePidGains *gains)
{
  if ((loop != BALANCE_PID_UPRIGHT && loop != BALANCE_PID_SPEED) || gains == NULL) return 0;
  taskENTER_CRITICAL();
  *gains = pidGains[loop];
  taskEXIT_CRITICAL();
  return 1;
}

int BalanceService_SetMotion(float speed_mps, float turn)
{
  int active;
  if (!isfinite(speed_mps) || !isfinite(turn) ||
      fabsf(speed_mps) > MOTION_SPEED_LIMIT_MPS || fabsf(turn) > MOTION_TURN_LIMIT) return 0;
  taskENTER_CRITICAL();
  active = balanceSnapshot.status == BALANCE_ACTIVE;
  if (active)
  {
    requestedSpeed = speed_mps;
    requestedTurn = turn;
    motionUpdateTime = HAL_GetTick();
    motionValid = 1U;
  }
  taskEXIT_CRITICAL();
  return active;
}

void BalanceService_StopMotion(void)
{
  taskENTER_CRITICAL();
  motionValid = 0U;
  taskEXIT_CRITICAL();
}
