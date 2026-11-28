#include "pid.h"

void PID_Init(PID_Controller *pid, float kp, float ki, float kd,
              float output_min, float output_max)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->output_min = output_min;
  pid->output_max = output_max;
  PID_Reset(pid);
}

void PID_Reset(PID_Controller *pid)
{
  pid->integral = 0.0f;
}

float PID_Update(PID_Controller *pid, float error, float error_rate, float dt)
{
  float proportional_derivative = pid->kp * error + pid->kd * error_rate;
  float integral = pid->integral;
  float output;

  if (dt > 0.0f) integral += pid->ki * error * dt;
  output = proportional_derivative + integral;
  if ((output <= pid->output_max || integral < pid->integral) &&
      (output >= pid->output_min || integral > pid->integral))
    pid->integral = integral;
  output = proportional_derivative + pid->integral;
  if (output > pid->output_max) output = pid->output_max;
  if (output < pid->output_min) output = pid->output_min;
  return output;
}
