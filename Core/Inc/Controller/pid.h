#ifndef PID_H
#define PID_H

typedef struct
{
  float kp;
  float ki;
  float kd;
  float output_min;
  float output_max;
  float integral;
} PID_Controller;

void PID_Init(PID_Controller *pid, float kp, float ki, float kd,
              float output_min, float output_max);
void PID_Reset(PID_Controller *pid);
/* error_rate is the measured rate of change of error; dt is in seconds.
 * Non-positive dt leaves the integral unchanged. */
float PID_Update(PID_Controller *pid, float error, float error_rate, float dt);

#endif
