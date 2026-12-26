/*
 * pid.c
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */

#include "pid.h"


// 常规PID
float pid_solve(float error) {
    pid_param_t *pid = &servo_pid;
    pid->out_d = (error - pid->out_p) * pid->low_pass + pid->out_d * (1 - pid->low_pass);  //(error-15)*0.8 + 15*(1 -)
    pid->out_p = error;
    pid->out_i += error;

    if (pid->ki != 0) pid->out_i = MINMAX(pid->out_i, -pid->i_max / pid->ki, pid->i_max / pid->ki);

    return pid->kp * pid->out_p + pid->ki * pid->out_i + pid->kd * pid->out_d;
}
