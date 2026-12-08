//
// Created by leo on 2026/12/8.
//

#include "pid.h"
#define PID_SAMPLE_TIME   0.01f
// ★ 新增：积分限幅。原代码只在"输出饱和"时减一次 error，挡不住长时间饱和
//   （比如电机堵转、电压不足时，积分会一路涨到天花板，退饱和要很久）。
#define PID_MAX_INTEGRAL  16384.0f
void PID_Init(PID_Controller *pid, float p, float i, float d, float max_out, float min_out) {
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->last_error = 0;
    pid->integral = 0;
    pid->max_output = max_out;
    pid->min_output = min_out;
}

// PID 核心计算函数
float PID_Calculate(PID_Controller *pid, float current_value) {
    float error = pid->target - current_value;
    pid->integral += error * PID_SAMPLE_TIME;
    if (pid->integral >  PID_MAX_INTEGRAL) pid->integral =  PID_MAX_INTEGRAL;
    if (pid->integral < -PID_MAX_INTEGRAL) pid->integral = -PID_MAX_INTEGRAL;
    float derivative = (error - pid->last_error) / PID_SAMPLE_TIME;

    float output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);

    // 积分限幅，防止疯狂加速
    if (output > pid->max_output) {
        output = pid->max_output;
        pid->integral -= error;
    } else if (output < pid->min_output) {
        output = pid->min_output;
        pid->integral -= error;
    }

    pid->last_error = error;
    return output;
}