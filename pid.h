//
// Created by leo on 2026/12/8.
//

#ifndef UNTITLED6_PID_H
#define UNTITLED6_PID_H
//
// Created by leo on 2026/12/6.
//

#ifndef SOCKETCAN_C620_PID_H
#define SOCKETCAN_C620_PID_H


// 1. 声明 PID 结构体
typedef struct {
    float kp, ki, kd;
    float target;
    float last_error;
    float integral;
    float max_output;
    float min_output;
} PID_Controller;

// 2. 声明两个函数（只写名字和参数，不写里面的具体代码）
void PID_Init(PID_Controller *pid, float p, float i, float d, float max_out, float min_out);
float PID_Calculate(PID_Controller *pid, float current_value);



#endif //SOCKETCAN_C620_PID_H

#endif //UNTITLED6_PID_H
