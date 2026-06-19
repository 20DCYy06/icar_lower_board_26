/*
 * pid.h
 *
 *  Created on: 2025年2月27日
 *      Author: LENOVO
 */

#ifndef CODE_PID_H_
#define CODE_PID_H_
#include "zf_common_headfile.h"
typedef struct PID {
    //参数项
    float Kp;
    float Ki;
    float Kd;
    float LowPass;  // 低通滤波系数

    //输出项
    float Out_P;
    float Out_I;
    float Out_D;

    //计算项
    float Integral;
    float PrevError;// e（k-2）
    float LastError;//e（k-1）
    float Error;    //e（k）
    float LastData;
} PID;
/*****************************PID初始化宏定义***************************/
#define PID_CREATE(_kp, _ki, _kd, _low_pass) \
    { \
        .Kp = _kp, \
        .Ki = _ki, \
        .Kd = _kd, \
        .LowPass = _low_pass, \
        .Out_P = 0, \
        .Out_I = 0, \
        .Out_D = 0, \
        .PrevError = 0, \
        .LastError = 0, \
        .Error = 0, \
        .LastData = 0 \
    }

float my_abs_float(float value);
float PID_Increase(PID *PID, float NowData, float Point);
float PID_Position(PID *pid, float currentData, float targetData) ;

#endif /* CODE_PID_H_ */
