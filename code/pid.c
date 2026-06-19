/*
 * pid.c
 *
 *  Created on: 2025年2月27日
 *      Author: LENOVO
 */
#include "pid.h"

/********************基本PID参数设置************************///0.5 0.04
//PID motor_pid=PID_CREATE(2.5,0.03,0,1); //电机位置式参数 逐飞HIP4082
PID motor_pid=PID_CREATE(90,0,0,1); //电机位置式参数 逐飞DRV8701




PID motor_Speed_pid=PID_CREATE(110,5,0,1); //电机速度控制参数 逐飞DRV8701
PID motor_Position_pid=PID_CREATE(0.09,0,0,1); //电机位置控制参数 逐飞DRV8701
/*******************动态PID参数设置*****************************/
float Kp_base;
float Kd_base;
float final_mid_line;

// 自定义绝对值函数
float my_abs_float(float value)
{
    if (value < 0)
        return -value;  // 如果值是负数，返回其相反数
    else
        return value;   // 如果值是非负数，直接返回该值
}


/*************************
//-   PID（增量式）（非常规）
//-   PID控制器
//-   直流电机控制
//-
**************************/
float PID_Increase(PID *PID, float NowData, float Point)//pi调节 先i 后p
{
    PID->Error = Point - NowData; // 计算当前误差
    PID->Out_P = (PID->Error - PID->LastError); // 计算比例项的变化量
    PID->Out_I = PID->Error; // 积分项等于误差，这里没有使用积分限幅
    // PID->Out_I = Limit_float(-pid_out_I_limit, PID->Error, pid_out_I_limit); // 增量式PID积分项限制，防止积分饱和
    PID->Out_D = (PID->Error - 2 * PID->LastError + PID->PrevError); // 计算微分项的变化量
    PID->PrevError = 0.9 * PID->LastError + 0.1 * PID->PrevError; // 更新上一次误差的指数平滑值
    PID->LastError = 0.9 * PID->Error + 0.1 * PID->LastError; // 更新上一次误差的指数平滑值
    PID->LastData = NowData; // 更新上一次数据

    return (PID->Kp * PID->Out_P + PID->Ki * PID->Out_I + PID->Kd * PID->Out_D);
}

// 位置式PID控制
float PID_Position(PID *pid, float currentData, float targetData) {
    // 计算当前误差
    pid->Error = targetData - currentData;
    // 计算比例项
    pid->Out_P = pid->Kp * pid->Error;
    pid->Integral += pid->Error; // 累加误差
    pid->Out_I = pid->Ki * pid->Integral;
    // 积分限幅处理
    if (pid->Out_I > 7000)
    {
        pid->Out_I = 7000;
    } else if (pid->Out_I < -7000) {
        pid->Out_I = -7000;
    }

    // 计算微分项
    pid->Out_D = pid->Kd * (pid->Error - pid->LastError);

    // 更新上一次误差
    pid->LastError = pid->Error;

    // 更新上一次数据
    pid->LastData = currentData;


    // 计算PID输出
    float output = pid->Out_P + pid->Out_I + pid->Out_D;

    return output;
}
//
//float PID_Position1(PID *pid, float currentData, float targetData) {
//    // 计算当前误差
//    pid->Error = targetData - currentData;
//    // 计算比例项
//    pid->Out_P = pid->Kp * pid->Error;
//    pid->Integral += pid->Error; // 累加误差
//    pid->Out_I = pid->Ki * pid->Integral;
//    // 积分限幅处理
//    if (pid->Out_I > 200)
//    {
//        pid->Out_I = 200;
//    } else if (pid->Out_I < -200) {
//        pid->Out_I = -200;
//    }
//
//    // 计算微分项
//    pid->Out_D = pid->Kd * (pid->Error - pid->LastError);
//
//    // 更新上一次误差
//    pid->LastError = pid->Error;
//
//    // 更新上一次数据
//    pid->LastData = currentData;
//
//
//    // 计算PID输出
//    float output = pid->Out_P + pid->Out_I + pid->Out_D;
//
//    return output;
//}


// Bang-Bang控制函数
//float bangBangControl(float e, float epsilon, float Umax) {
//    if (e > epsilon) {
//        return Umax;
//    } else if (e < -epsilon) {
//        return -Umax;
//    } else {
//        return 0; // 当误差在开关面内时，输出为0
//    }
//}
//// Bang-Bang-PID串级控制函数
//float bangBangPIDControl(PID *pid, float currentData, float targetData, float epsilon, float Umax) {
//    float e = targetData - currentData; // 计算误差
//    float bangBangOutput = bangBangControl(e, epsilon, Umax); // Bang-Bang控制输出
//
//    if (my_abs_float(e) > epsilon) {
//        return bangBangOutput; // 当误差大于开关面时，采用Bang-Bang控制
//    } else {
//        return PID_Position(pid, currentData, targetData); // 当误差小于开关面时，采用PID控制
//    }
//}
//
//
//
//
//
////bangbang_control
//// 定义Bang-Bang-PID串级控制函数
//double bangBangPIDControl(double e, double epsilon, double Umax, double Uset, double Kp, double Ki, double Kd, double prevError, double dt) {
//    double pidOutput;
//
//    if (e > epsilon) {
//        pidOutput = Umax;
//    } else if (e < -epsilon) {
//        pidOutput = -Umax;
//    } else {
//        pidOutput = pidControl(e, Kp, Ki, Kd, prevError, dt);
//    }
//
//    return pidOutput;
//}
