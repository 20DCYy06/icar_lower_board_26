/*
 * control.c
 *
 *  Created on: 2025年2月27日
 *      Author: LENOVO
 */
#include "control.h"

extern PID motor_pid;
extern PID motor_Position_pid;
extern PID motor_Speed_pid;

#define MOTOR_DUTY_STEP_PER_10MS 30

static int motor_duty_ramped = 0;

/******************************************************************
 函数功能：限制浮点值在指定范围内
 函数名称：float Limit_float(float min, float value, float max)
 输入参数：最小值 min，要限制的值 value，最大值 max
 输出参数：限制范围内的值
 ******************************************************************/
float Limit_float(float min, float value, float max)
{
    if (value < min)
    {
        return min;
    }
    else if (value > max)
    {
        return max;
    }
    else
    {
        return value;
    }
}

static void PID_Clear(PID *pid)
{
    pid->Out_P = 0;
    pid->Out_I = 0;
    pid->Out_D = 0;
    pid->Integral = 0;
    pid->PrevError = 0;
    pid->LastError = 0;
    pid->Error = 0;
    pid->LastData = 0;
}

static int ramp_int(int current, int target, int step)
{
    if (target > current + step)
    {
        return current + step;
    }
    if (target < current - step)
    {
        return current - step;
    }
    return target;
}

static int Motor_Duty_Ramp(int target_duty)
{
    int ctrl_output;

    ctrl_output = ramp_int(motor_duty_ramped, target_duty, MOTOR_DUTY_STEP_PER_10MS);
    motor_duty_ramped = ctrl_output;

    return ctrl_output;
}

void Motor_Stop(void)
{
    motor1.target_speed = 0;
    motor1.duty = 0;
    motor_duty_ramped = 0;
    PID_Clear(&motor_pid);
    PID_Clear(&motor_Speed_pid);
    Motor_ctrl(0);
}

/******************************************************************
 函数功能：电机速度闭环控制
 函数名称：void Motor_Control(int target_speed)
 输入参数：目标速度，0停车，正数正向，负数反向
 输出参数：无
 备注：PID误差为 target_speed - encoder_speed
 ******************************************************************/
void Motor_Control(int target_speed)
{
    float pid_out;
    float out;
    int ctrl_output;

    if (target_speed == 0)
    {
        Motor_Stop();
        return;
    }

    motor1.target_speed = target_speed;

    pid_out = PID_Position(&motor_pid,
                           (float)motor1.encoder_speed,
                           (float)motor1.target_speed);
    out = pid_out;

    ctrl_output = (int)Limit_float(-Motor_limit, out, Motor_limit);
    motor1.duty = Motor_Duty_Ramp(ctrl_output);
    Motor_ctrl(motor1.duty);
}

/******************************************************************
 函数功能：位置环使用的速度闭环控制
 函数名称：void Motor_Speed_Control(int target_speed)
 输入参数：目标速度，0停车，正数正向，负数反向
 输出参数：无
 备注：保留给 Motor_Position_Control 调用，不使用强制启动状态机
 ******************************************************************/
void Motor_Speed_Control(int target_speed)
{
    float pid_out;
    float out;
    int ctrl_output;

    if (target_speed == 0)
    {
        Motor_Stop();
        return;
    }

    motor1.target_speed = target_speed;

    pid_out = PID_Position(&motor_Speed_pid,
                           (float)motor1.encoder_speed,
                           (float)motor1.target_speed);
    out = pid_out;

    ctrl_output = (int)Limit_float(-Motor_limit, out, Motor_limit);
    motor1.duty = Motor_Duty_Ramp(ctrl_output);
    Motor_ctrl(motor1.duty);
}

/******************************************************************
 函数功能：电机位置控制
 函数名称：void Motor_Position_Control(int Position)
 输入参数：目标位置
 输出参数：无
 备注：total_encoder 在 Encoder_Data_Get() 中更新
 ******************************************************************/
void Motor_Position_Control(int Position)
{
    float temp;
    int speed;

    temp = PID_Position(&motor_Position_pid, (float)motor1.total_encoder, (float)Position);
    speed = (int)Limit_float(-Speed_limit, temp, Speed_limit);

    Motor_Speed_Control(speed);
}
