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



/******************************************************************
 函数功能：限制整数值在指定范围内
 函数名称：int Limit_int(int min, int value, int max)
 输入参数：最小值 min，要限制的值 value，最大值 max
 输出参数：限制范围内的值
 备注：
 ******************************************************************/
float Limit_float(float min, float value, float max)
{
    // 如果value小于最小值，则返回最小值
    if (value < min)
    {
        return min;
    }
    // 如果value大于最大值，则返回最大值
    else if (value > max)
    {
        return max;
    }
    // 如果value在范围内，则返回value本身
    else
    {
        return value;
    }
}

/******************************************************************
 函数功能：电机闭环控制
 函数名称：void Motor_Control(int Speed)
 输入参数：编码器测速值
 输出参数：
 备注：编码器测速值
 ******************************************************************/
void Motor_Control(int speed)
{
    float temp;
    motor1.target_speed = speed;
    temp = PID_Position(&motor_pid, (float)motor1.encoder_speed, (float)motor1.target_speed);
    motor1.duty =((int) Limit_float(-Motor_limit,temp,Motor_limit));
    Motor_ctrl(motor1.duty);
}



//void Motor_Speed_Control(int speed)
//{
//    float temp;
//    motor1.target_speed = speed;
//    temp = PID_Position(&motor_Speed_pid, (float)motor1.encoder_speed, (float)motor1.target_speed);
//
//    motor1.duty =((int) Limit_float(-Motor_limit,temp,Motor_limit));
//    Motor_ctrl(motor1.duty);
//}

void Motor_Speed_Control(int speed)
{
    float temp;
    motor1.target_speed = speed;

    // 积分清零操作：当目标速度变化较大时清零积分项，防止积分饱和
    static int prev_target_speed = 0;  // 保存上一次目标速度
    #define SPEED_CHANGE_THRESHOLD 90  // 目标速度变化阈值（根据实际需求调整）
    if(abs(speed - prev_target_speed) > SPEED_CHANGE_THRESHOLD)
    {
        motor_Speed_pid.Integral = 0;  // 重置积分项
    }
    prev_target_speed = speed;  // 更新保存的目标速度值

    temp = PID_Position(&motor_Speed_pid, (float)motor1.encoder_speed, (float)motor1.target_speed);
    motor1.duty =((int) Limit_float(-Motor_limit,temp,Motor_limit));
    Motor_ctrl(motor1.duty);
}



void Motor_Position_Control(int Position)
{
    float temp;
    int Speed;
    motor1.total_encoder += motor1.encoder_speed;
    temp = PID_Position(&motor_Position_pid, (float)motor1.total_encoder, Position);
    Speed =((int) Limit_float(-Speed_limit,temp,Speed_limit));
    Motor_Speed_Control(Speed);
}









