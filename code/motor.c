/*
 * motor.c
 *
 *  Created on: 2025年2月27日
 *      Author: LENOVO
 */
#include "motor.h"
motor motor1;
extern float lucheng;


//DRV8701
void Motor_Init(void)
{
    gpio_init(P11_3, GPO, MOTOR_DISABLE_LEVEL, GPO_PUSH_PULL);
    pwm_init(PWM_CH1, 17000, MOTOR_PWM_NEUTRAL);
    Motor_ctrl(0);
}
/******************************************************************
 Motor output control for 50% neutral bidirectional PWM.
 Motor_ctrl(0) keeps PWM at 50%, Motor_ctrl(+duty) raises PWM above 50%,
 Motor_ctrl(-duty) lowers PWM below 50%. Direction is adjusted only by
 MOTOR_FORWARD_SIGN.
 ******************************************************************/
void Motor_ctrl(int duty)
{
    int output = duty * MOTOR_FORWARD_SIGN;
    int pwm_duty;

    if (output > MOTOR_PWM_OFFSET_LIMIT)
        output = MOTOR_PWM_OFFSET_LIMIT;
    else if (output < -MOTOR_PWM_OFFSET_LIMIT)
        output = -MOTOR_PWM_OFFSET_LIMIT;

    pwm_duty = MOTOR_PWM_NEUTRAL + output;

    gpio_set_level(P11_3, MOTOR_ENABLE_LEVEL);
    pwm_set_duty(PWM_CH1, (uint32)pwm_duty);
}


//void Motor_Set_RSpeed(int pwm)
//{
//    if(pwm >= 0)
//    {
//        gpio_set_level(MotorL_turn, 1);
//        pwm_set_duty(MotorL_pwm, pwm);
//    }
//    else
//    {
//        gpio_set_level(MotorL_turn, 0);
//        pwm_set_duty(MotorL_pwm, -pwm);
//
//    }
//}
/******************************************************************
 函数功能：编码器初始化
 函数名称：void Encoder_Init(void)
 输入参数：
 输出参数：
 备注：
 ******************************************************************/
void Encoder_Init(void)
{
    encoder_dir_init(TIM5_ENCODER, TIM5_ENCODER_CH1_P21_7,TIM5_ENCODER_CH2_P21_6);
}

/******************************************************************
 函数功能：编码器数值读取
 函数名称：void Encoder_Data_Get(void)
 输入参数：
 输出参数：
 备注：
 ******************************************************************/
void Encoder_Data_Get(void)
{
    int raw = encoder_get_count(TIM5_ENCODER);

    raw *= ENCODER_FORWARD_SIGN;

    motor1.encoder_raw = raw;
    motor1.encoder_speed = (int)(motor1.encoder_speed * 0.2f + motor1.encoder_raw * 0.8f);
    motor1.total_encoder += motor1.encoder_raw;
    lucheng = motor1.total_encoder * 0.02f;

    encoder_clear_count(TIM5_ENCODER);
}



















