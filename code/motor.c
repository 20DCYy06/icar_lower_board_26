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
    gpio_init(P11_3, GPO, 1, GPO_PUSH_PULL);
    pwm_init(PWM_CH1, 17000, 0);//11.2


//    gpio_init(P11_2, GPO, 1, GPO_PUSH_PULL);
//    pwm_init(PWM_CH2, 17000, 0);//11.2


}
/******************************************************************
 函数功能：DRV8701电机速度pwm设置
 函数名称：void Motor_ctrl(int dianji)
 输入参数：速度值
 输出参数：
 备注：1000代表百分之5占空比
 ******************************************************************/
void Motor_ctrl(int dianji)
{
    dianji = -dianji;

    if(dianji > 0)                                                           // 反转
    {
        //pwm_set_duty(PWM_CH1, 0);                   // DIR输出高电平
        gpio_set_level(P11_3, 1);
        pwm_set_duty(PWM_CH1, dianji);                   // 计算占空比
    }
    else                                                                    // 正转
    {
        //pwm_set_duty(PWM_CH2, 0);
        gpio_set_level(P11_3, 0);// DIR输出低电平
        pwm_set_duty(PWM_CH1, -dianji);                // 计算占空比
    }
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
    motor1.encoder_raw = encoder_get_count(TIM5_ENCODER);
    //抗微分扰动
    motor1.encoder_speed = motor1.encoder_speed*0.2+motor1.encoder_raw*0.8;
    motor1.total_encoder+=motor1.encoder_raw;
    lucheng = motor1.total_encoder*0.02 ;
    encoder_clear_count(TIM5_ENCODER);
}



















