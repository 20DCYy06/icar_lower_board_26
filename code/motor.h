/*
 * motor.h
 *
 *  Created on: 2025年2月27日
 *      Author: LENOVO
 */

#ifndef CODE_MOTOR_H_
#define CODE_MOTOR_H_
#include "zf_common_headfile.h"

//////////////电机变量定义////////////////////
typedef struct motor
{
        int target_speed;
        int duty;
        int encoder_speed;
        int encoder_raw;
        int32 total_encoder;
}motor;
//////////////////宏定义////////////////////////////
#define PWM_CH1                 (ATOM2_CH1_P11_2)
#define PWM_CH2                 (ATOM2_CH2_P11_3)

//////////////// 变量////////////////////
extern motor motor1;

/////////////////函数//////////////////////////////
void Motor_Init(void);
void Motor_ctrl(int dianji);
void Encoder_Init(void);
void Encoder_Data_Get(void);
#endif /* CODE_MOTOR_H_ */
