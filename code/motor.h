/*
 * motor.h
 *
 *  Created on: 2025��2��27��
 *      Author: LENOVO
 */

#ifndef CODE_MOTOR_H_
#define CODE_MOTOR_H_
#include "zf_common_headfile.h"

//////////////�����������////////////////////
typedef struct motor
{
        int target_speed;
        int duty;
        int encoder_speed;
        int encoder_raw;
        int32 total_encoder;
} motor;
//////////////////�궨��////////////////////////////
#define PWM_CH1 (ATOM2_CH1_P11_2)
#define PWM_CH2 (ATOM2_CH2_P11_3)
#define MOTOR_PWM_NEUTRAL (PWM_DUTY_MAX / 2)
#define MOTOR_PWM_OFFSET_LIMIT (PWM_DUTY_MAX / 2)
#define MOTOR_ENABLE_LEVEL (1)
#define MOTOR_DISABLE_LEVEL (0)
#define MOTOR_FORWARD_SIGN (-1)
#define ENCODER_FORWARD_SIGN (1)

//////////////// ����////////////////////
extern motor motor1;

/////////////////����//////////////////////////////
void Motor_Init(void);
void Motor_ctrl(int duty);
void Encoder_Init(void);
void Encoder_Data_Get(void);
#endif /* CODE_MOTOR_H_ */
