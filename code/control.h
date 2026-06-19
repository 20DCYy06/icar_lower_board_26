/*
 * control.h
 *
 *  Created on: 2025Äê2ÔÂ27ÈÕ
 *      Author: LENOVO
 */

#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_
#include "zf_common_headfile.h"

#define Motor_limit 3000
#define Speed_limit 90
void Motor_Control(int speed);
void Motor_Speed_Control(int speed);
void Motor_Position_Control(int Position);
void Motor_Stop(void);
#endif /* CODE_CONTROL_H_ */
