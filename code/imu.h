/*
 * imu.h
 *
 *  Created on: 2025年2月16日
 *      Author: LENOVO
 */

#ifndef CODE_IMU_H_
#define CODE_IMU_H_
#include "zf_common_headfile.h"

extern float Z_360 ;
extern float gyro_Offset_flag;
// 结构体声明
typedef struct{
    float Xdata;    // 零飘参数x
    float Ydata;    // 零飘参数y
    float Zdata;    // 零飘参数z
}gyro_param_t;

typedef struct{
    float acc_x;    // x轴加速度
    float acc_y;    // y轴加速度
    float acc_z;    // z轴加速度

    float gyro_x;   // x轴角速度
    float gyro_y;   // y轴角速度
    float gyro_z;   // z轴角速度
}IMU_param_t;

float IMU_gyro_Offset_Init(void);
void IMU_GetValues(void) ;// 将采集的数值转化为实际物理值，并对陀螺仪进行去零漂处理
void IMU_YAW_integral(void);// 对角速度进行积分
void IMU_Handle_360(void);
void IMU_SHOW(void);
void IMU_INIT(void);

#endif /* CODE_IMU_H_ */
