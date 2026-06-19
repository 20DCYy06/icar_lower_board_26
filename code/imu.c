#include "imu.h"
//奥恩越野组

// gyro_Offset_Init()---1. 当陀螺仪静止的时候，会产生零飘，那么我们将静止时刻的零飘值进行均值滤波，采集一千次累加之后求其平均值，得到零飘的平均值，在后续的处理中减去零飘平均值即可
// IMU_GetValues()-----2. 函数中对加速度计进行一阶低通滤波，但实际没有用到加速度计/陀螺仪减去零飘平均值并转换为弧度制
// IMU_YAW_integral()--3. 对转换为弧度制后的角速度求积分，然后利用GPS函数里的弧度制转角度制函数并累积，放在定时器里，2ms中断一次，IMU刷新频率200Hz, 5ms一次

gyro_param_t Gyro_Offset; // 陀螺仪零飘结构体
IMU_param_t IMU_Data;    // 减去零飘数据结构体

float gyro_Offset_flag;
//float Daty_X=0;         // 积分后的角度
//float Daty_Y=0;
//float Daty_Z=0;
//float IMU_Daty_Z=0;
float Z_360 = 0;
/**
 * @brief 陀螺仪零漂初始化
 * 通过采集一定数据求均值计算陀螺仪零点偏移值。
 * 后续 陀螺仪读取的数据 - 零飘值，即可去除零点偏移量。
 */
float IMU_gyro_Offset_Init()
{
    Gyro_Offset.Xdata = 0;
    Gyro_Offset.Ydata = 0;
    Gyro_Offset.Zdata = 0;
    for (uint16_t i = 0; i < 1000; i++)
    {
        Gyro_Offset.Xdata += imu963ra_gyro_x;
        Gyro_Offset.Ydata += imu963ra_gyro_y;
        Gyro_Offset.Zdata += imu963ra_gyro_z;
        system_delay_ms(5);  // 最大 1Khz
    }
    Gyro_Offset.Xdata /= 1000;
    Gyro_Offset.Ydata /= 1000;
    Gyro_Offset.Zdata /= 1000;
    return gyro_Offset_flag = 1;
}
/**
 * @brief 将采集的数值转化为实际物理值，并对陀螺仪进行去零漂处理
 * 加速度计初始化配置 -> 测量范围：±8g 对应灵敏度：4096 LSB/g
 * 陀螺仪初始化配置 -> 测量范围：±2000 dps 对应灵敏度：16.4 LSB/dps （degree per second）
 * @tips: gyro = (gyro_val / 16.4) °/s = ((gyro_val / 16.4) * PI / 180) rad/s
 */
void IMU_GetValues() // 将采集的数值转化为实际物理值，并对陀螺仪进行去零漂处理
{

     IMU_Data.gyro_x = ((float)imu963ra_gyro_x - Gyro_Offset.Xdata) * PI / 180 / 14.3f;
     IMU_Data.gyro_y = ((float)imu963ra_gyro_y - Gyro_Offset.Ydata) * PI / 180 / 14.3f;
     IMU_Data.gyro_z = ((float)imu963ra_gyro_z - Gyro_Offset.Zdata) * PI / 180 / 14.3f;
}


void IMU_YAW_integral() // 对角速度进行积分
{
    IMU_GetValues();

    if(IMU_Data.gyro_z < 0.015 && IMU_Data.gyro_z > -0.015)
    {
        Z_360 -= 0;
    }
    else
    {
        IMU_Handle_360(); // 规划为0-360和0-(-360)
    }
}

void IMU_Handle_360()
{
    Z_360 -= RAD_TO_ANGLE(IMU_Data.gyro_z * 0.005); // (积分过程)本来是逆时针为正，现在改为顺时针为正
    if(Z_360 > 360 || Z_360 < -360) // 限制IMU的数值在0-360之间
    {
        Z_360 = 0;
    }
}
void IMU_SHOW()
{

    ips200_show_string(0, 16*0, " Z_360");
    ips200_show_float(60, 16*0, Z_360  , 3, 6);

}
void IMU_INIT()
{
    imu963ra_init();      // IMU963惯导初始化
    pit_ms_init(CCU61_CH0, 5);  // (IMU)初始化 CCU61_CH0 为周期中断 5ms 周期, IMU660频率为200HZ
    IMU_gyro_Offset_Init(); // 陀螺仪零漂初始化
}
