/*
 * pid.c
 *
 *  Created on: 2025��2��27��
 *      Author: LENOVO
 */
#include "pid.h"

/********************����PID��������************************/ // 0.5 0.04
// PID motor_pid=PID_CREATE(2.5,0.03,0,1); //���λ��ʽ���� ���HIP4082
PID motor_pid = PID_CREATE(90, 1, 20, 1); // safe bench initial value //���λ��ʽ���� ���DRV8701

PID motor_Speed_pid = PID_CREATE(90, 1, 20, 1);     // safe bench initial value //����ٶȿ��Ʋ��� ���DRV8701
PID motor_Position_pid = PID_CREATE(0.09, 0, 0, 1); // ���λ�ÿ��Ʋ��� ���DRV8701
/*******************��̬PID��������*****************************/
float Kp_base;
float Kd_base;
float final_mid_line;

// �Զ������ֵ����
float my_abs_float(float value)
{
    if (value < 0)
        return -value; // ���ֵ�Ǹ������������෴��
    else
        return value; // ���ֵ�ǷǸ�����ֱ�ӷ��ظ�ֵ
}

/*************************
//-   PID������ʽ�����ǳ��棩
//-   PID������
//-   ֱ���������
//-
**************************/
float PID_Increase(PID *PID, float NowData, float Point) // pi���� ��i ��p
{
    PID->Error = Point - NowData;               // ���㵱ǰ���
    PID->Out_P = (PID->Error - PID->LastError); // ���������ı仯��
    PID->Out_I = PID->Error;                    // ���������������û��ʹ�û����޷�
    // PID->Out_I = Limit_float(-pid_out_I_limit, PID->Error, pid_out_I_limit); // ����ʽPID���������ƣ���ֹ���ֱ���
    PID->Out_D = (PID->Error - 2 * PID->LastError + PID->PrevError); // ����΢����ı仯��
    PID->PrevError = 0.9 * PID->LastError + 0.1 * PID->PrevError;    // ������һ������ָ��ƽ��ֵ
    PID->LastError = 0.9 * PID->Error + 0.1 * PID->LastError;        // ������һ������ָ��ƽ��ֵ
    PID->LastData = NowData;                                         // ������һ������

    return (PID->Kp * PID->Out_P + PID->Ki * PID->Out_I + PID->Kd * PID->Out_D);
}

// λ��ʽPID����
float PID_Position(PID *pid, float currentData, float targetData)
{
    // ���㵱ǰ���
    pid->Error = targetData - currentData;
    // ���������
    pid->Out_P = pid->Kp * pid->Error;
    pid->Integral += pid->Error; // �ۼ����
    pid->Out_I = pid->Ki * pid->Integral;
    // �����޷�����
    if (pid->Out_I > 7000)
    {
        pid->Out_I = 7000;
    }
    else if (pid->Out_I < -7000)
    {
        pid->Out_I = -7000;
    }

    // ����΢����
    pid->Out_D = pid->Kd * (pid->Error - pid->LastError);

    // ������һ�����
    pid->LastError = pid->Error;

    // ������һ������
    pid->LastData = currentData;

    // ����PID���
    float output = pid->Out_P + pid->Out_I + pid->Out_D;

    return output;
}
//
// float PID_Position1(PID *pid, float currentData, float targetData) {
//    // ���㵱ǰ���
//    pid->Error = targetData - currentData;
//    // ���������
//    pid->Out_P = pid->Kp * pid->Error;
//    pid->Integral += pid->Error; // �ۼ����
//    pid->Out_I = pid->Ki * pid->Integral;
//    // �����޷�����
//    if (pid->Out_I > 200)
//    {
//        pid->Out_I = 200;
//    } else if (pid->Out_I < -200) {
//        pid->Out_I = -200;
//    }
//
//    // ����΢����
//    pid->Out_D = pid->Kd * (pid->Error - pid->LastError);
//
//    // ������һ�����
//    pid->LastError = pid->Error;
//
//    // ������һ������
//    pid->LastData = currentData;
//
//
//    // ����PID���
//    float output = pid->Out_P + pid->Out_I + pid->Out_D;
//
//    return output;
//}

// Bang-Bang���ƺ���
// float bangBangControl(float e, float epsilon, float Umax) {
//    if (e > epsilon) {
//        return Umax;
//    } else if (e < -epsilon) {
//        return -Umax;
//    } else {
//        return 0; // ������ڿ�������ʱ�����Ϊ0
//    }
//}
//// Bang-Bang-PID�������ƺ���
// float bangBangPIDControl(PID *pid, float currentData, float targetData, float epsilon, float Umax) {
//     float e = targetData - currentData; // �������
//     float bangBangOutput = bangBangControl(e, epsilon, Umax); // Bang-Bang�������
//
//     if (my_abs_float(e) > epsilon) {
//         return bangBangOutput; // �������ڿ�����ʱ������Bang-Bang����
//     } else {
//         return PID_Position(pid, currentData, targetData); // �����С�ڿ�����ʱ������PID����
//     }
// }
//
//
//
//
//
////bangbang_control
//// ����Bang-Bang-PID�������ƺ���
// double bangBangPIDControl(double e, double epsilon, double Umax, double Uset, double Kp, double Ki, double Kd, double prevError, double dt) {
//     double pidOutput;
//
//     if (e > epsilon) {
//         pidOutput = Umax;
//     } else if (e < -epsilon) {
//         pidOutput = -Umax;
//     } else {
//         pidOutput = pidControl(e, Kp, Ki, Kd, prevError, dt);
//     }
//
//     return pidOutput;
// }
