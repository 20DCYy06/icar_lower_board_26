# Lower Board Stable V1

本版本为下位机第一版稳定代码。

## 已确认功能

- 50% 中位双向 PWM 电机控制
- `Motor_ctrl(0)` 输出 PWM 中位，电机停止
- `Motor_ctrl(+x/-x)` 表示相对中位正反向输出
- 上位机正速度对应车辆前进
- 编码器方向与车辆前进方向一致
- 已加入 duty 输出斜坡，减轻落地闭环时传动冲击

## 重要参数

- `PWM_DUTY_MAX = 20000`
- `MOTOR_PWM_NEUTRAL = 10000`
- `Motor_limit = 3000`
- `MOTOR_FORWARD_SIGN = -1`
- `ENCODER_FORWARD_SIGN = 1`

## 注意事项

不要直接把 `Motor_limit` 放到 20000。
调 PID 前必须先确认：
- speed > 0 时车前进
- encoder_speed > 0
- speed = 0 时电机停止