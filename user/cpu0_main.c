#include "isr_config.h"
#include "zf_common_headfile.h"
#include "control.h"
#include "isr.h"
#include "time.h"
#pragma section all "cpu0_dsram"
// 完模--迷宫巡线下位机
// 机械参数
#define ReductionRatio 2.7f
#define EncoderLine 512.0f
#define DiameterWheel 0.064f
#define MOTOR_CONTROL_CYCLE 0.01f
// 电控引脚
#define PWM_CH1 (ATOM2_CH1_P11_2)
#define PWM_CH2 (ATOM2_CH2_P11_3)

#define PWM_CH3 (ATOM1_CH1_P33_9)
pwm_channel_enum channel_list[2] = {PWM_CH1, PWM_CH2};
// 通信引脚
#define UART_INDEX (DEBUG_UART_INDEX)       // 默认 UART_0
#define UART_BAUDRATE (DEBUG_UART_BAUDRATE) // 默认 115200
#define UART_TX_PIN (DEBUG_UART_TX_PIN)     // 默认 UART0_TX_P14_0
#define UART_RX_PIN (DEBUG_UART_RX_PIN)     // 默认 UART0_RX_P14_1
// 外设引脚
#define LED2 (P20_8)
#define LED3 (P20_9)
#define LED4 (P21_5)
#define KEY_1 (P22_3)
#define BUZZER_PIN (P11_11)

// 上位机UART协议（对齐 include/com/uart.hpp）
#define USB_FRAME_HEAD (0x42)
#define USB_FRAME_LENMIN (4)
#define USB_FRAME_LENMAX (20)
#define USB_ADDR_HEART (0)
#define USB_ADDR_CARCTRL (1)
#define USB_ADDR_BUZZER (4)
#define USB_ADDR_KEY (0x10)
#define USB_ADDR_TELEMETRY (0x20)

// 上位机控制语义保持不变：speed=float, servo=1100~1900
#define UPPER_SERVO_MIN (1100)
#define UPPER_SERVO_MID (1500)
#define UPPER_SERVO_MAX (1900)

// 下位机实际舵机PWM，后续换车/换舵机只调这里
#define SERVO_PWM_MIN (6300)
#define SERVO_PWM_MID (8925)
#define SERVO_PWM_MAX (11500)

// 电机速度闭环目标：0为停车，正数为车轮正向，负数为车轮反向
#define SPEED_RAW_STOP (0)
#define SPEED_RAW_MAX (100)
#define SPEED_RAW_SCALE (100.0f)
#define SPEED_TARGET_SIGN (1.0f)
#define SPEED_STEP_PER_10MS (5)

#define COMM_TIMEOUT_MS (500)
#define TELEMETRY_PERIOD_MS (100)
#define KEY_DEBOUNCE_MS (25)

#define STALL_TARGET_TH (30)
#define STALL_ENCODER_TH (3)
#define STALL_DUTY_TH (1200)
#define STALL_COUNT_LIMIT (30) // 30 * 10ms = 300ms
#define COMM_ERROR_STALL (3)

typedef enum
{
    COMM_IDLE = 0,
    COMM_RUNNING = 1,
    COMM_LOST = 2,
} comm_state_t;

typedef union
{
    uint8 bytes[4];
    float value;
} float_bytes_t;

typedef union
{
    uint8 bytes[2];
    uint16 value;
} uint16_bytes_t;

// 变量
uint8 get_data = 0;
bool key_state = 0;
volatile uint16 servo_target = SERVO_PWM_MID; // 现在保存最终舵机PWM
// uint16 servo_target = 1050;
uint8 data_buffer[32];
uint8 data_len;
// static int i = 0;
// static int j = 0;
extern motor motor1;
static volatile int speed = SPEED_RAW_STOP;
static volatile int speed_target_ramped = SPEED_RAW_STOP;
bool keystate = 0;
float lucheng = 0;
int Position = 0;
static volatile uint32 system_ms = 0;
static volatile uint32 last_drive_ms = 0;
static uint32 last_telemetry_ms = 0;
static volatile uint8 comm_state = COMM_IDLE;
static volatile uint8 comm_error = 0;
static volatile uint8 buzzer_request = 0;
static volatile uint8 motor_fault = 0;
static uint16 stall_count = 0;
int now_position = 0;
bool location_count = false;
// 速度控制变量
int sp_count = 0;
int temp_sp = 0;

int now1_position = 0;
bool location_count1 = false;

static int limit_int(int value, int min, int max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

static int abs_int(int value)
{
    return value < 0 ? -value : value;
}

static uint16 map_upper_servo_to_pwm(uint16 upper_servo)
{
    int pwm;
    upper_servo = (uint16)limit_int(upper_servo, UPPER_SERVO_MIN, UPPER_SERVO_MAX);

    if (upper_servo <= UPPER_SERVO_MID)
    {
        pwm = SERVO_PWM_MID -
              (int)((uint32)(UPPER_SERVO_MID - upper_servo) *
                    (SERVO_PWM_MID - SERVO_PWM_MIN) /
                    (UPPER_SERVO_MID - UPPER_SERVO_MIN));
    }
    else
    {
        pwm = SERVO_PWM_MID +
              (int)((uint32)(upper_servo - UPPER_SERVO_MID) *
                    (SERVO_PWM_MAX - SERVO_PWM_MID) /
                    (UPPER_SERVO_MAX - UPPER_SERVO_MID));
    }

    return (uint16)limit_int(pwm, SERVO_PWM_MIN, SERVO_PWM_MAX);
}

static int map_upper_speed_to_raw(float upper_speed)
{
    int raw;
    if (upper_speed > -0.001f && upper_speed < 0.001f)
        return SPEED_RAW_STOP;

    raw = (int)(upper_speed * SPEED_RAW_SCALE * SPEED_TARGET_SIGN);
    return limit_int(raw, -SPEED_RAW_MAX, SPEED_RAW_MAX);
}

static int ramp_to_target(int current, int target)
{
    if (target > current + SPEED_STEP_PER_10MS)
        return current + SPEED_STEP_PER_10MS;
    if (target < current - SPEED_STEP_PER_10MS)
        return current - SPEED_STEP_PER_10MS;
    return target;
}

static uint8 checksum_sum(uint8 *buff, uint8 length_without_checksum)
{
    uint8 check = 0;
    uint8 i;
    for (i = 0; i < length_without_checksum; i++)
        check += buff[i];
    return check;
}

static void send_key_frame(void)
{
    uint8 buff[USB_FRAME_LENMIN];

    buff[0] = USB_FRAME_HEAD;
    buff[1] = USB_ADDR_KEY;
    buff[2] = USB_FRAME_LENMIN;
    buff[3] = checksum_sum(buff, USB_FRAME_LENMIN - 1);

    uart_write_buffer(UART_INDEX, buff, USB_FRAME_LENMIN);
}

static void buzzer_start(uint8 sound)
{
    buzzer_request = sound;
}

static void motor_fault_clear(void)
{
    motor_fault = 0;
    stall_count = 0;
    speed = SPEED_RAW_STOP;
    speed_target_ramped = SPEED_RAW_STOP;
    comm_error = 0;
    Motor_Stop();
}

static void motor_stall_guard_update(void)
{
    if (abs_int(motor1.target_speed) > STALL_TARGET_TH &&
        abs_int(motor1.encoder_speed) < STALL_ENCODER_TH &&
        abs_int(motor1.duty) > STALL_DUTY_TH)
    {
        if (stall_count < STALL_COUNT_LIMIT)
            stall_count++;

        if (stall_count >= STALL_COUNT_LIMIT)
        {
            motor_fault = 1;
            stall_count = 0;
            speed = SPEED_RAW_STOP;
            speed_target_ramped = SPEED_RAW_STOP;
            servo_target = SERVO_PWM_MID;
            comm_error = COMM_ERROR_STALL;
            Motor_Stop();
            buzzer_start(2);
        }
    }
    else
    {
        stall_count = 0;
    }
}

static void buzzer_update(void)
{
    static uint8 active = 0;
    static uint8 output_on = 0;
    static uint8 remaining_on_count = 0;
    static uint16 on_ms = 0;
    static uint16 off_ms = 0;
    static uint32 next_ms = 0;
    uint8 request = buzzer_request;
    uint32 now = system_ms;

    if (request)
    {
        buzzer_request = 0;
        active = 1;
        output_on = 1;

        switch (request)
        {
        case 1: // BUZZER_OK
            remaining_on_count = 0;
            on_ms = 1000;
            off_ms = 800;
            break;
        case 2: // BUZZER_WARNNING
            remaining_on_count = 2;
            on_ms = 400;
            off_ms = 400;
            break;
        case 3: // BUZZER_FINISH
            remaining_on_count = 3;
            on_ms = 300;
            off_ms = 300;
            break;
        case 4: // BUZZER_DING
            remaining_on_count = 0;
            on_ms = 50;
            off_ms = 500;
            break;
        case 5: // BUZZER_START
            remaining_on_count = 1;
            on_ms = 900;
            off_ms = 900;
            break;
        default:
            active = 0;
            output_on = 0;
            gpio_set_level(BUZZER_PIN, GPIO_LOW);
            return;
        }

        gpio_set_level(BUZZER_PIN, GPIO_HIGH);
        next_ms = now + on_ms;
        return;
    }

    if (!active || now < next_ms)
        return;

    if (output_on)
    {
        gpio_set_level(BUZZER_PIN, GPIO_LOW);
        output_on = 0;
        if (remaining_on_count == 0)
        {
            active = 0;
            return;
        }
        next_ms = now + off_ms;
    }
    else
    {
        gpio_set_level(BUZZER_PIN, GPIO_HIGH);
        output_on = 1;
        remaining_on_count--;
        next_ms = now + on_ms;
    }
}

static void key_update(void)
{
    static uint8 last_raw_level = GPIO_HIGH;
    static uint8 stable_level = GPIO_HIGH;
    static uint8 press_sent = 0;
    static uint32 last_change_ms = 0;
    uint8 raw_level = gpio_get_level(KEY_1);

    if (raw_level != last_raw_level)
    {
        last_raw_level = raw_level;
        last_change_ms = system_ms;
        return;
    }

    if ((uint32)(system_ms - last_change_ms) < KEY_DEBOUNCE_MS)
        return;

    if (stable_level == raw_level)
        return;

    stable_level = raw_level;
    if (stable_level == GPIO_LOW)
    {
        if (!press_sent)
        {
            send_key_frame();
            press_sent = 1;
        }
    }
    else
    {
        press_sent = 0;
    }
}

static void send_telemetry(void)
{
    uint8 buff[20];
    int16_t target_send = (int16_t)limit_int(motor1.target_speed, -32768, 32767);
    int16_t encoder_send = (int16_t)limit_int(motor1.encoder_speed, -32768, 32767);
    int16_t encoder_raw_send = (int16_t)limit_int(motor1.encoder_raw, -32768, 32767);
    int16_t duty_send = (int16_t)limit_int(motor1.duty, -32768, 32767);
    int32_t total_send = (int32_t)motor1.total_encoder;

    buff[0] = USB_FRAME_HEAD;
    buff[1] = USB_ADDR_TELEMETRY;
    buff[2] = 20;
    buff[3] = (uint8)(target_send & 0xFF);
    buff[4] = (uint8)((target_send >> 8) & 0xFF);
    buff[5] = (uint8)(encoder_send & 0xFF);
    buff[6] = (uint8)((encoder_send >> 8) & 0xFF);
    buff[7] = (uint8)(encoder_raw_send & 0xFF);
    buff[8] = (uint8)((encoder_raw_send >> 8) & 0xFF);
    buff[9] = (uint8)(duty_send & 0xFF);
    buff[10] = (uint8)((duty_send >> 8) & 0xFF);
    buff[11] = (uint8)(servo_target & 0xFF);
    buff[12] = (uint8)((servo_target >> 8) & 0xFF);
    buff[13] = (uint8)(total_send & 0xFF);
    buff[14] = (uint8)((total_send >> 8) & 0xFF);
    buff[15] = (uint8)((total_send >> 16) & 0xFF);
    buff[16] = (uint8)((total_send >> 24) & 0xFF);
    buff[17] = comm_state;
    buff[18] = comm_error;
    buff[19] = checksum_sum(buff, 19);

    uart_write_buffer(UART_INDEX, buff, 20);
}

static void communication_guard_update(void)
{
    if ((uint32)(system_ms - last_drive_ms) > COMM_TIMEOUT_MS)
    {
        speed = SPEED_RAW_STOP;
        speed_target_ramped = SPEED_RAW_STOP;
        servo_target = SERVO_PWM_MID;
        Motor_Stop();
        if (comm_state == COMM_RUNNING)
            buzzer_start(2);
        comm_state = COMM_LOST;
    }
}

static void telemetry_update(void)
{
    if ((uint32)(system_ms - last_telemetry_ms) >= TELEMETRY_PERIOD_MS)
    {
        last_telemetry_ms = system_ms;
        send_telemetry();
    }
}

int core0_main(void)
{

    clock_init(); // 获取时钟频率<务必保留>
    debug_init(); // 初始化默认调试串口
    // 舵机初始化
    // 1150直行 --7590
    // 1550左打死--10230
    // 750右打死--4950

    // 1050直行 --6930
    // 1450左打死--9570
    // 650右打死--4290

    uint16 servo_mid = SERVO_PWM_MID;
    pwm_init(PWM_CH3, 330, servo_mid);

    //    uint16 servo_mid = 1050;
    //    pwm_init( PWM_CH3,50,servo_mid );

    uint16 servo_duty;
    // 按键/蜂鸣器初始化
    gpio_init(KEY_1, GPI, GPIO_HIGH, GPI_PULL_UP); // P22.3 默认高电平，上拉输入
    gpio_init(BUZZER_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    // 电机初始化
    Motor_Init();
    // 编码器初始化
    Encoder_Init();
    // 显示屏初始化
    // ips200_init(IPS200_TYPE_SPI);
    // 电控定时器初始化
    pit_ms_init(CCU60_CH0, 10);
    // 陀螺仪初始化
    // IMU_INIT();
    // 串口通信初始化
    uart_init(UART_INDEX, UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN); // 初始化串口
    uart_rx_interrupt(UART_INDEX, 1);                               // 开启 UART_INDEX 的接收中断
                                                                    ////    //IPS200屏幕
                                                                    //    ips200_show_string(0, 16*0, "Motor:");
                                                                    //    ips200_show_string(0, 16*2, "USART:");
                                                                    //    ips200_show_string(0, 16*4, "EncoderSpeed:");
                                                                    //    ips200_show_string(0, 16*6, "TargetSpeed:");
                                                                    //    ips200_show_string(0, 16*8, "ServoPWM:");
                                                                    //    ips200_show_string(0, 16*10, "ServoTarget:");
    cpu_wait_event_ready();                                         // 等待所有核心初始化完毕
    buzzer_start(5);
    /******************初始化完成提示音效**********************/
    //        gpio_set_level(BUZZER_PIN, GPIO_HIGH);
    //        system_delay_ms(70);
    //        gpio_toggle_level(BUZZER_PIN);
    //        system_delay_ms(70);
    //        gpio_toggle_level(BUZZER_PIN);
    //        system_delay_ms(70);
    //        gpio_toggle_level(BUZZER_PIN);
    //        system_delay_ms(70);
    //        gpio_toggle_level(BUZZER_PIN);
    //        system_delay_ms(70);
    //        gpio_toggle_level(BUZZER_PIN);
    //        system_delay_ms(70);
    //        gpio_set_level(BUZZER_PIN, GPIO_LOW);

    while (TRUE)
    {
        buzzer_update();
        communication_guard_update();
        telemetry_update();
        key_update();

        // IMU_SHOW();
        // 此处编写需要循环执行的代码
        //          ips200_show_uint(106, 16*0, j , 4);
        //          ips200_show_uint(106, 16*2, i, 4);
        //          ips200_show_uint(106, 16*4, motor1.encoder_speed, 4);
        //          ips200_show_uint(106, 16*6, motor1.target_speed, 4 );
        //          ips200_show_uint(106, 16*8, servo_duty, 5);
        //          ips200_show_uint(106, 16*10, servo_target, 5);
        /*********************舵机控制*******************************************/
        servo_duty = servo_target;

        if (servo_duty > SERVO_PWM_MAX)
        {
            servo_duty = SERVO_PWM_MAX;
        }
        if (servo_duty < SERVO_PWM_MIN)
        {
            servo_duty = SERVO_PWM_MIN;
        }
        // servo_duty = 2100 - servo_target;
        pwm_set_duty(PWM_CH3, servo_duty);
        // pwm_set_duty(PWM_CH3,  6930);
        /*******************发车 //暂时没用***********************************************************/
        //          if( !gpio_get_level(KEY_1))         // 获取 KEYx 电平为低
        //          {
        //              keystate = !keystate;
        //              system_delay_ms(20);
        //              while(!gpio_get_level(KEY_1));
        //          }

        // 编码器记路程，状态回传统一到0x42 telemetry
        if (motor1.total_encoder - temp_sp > 10 && sp_count >= 20) // 走路一段距离之后此次停车状态结束、数据清空
        {
            temp_sp = 0;
            sp_count = 0;
        }
        // VOFA+调试
        //          if(keystate)
        //          {
        //              Position = 0;
        //              //speed =1501;
        //              //motor1.total_encoder = 0;
        //          }
        //          if(!keystate)
        //          {
        //              Position = 2000;
        //              //speed =100;
        //          }
        // Motor_ctrl(2000);
        //********************速度控制解析*****************************************************
        // printf("%d,%d\n", motor1.encoder_speed, speed);
        // printf("%d,%d\n", motor1.total_encoder, 2000);
        // printf("%d\n",(int)Z_360 );
        // 此处编写需要循环执行的代码
    }
}
//------------------------------------------------------------------------------------------------------------------
// 函数简介       UART_INDEX 的接收中断处理函数 这个函数将在 UART_INDEX 对应的中断调用
// 参数说明       void
// 返回参数       void
// 使用示例       uart_rx_interrupt_handler();
//-------------------------------------------------------------------------------------------------------------------
void uart_rx_interrupt_handler(void)
{
    static uint8 rx_index = 0; // 0 idle, otherwise receiving USB 0x42 frame
    static uint8 rx_expected = USB_FRAME_LENMIN;
    static uint8 rx_buff[USB_FRAME_LENMAX];

    if (uart_query_byte(UART_INDEX, &get_data)) // 将接收到的数据写入data
    {
        if (rx_index == 0)
        {
            if (get_data == USB_FRAME_HEAD)
            {
                rx_expected = USB_FRAME_LENMIN;
                rx_buff[rx_index++] = get_data;
            }
            return;
        }

        if (rx_index >= USB_FRAME_LENMAX)
        {
            rx_index = 0;
            return;
        }

        rx_buff[rx_index++] = get_data;

        if (rx_index == 3)
        {
            rx_expected = rx_buff[2];
            if (rx_expected < USB_FRAME_LENMIN || rx_expected > USB_FRAME_LENMAX)
            {
                comm_error = motor_fault ? COMM_ERROR_STALL : 1;
                rx_index = 0;
                return;
            }
        }

        if (rx_index >= rx_expected)
        {
            uint8 check = checksum_sum(rx_buff, rx_expected - 1);
            if (check == rx_buff[rx_expected - 1])
            {
                switch (rx_buff[1])
                {
                case USB_ADDR_HEART:
                    if (motor_fault)
                        comm_error = COMM_ERROR_STALL;
                    else
                        comm_error = 0;
                    break;

                case USB_ADDR_CARCTRL:
                    if (rx_expected == 10)
                    {
                        float_bytes_t speed_u;
                        uint16_bytes_t servo_u;
                        int parsed_speed;
                        uint16 parsed_servo;
                        uint8 i;
                        for (i = 0; i < 4; i++)
                            speed_u.bytes[i] = rx_buff[i + 3];
                        servo_u.bytes[0] = rx_buff[7];
                        servo_u.bytes[1] = rx_buff[8];

                        parsed_speed = map_upper_speed_to_raw(speed_u.value);
                        parsed_servo = map_upper_servo_to_pwm(servo_u.value);
                        last_drive_ms = system_ms;
                        comm_state = COMM_RUNNING;

                        if (motor_fault)
                        {
                            if (parsed_speed == SPEED_RAW_STOP)
                            {
                                motor_fault_clear();
                                servo_target = parsed_servo;
                            }
                            else
                            {
                                speed = SPEED_RAW_STOP;
                                speed_target_ramped = SPEED_RAW_STOP;
                                servo_target = SERVO_PWM_MID;
                                comm_error = COMM_ERROR_STALL;
                                Motor_Stop();
                            }
                        }
                        else
                        {
                            speed = parsed_speed;
                            servo_target = parsed_servo;
                            comm_error = 0;
                        }
                    }
                    break;

                case USB_ADDR_BUZZER:
                    if (rx_expected == 5)
                    {
                        buzzer_start(rx_buff[3]);
                        comm_error = motor_fault ? COMM_ERROR_STALL : 0;
                    }
                    break;

                default:
                    break;
                }
            }
            else
            {
                comm_error = motor_fault ? COMM_ERROR_STALL : 2;
            }

            rx_index = 0;
        }
    }
}
IFX_INTERRUPT(uart0_rx_isr, 0, UART0_RX_INT_PRIO)
{
    interrupt_global_enable(0);  // 开启中断嵌套·3
    uart_rx_interrupt_handler(); // 串口接收处理
}

IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0); // 开启中断嵌套
    pit_clear_flag(CCU60_CH0);
    system_ms += 10;

    Encoder_Data_Get();

    if (motor_fault)
    {
        speed = SPEED_RAW_STOP;
        speed_target_ramped = SPEED_RAW_STOP;
        servo_target = SERVO_PWM_MID;
        comm_error = COMM_ERROR_STALL;
        Motor_Stop();
        return;
    }

    // 速度执行
    if (speed == SPEED_RAW_STOP)
    {
        speed_target_ramped = SPEED_RAW_STOP;
        Motor_Stop();
        sp_count = 0;
        temp_sp = motor1.total_encoder;
        location_count = false;
        location_count1 = false;
    }
    else if (speed != 3000 && speed != 5000)
    {
        speed_target_ramped = ramp_to_target(speed_target_ramped, speed);

        if (speed_target_ramped == SPEED_RAW_STOP)
            Motor_Stop();
        else
            Motor_Control(speed_target_ramped);

        location_count = false;
    }

    if (speed == 3000)
    {
        speed_target_ramped = SPEED_RAW_STOP;
        if (!location_count)
        {
            now_position = motor1.total_encoder;
            location_count = true;
        }
        Motor_Position_Control(now_position + 800);
    }
    else if (speed == 5000)
    {
        speed_target_ramped = SPEED_RAW_STOP;
        if (!location_count1)
        {
            now1_position = motor1.total_encoder;
            location_count1 = true;
        }
        Motor_Position_Control(now_position);
    }

    motor_stall_guard_update();
    //  Motor_Speed_Control(speed);
    // Motor_Position_Control(Position);
}
////********************************************************************

#pragma section all restore
// **************************** 代码区域 **********************
