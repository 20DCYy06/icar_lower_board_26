#include "isr_config.h"
#include "zf_common_headfile.h"
#include "isr.h"
#include "time.h"
#pragma section all "cpu0_dsram"
//完模--迷宫巡线下位机
//机械参数
#define ReductionRatio          2.7f                      
#define EncoderLine             512.0f                    
#define DiameterWheel           0.064f                    
#define MOTOR_CONTROL_CYCLE     0.01f
//电控引脚
#define PWM_CH1                 (ATOM2_CH1_P11_2)
#define PWM_CH2                 (ATOM2_CH2_P11_3)


#define PWM_CH3                 (ATOM1_CH1_P33_9)
pwm_channel_enum channel_list[2] = {PWM_CH1, PWM_CH2};
//通信引脚
#define UART_INDEX              (DEBUG_UART_INDEX   )                           // 默认 UART_0
#define UART_BAUDRATE           (DEBUG_UART_BAUDRATE)                           // 默认 115200
#define UART_TX_PIN             (DEBUG_UART_TX_PIN  )                           // 默认 UART0_TX_P14_0
#define UART_RX_PIN             (DEBUG_UART_RX_PIN  )                           // 默认 UART0_RX_P14_1
//外设引脚
#define LED2                    (P20_8)
#define LED3                    (P20_9)
#define LED4                    (P21_5)
#define KEY_1                   (P22_3)
#define BUZZER_PIN              (P11_11)
//变量
uint8 uart_get_data[32];                        // 串口接收数据缓冲区
uint8 fifo_get_data[32];                        // fifo 输出读出缓冲区
uint8  get_data = 0 ;
bool key_state = 0;
uint32 fifo_data_count = 0;                     // fifo 数据个数
fifo_struct uart_data_fifo;
uint16 servo_target = 6930;
//uint16 servo_target = 1050;
uint8 data_buffer[32];
uint8 data_len;
//static int i = 0;
//static int j = 0;
extern motor motor1;
static int speed=1501;
unsigned char hexd[2] = { 0x00, 0x00 };
bool keystate=0;
float lucheng = 0;
uint32_t position = 0;
int Position = 0;
static int jishu = 0;
int now_position = 0;
bool location_count =false;
//速度控制变量
int sp_count = 0 ;
int temp_sp = 0;


int now1_position = 0;
bool location_count1 = false;
void julifasong(void);

int core0_main(void)
{


    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口
    //舵机初始化
    //1150直行 --7590
    //1550左打死--10230
    //750右打死--4950

    //1050直行 --6930
    //1450左打死--9570
    //650右打死--4290



    uint16 servo_mid = 6930;
    pwm_init( PWM_CH3,330,servo_mid );


//    uint16 servo_mid = 1050;
//    pwm_init( PWM_CH3,50,servo_mid );

    uint16 servo_duty;
   //按键初始化
    //gpio_init(KEY_1, GPI, GPIO_HIGH, GPI_PULL_UP);           // 初始化 KEY1 输入 默认高电平 上拉输入
   //电机初始化
    Motor_Init();
    //编码器初始化
    Encoder_Init();
    //显示屏初始化
    //ips200_init(IPS200_TYPE_SPI);
    //电控定时器初始化
    pit_ms_init(CCU60_CH0,10);
    //陀螺仪初始化
    //IMU_INIT();
    //串口通信初始化
    fifo_init(&uart_data_fifo, FIFO_DATA_8BIT, uart_get_data, 32);              // 初始化 fifo 挂载缓冲区
    uart_init(UART_INDEX, UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN);             // 初始化串口
    uart_rx_interrupt(UART_INDEX, 1);                                           // 开启 UART_INDEX 的接收中断
////    //IPS200屏幕
//    ips200_show_string(0, 16*0, "Motor:");
//    ips200_show_string(0, 16*2, "USART:");
//    ips200_show_string(0, 16*4, "EncoderSpeed:");
//    ips200_show_string(0, 16*6, "TargetSpeed:");
//    ips200_show_string(0, 16*8, "ServoPWM:");
//    ips200_show_string(0, 16*10, "ServoTarget:");
    cpu_wait_event_ready();         // 等待所有核心初始化完毕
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

	      //IMU_SHOW();
	    // 此处编写需要循环执行的代码
//          ips200_show_uint(106, 16*0, j , 4);
//          ips200_show_uint(106, 16*2, i, 4);
//          ips200_show_uint(106, 16*4, motor1.encoder_speed, 4);
//          ips200_show_uint(106, 16*6, motor1.target_speed, 4 );
//          ips200_show_uint(106, 16*8, servo_duty, 5);
//          ips200_show_uint(106, 16*10, servo_target, 5);
/*********************舵机控制*******************************************/
          servo_duty = 13860 - servo_target;

          if(servo_duty>9570){servo_duty=9570;}//最右边
          if(servo_duty<4290){servo_duty=4290;}//最左边
	         // servo_duty = 2100 - servo_target;
              pwm_set_duty(PWM_CH3,  servo_duty);
         // pwm_set_duty(PWM_CH3,  6930);
/*******************发车 //暂时没用***********************************************************/
//          if( !gpio_get_level(KEY_1))         // 获取 KEYx 电平为低
//          {
//              keystate = !keystate;
//              system_delay_ms(20);
//              while(!gpio_get_level(KEY_1));
//          }

          //编码器记路程
              jishu++;
              position = (uint32_t)lucheng;
              if(jishu>14)
              {
                 // printf("%d,\n",motor1.total_encoder);
                 julifasong();
                // j++;

              }
              if(motor1.total_encoder-temp_sp>10&&sp_count>=20)//走路一段距离之后此次停车状态结束、数据清空
              {
                  temp_sp=0;
                  sp_count = 0;
              }
              //VOFA+调试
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
        //printf("%d,%d\n", motor1.encoder_speed, speed);
         // printf("%d,%d\n", motor1.total_encoder, 2000);
          //printf("%d\n",(int)Z_360 );
           // 此处编写需要循环执行的代码
    }
}
void julifasong(void)
{
    uint8_t buff[5];
    buff[0] = 0xF2;
    buff[1] =0xE2;
    buff[2] =(uint8_t)((position >> 8) & 0xFF);
    buff[3] = (uint8_t)(position & 0xFF);
    buff[4] =0xE3 ;
    uart_write_buffer(UART_0, buff, 5);
}
//------------------------------------------------------------------------------------------------------------------
// 函数简介       UART_INDEX 的接收中断处理函数 这个函数将在 UART_INDEX 对应的中断调用
// 参数说明       void
// 返回参数       void
// 使用示例       uart_rx_interrupt_handler();
//-------------------------------------------------------------------------------------------------------------------
void uart_rx_interrupt_handler (void)
{
    static uint8 receivestart = 0;
    if(uart_query_byte(UART_INDEX, &get_data))         //将接收到的数据写入data
    {
        if(   get_data == 0x66  && !receivestart)
        {
            receivestart = 1;
            fifo_write_buffer(&uart_data_fifo, &get_data, 1);                          // 将数据写入 fifo 中
        }
        else if(receivestart)
        {
            fifo_write_buffer(&uart_data_fifo, &get_data, 1);
        }

        fifo_data_count = fifo_used(&uart_data_fifo);                           // 查看 fifo 是否有数据
        if(fifo_data_count == 11)      //10                                          // 读取到数据了
        {
            //j++;
            fifo_read_buffer(&uart_data_fifo, fifo_get_data, &fifo_data_count, FIFO_READ_AND_CLEAN);    // 将 fifo 中数据读出并清空 fifo 挂载的缓冲

            hexd[0] = fifo_get_data[4];
            hexd[1] = fifo_get_data[3];

            speed = *(int16_t *)hexd;
            servo_target = fifo_get_data[5]*16*16 + fifo_get_data[6] ;

            receivestart = 0;
           // i++;
        }
    }
}
IFX_INTERRUPT(uart0_rx_isr, 0, UART0_RX_INT_PRIO)
{
    interrupt_global_enable(0);                     // 开启中断嵌套·3
    uart_rx_interrupt_handler();                    // 串口接收处理

}

IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);                     // 开启中断嵌套
    pit_clear_flag(CCU60_CH0);
    Encoder_Data_Get();

//    //倒车逻辑
    if(speed>1500 && speed!=3000 && speed !=5000)
    {
       speed = (1500-speed);
    }

    //速度执行
    if(speed!=0&&speed!=3000&& speed !=5000)
    {
        Motor_Control(speed);
        location_count = false;
    }
    else if(speed==0&&sp_count<20)
    {
        Motor_Control(-60);
        sp_count++;
    }
    else if(speed==0&&sp_count>=20)
    {
        temp_sp = motor1.total_encoder;
        Motor_Control(0);
    }

    if(speed==3000)
    {
        if(!location_count)
        {
            now_position = motor1.total_encoder;
            location_count = true;
        }
        Motor_Position_Control(now_position+800);
    }
    else if(speed == 5000)
    {
        if(!location_count1)
         {
             now1_position = motor1.total_encoder;
             location_count1 = true;
         }
        Motor_Position_Control(now_position);
    }
  //  Motor_Speed_Control(speed);
   // Motor_Position_Control(Position);

}
////********************************************************************

#pragma section all restore
// **************************** 代码区域 **********************
