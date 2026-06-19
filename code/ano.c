/*
 * ano.c
 *
 *  Created on: 2023年4月11日
 *      Author: HP
 */

#include "ano.h"
#include"zf_common_headfile.h"


//赛曙demo

uint8 BUFF[40];
/*
void Usart_Send(uint8_t *data, uint8_t length)
{
    uint8_t  i;
    for(i=0;i<length;i++)
    {
     HAL_UART_Transmit_IT(&huart1, (data+i), sizeof((data+i)));

    }
}
*/
/*
void ANO_DT_Send_Data(uint8_t *dataToSend , uint8_t length)
{
    //Usart_Send(BUFF, length);
    uint8_t  i;

  HAL_UART_Transmit_DMA(&huart1, dataToSend, length);

}
*/

void sent_data(int A , int B , int C , int D , int E , int F , int G , uint16 H ,uint8 I , uint8 J)
{
    int i;
    uint8 sumcheck = 0;
    uint8 addcheck = 0;
    uint8 _cnt=0;
    BUFF[_cnt++]=0xAA;//帧头
    BUFF[_cnt++]=0xFF;//目标地址
    BUFF[_cnt++]=0XF1;//功能码
    BUFF[_cnt++]=0x20;//数据长度
    BUFF[_cnt++]=BYTE0(A);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE1(A);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE2(A);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE3(A);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE0(B);
    BUFF[_cnt++]=BYTE1(B);
    BUFF[_cnt++]=BYTE2(B);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE3(B);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE0(C);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE1(C);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE2(C);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE3(C);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE0(D);
    BUFF[_cnt++]=BYTE1(D);
    BUFF[_cnt++]=BYTE2(D);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE3(D);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE0(E);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE1(E);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE2(E);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE3(E);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE0(F);
    BUFF[_cnt++]=BYTE1(F);
    BUFF[_cnt++]=BYTE2(F);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE3(F);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE0(G);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE1(G);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE2(G);//数据内容,小段模式，低位在前
    BUFF[_cnt++]=BYTE3(G);//需要将字节进行拆分，调用上面的宏定义即可。
    BUFF[_cnt++]=BYTE0(H);
    BUFF[_cnt++]=BYTE1(H);
    BUFF[_cnt++]=I;
    BUFF[_cnt++]=J;
    for(i=0;i<BUFF[3]+4;i++)
    {
        sumcheck+=BUFF[i];
        addcheck+=sumcheck;
    }
    BUFF[_cnt++]=sumcheck;
    BUFF[_cnt++]=addcheck;
    //wireless_uart_send_buff(BUFF, _cnt);
    uart_write_buffer(UART_2, BUFF, _cnt);
}


/*Send_Data函数是协议中所有发送数据功能使用到的发送函数*/
//移植时，用户应根据自身应用的情况，根据使用的通信方式，实现此函数，这里就采用有线连接，发送至串口2了



