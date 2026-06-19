/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu1_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.8.0
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
#pragma section all "cpu1_dsram"
// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU1的RAM中


// 工程导入到软件之后，应该选中工程然后点击refresh刷新一下之后再编译
// 工程默认设置为关闭优化，可以自己右击工程选择properties->C/C++ Build->Setting
// 然后在右侧的窗口中找到C/C++ Compiler->Optimization->Optimization level处设置优化等级
// 一般默认新建立的工程都会默认开2级优化，因此大家也可以设置为2级优化

// 对于TC系列默认是不支持中断嵌套的，希望支持中断嵌套需要在中断内使用 enableInterrupts(); 来开启中断嵌套
// 简单点说实际上进入中断后TC系列的硬件自动调用了 disableInterrupts(); 来拒绝响应任何的中断，因此需要我们自己手动调用 enableInterrupts(); 来开启中断的响应。


// **************************** 代码区域 ****************************
void core1_main(void)
{
    disable_Watchdog();                     // 关闭看门狗
    interrupt_global_enable(0);             // 打开全局中断
    // 此处编写用户代码 例如外设初始化代码等




    // 此处编写用户代码 例如外设初始化代码等

    cpu_wait_event_ready();                 // 等待所有核心初始化完毕
    while (TRUE)
    {
        // 此处编写需要循环执行的代码




        // 此处编写需要循环执行的代码
    }
}
#pragma section all restore




//void uart_rx_interrupt_handler (void)
//{
//    static uint8 receivestart = 0;
//    //get_data = uart_read_byte(UART_INDEX);                                      // 接收数据 while 等待式 不建议在中断使用
//    // 接收数据 查询式 有数据会返回 TRUE 没有数据会返回 FALSE
//    if(uart_query_byte(UART_INDEX, get_data))
//    {
////        if( get_data[0] == 0xF1  &&  get_data[1] == 0xE1  && !receivestart)       //0x66
//        if( get_data[0] == 0xF1  &&  get_data[1] == 0xE1  && !receivestart)
//        {
//            receivestart = 1;
//            fifo_write_buffer(&uart_data_fifo, get_data, 2);          // &get_data                // 将数据写入 fifo 中
//        }
//        else if(receivestart)
//        {
//            fifo_write_buffer(&uart_data_fifo, get_data, 2);
//        }
//
//        fifo_data_count = fifo_used(&uart_data_fifo);                           // 查看 fifo 是否有数据
//        if(fifo_data_count == 8)      //10                                          // 读取到数据了
//        {
//            fifo_read_buffer(&uart_data_fifo, fifo_get_data, &fifo_data_count, FIFO_READ_AND_CLEAN);    // 将 fifo 中数据读出并清空 fifo 挂载的缓冲
////            if(check == CRC_CHECK)
//
//            hexd[0] = fifo_get_data[1];
//            hexd[1] = fifo_get_data[2];
////          hexd[2] = fifo_get_data[5];
////          hexd[3] = fifo_get_data[6];
//            servo_target = fifo_get_data[3]+fifo_get_data[4]*16*16;
//
//            uart_write_string(UART_INDEX, "\r\nUART get data:");                // 输出测试信息
//            uart_write_buffer(UART_INDEX, fifo_get_data, fifo_data_count);      // 将读取到的数据发送出去
//
//            receivestart = 0;
//        }
//        //fifo_clear(&uart_data_fifo);
//    }
//}
//
//
//
