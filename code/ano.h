/*
 * ano.h
 *
 *  Created on: 2023Äê4ÔÂ11ÈÕ
 *      Author: HP
 */


#ifndef ANO_H
#define ANO_H

#include "zf_common_headfile.h"

#define BYTE0(dwTemp)       ( *( (char *)(&dwTemp)) )
#define BYTE1(dwTemp)       ( *( (char *)(&dwTemp) + 1) )
#define BYTE2(dwTemp)       ( *( (char *)(&dwTemp) + 2) )
#define BYTE3(dwTemp)       ( *( (char *)(&dwTemp) + 3) )

//void Usart_Send(uint8_t *data, uint8_t length);
//void ANO_DT_Send_Data(uint8_t *dataToSend , uint8_t length);
void sent_data(int A , int B , int C , int D , int E , int F , int G , uint16 H ,uint8 I , uint8 J);

#endif

