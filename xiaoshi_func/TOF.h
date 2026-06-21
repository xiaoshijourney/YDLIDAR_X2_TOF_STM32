#ifndef _TOF_H_
#define _TOF_H_
#include "stdint.h"
#include "stdbool.h"



extern uint16_t TOF_Distance_L;
extern uint16_t TOF_Distance_R;

extern uint8_t TOF_DATA_L_Buffer[20];
extern uint8_t TOF_DATA_R_Buffer[20];


// TOF 连接的串口
#define TOF_USART_L huart2
#define TOF_USART_R huart3

// 用户使用函数
extern void Update_TOF(void);
extern void Decode_TOF_Data(void);
#endif
