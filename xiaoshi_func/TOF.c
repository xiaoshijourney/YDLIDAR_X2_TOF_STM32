/* TOF CODE BEGIN Includes */
#include "stdbool.h"
#include "stdio.h"
#include "usart.h"
#include "TOF.h"
#include <math.h>
#include <string.h>
#include "OLED.h"
#include "usb_func.h"
#include "command.h"
/* TOF CODE BEGIN PV */

uint16_t TOF_Distance_L = 0;
uint16_t TOF_Distance_R = 0;

// 从环形队列中取出的有效指令
uint8_t TOF_DATA_L[COMMAND_LENGTH] = {0};
uint8_t TOF_DATA_R[COMMAND_LENGTH] = {0};

// 用于读写环形队列的数据，最长 20B
uint8_t TOF_DATA_L_Buffer[20] = {0};
uint8_t TOF_DATA_R_Buffer[20] = {0};



/* TOF CODE BEGIN */


void Update_TOF(void)
{
    HAL_UART_Receive_DMA(&TOF_USART_L, TOF_DATA_L_Buffer, 10);
    HAL_UART_Receive_DMA(&TOF_USART_R, TOF_DATA_R_Buffer, 10);
}

// 数据解析
void Decode_TOF_Data(void)
{
    // 尝试从 TOF_L 提取指令
    uint8_t len_L = Command_GetCommand(&TOFCmd_L, TOF_DATA_L);
    if (len_L == COMMAND_LENGTH)
    {
        // 解析 TOF_L 指令
        TOF_Distance_L = (uint16_t)(((TOF_DATA_L[3] << 24) + (TOF_DATA_L[4] << 16) + (TOF_DATA_L[5] << 8) + TOF_DATA_L[6]) / 100.0f);
    }

    // 尝试从 TOF_R 提取指令
    uint8_t len_R = Command_GetCommand(&TOFCmd_R, TOF_DATA_R);
    if (len_R == COMMAND_LENGTH)
    {
        // 解析 TOF_R 指令
        TOF_Distance_R = (uint16_t)(((TOF_DATA_R[3] << 24) + (TOF_DATA_R[4] << 16) + (TOF_DATA_R[5] << 8) + TOF_DATA_R[6]) / 100.0f);
    }
}


