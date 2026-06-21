#include "command.h"
#include "LIDAR.h"
#include "TOF.h"
#include <string.h>
#include "usart.h"

uint8_t TOF_L_RESV_TIMEOUT = 0, TOF_R_RESV_TIMEOUT = 0, LIDAR_RESV_TIMEOUT = 0;



//AFFA + LIDAR360B + TOFL1B + TOFR1B + DIR1B + USER3B + BEEB = 370
uint16_t SPI_DATA[190] = {0};

// TOF_L 队列实例定义
TOFCmd_t TOFCmd_L = {0};  
// TOF_R 队列实例定义
TOFCmd_t TOFCmd_R = {0};  


/**
 * @brief 增加读索引（带队列参数）
 * @param queue 队列实例指针
 * @param length 要增加的长度
 */
void Command_AddReadIndex(TOFCmd_t *queue, uint8_t length) {
    queue->readIndex += length;
    queue->readIndex %= BUFFER_SIZE;
}


/**
 * @brief 按索引读取数据（带队列参数）
 * @param queue 队列实例指针
 * @param i 要读取的数据索引
 * @return 对应位置的数据
 */
uint8_t Command_Read(TOFCmd_t *queue, uint8_t i) {
    uint8_t index = i % BUFFER_SIZE;
    return queue->buffer[index];
}


/**
 * @brief 获取未处理数据长度（带队列参数）
 * @param queue 队列实例指针
 * @return 未处理数据长度 
 *         - 0: 缓冲区空
 *         - 1~BUFFER_SIZE-1: 正常未处理长度
 *         - BUFFER_SIZE: 缓冲区满
 */
uint8_t Command_GetLength(TOFCmd_t *queue) {
    return (queue->writeIndex + BUFFER_SIZE - queue->readIndex) % BUFFER_SIZE;
}


/**
 * @brief 获取缓冲区剩余空间（带队列参数）
 * @param queue 队列实例指针
 * @return 剩余空间 
 *         - 0: 缓冲区满
 *         - 1~BUFFER_SIZE-1: 正常剩余空间
 *         - BUFFER_SIZE: 缓冲区空
 */
uint8_t Command_GetRemain(TOFCmd_t *queue) {
    return BUFFER_SIZE - Command_GetLength(queue);
}


/**
 * @brief 向缓冲区写入数据（带队列参数）
 * @param queue 队列实例指针
 * @param data  要写入的数据指针
 * @param length 要写入的数据长度
 * @return 实际写入的数据长度（0表示空间不足未写入）
 */
uint8_t Command_Write(TOFCmd_t *queue, uint8_t *data, uint8_t length) {
    // 剩余空间不足，直接返回0
    if (Command_GetRemain(queue) < length) {
        return 0;
    }

    // 分情况拷贝数据（处理环形缓冲区跨边界）
    if (queue->writeIndex + length < BUFFER_SIZE) {
        memcpy(queue->buffer + queue->writeIndex, data, length);
        queue->writeIndex += length;
    } else {
        uint8_t firstPartLen = BUFFER_SIZE - queue->writeIndex;
        memcpy(queue->buffer + queue->writeIndex, data, firstPartLen);
        memcpy(queue->buffer, data + firstPartLen, length - firstPartLen);
        queue->writeIndex = length - firstPartLen;
    }
    return length;
}


/**
 * @brief 尝试获取一条指令（带队列参数）
 * @param queue   队列实例指针
 * @param command 指令存放缓冲区指针
 * @return 获取到的指令长度（0表示未找到完整指令）
 */
uint8_t Command_GetCommand(TOFCmd_t *queue, uint8_t *command) {
    while (1) {
        // 数据长度不足指令长度，直接退出
        uint8_t currLen = Command_GetLength(queue);
        if (currLen < COMMAND_LENGTH) {
            return 0;
        }

        // 校验帧头、帧尾等格式（根据实际协议调整）
        if (Command_Read(queue, queue->readIndex) != 0xAC ||
            Command_Read(queue, queue->readIndex + 1) != 0xCA ||
            Command_Read(queue, queue->readIndex + 8) != 0xDC ||
            Command_Read(queue, queue->readIndex + 9) != 0xCD ||
            Command_Read(queue, queue->readIndex + 7) == 0x00
        ) {
            // 格式不符，跳过1字节继续找
            Command_AddReadIndex(queue, 1);
            continue;
        }

        // 找到完整指令，拷贝并移动读索引
        for (uint8_t i = 0; i < COMMAND_LENGTH; i++) {
            command[i] = Command_Read(queue, queue->readIndex + i);
        }
        Command_AddReadIndex(queue, COMMAND_LENGTH);
        return COMMAND_LENGTH;
    }
}

void SPI_Data_Init(void)
{
    SPI_DATA[0] = Frame_B, SPI_DATA[189] = Frame_E;
}

void SPI_Encode_Data(void)
{
    //更新90-270度的数据
    memcpy(SPI_DATA + 1, LIDAR_DISTANCE + 90, 180 * sizeof(uint16_t));
    //更新YAW
    SPI_DATA[181] = Lidar_Dir;
    //更新TOF_LR
    SPI_DATA[182] = TOF_Distance_L, SPI_DATA[183] = TOF_Distance_R;
}

void Check_TimeOut(void)
{
    if(LIDAR_RESV_TIMEOUT > 20)
    {
        memset(SPI_DATA + 1, 0xFFFF, 180 * sizeof(uint16_t));
        //更新YAW
        SPI_DATA[181] = 0xFFFF;
        MX_USART1_UART_Init();
        HAL_UART_Receive_DMA(&LIDAR_USART, DATA, sizeof(DATA));
    }
    if(TOF_L_RESV_TIMEOUT > 5)
    {
        SPI_DATA[182] = 0XFFFF;
        MX_USART2_UART_Init();
        HAL_UART_Receive_DMA(&TOF_USART_L, TOF_DATA_L_Buffer, 10);
    }
    if(TOF_R_RESV_TIMEOUT > 5)
    {
        SPI_DATA[183] = 0XFFFF;
        MX_USART3_UART_Init();
        HAL_UART_Receive_DMA(&TOF_USART_R, TOF_DATA_R_Buffer, 10);
    }
}
