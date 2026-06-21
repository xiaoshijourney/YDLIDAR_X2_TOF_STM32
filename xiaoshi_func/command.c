#include "command.h"
#include "LIDAR.h"
#include "TOF.h"
#include <string.h>
#include "usart.h"

uint8_t TOF_L_RESV_TIMEOUT = 0, TOF_R_RESV_TIMEOUT = 0, LIDAR_RESV_TIMEOUT = 0;


// AFFA + LIDAR360B + TOFL1B + TOFR1B + DIR1B + USER3B + BEEB = 370
uint16_t SPI_DATA[190] = {0};

// TOF_L 的实例（实际定义）
TOFCmd_t TOFCmd_L = {0};
// TOF_R 的实例（实际定义）
TOFCmd_t TOFCmd_R = {0};


/**
 * @brief 移动队列读指针
 * @param queue 队列实例指针
 * @param length 要移动的长度
 */
void Command_AddReadIndex(TOFCmd_t *queue, uint8_t length) {
    queue->readIndex += length;
    queue->readIndex %= BUFFER_SIZE;
}


/**
 * @brief 从队列中读取数据
 * @param queue 队列实例指针
 * @param i 要读取的数据索引
 * @return 对应位置的数据
 */
uint8_t Command_Read(TOFCmd_t *queue, uint8_t i) {
    uint8_t index = i % BUFFER_SIZE;
    return queue->buffer[index];
}


/**
 * @brief 获取未处理数据长度
 * @param queue 队列实例指针
 * @return 未处理数据长度
 *         - 0: 队列空
 *         - 1~BUFFER_SIZE-1: 有未处理数据
 *         - BUFFER_SIZE: 队列满
 */
uint8_t Command_GetLength(TOFCmd_t *queue) {
    return (queue->writeIndex + BUFFER_SIZE - queue->readIndex) % BUFFER_SIZE;
}


/**
 * @brief 获取队列剩余空间
 * @param queue 队列实例指针
 * @return 剩余空间
 *         - 0: 队列满
 *         - 1~BUFFER_SIZE-1: 有剩余空间
 *         - BUFFER_SIZE: 队列空
 */
uint8_t Command_GetRemain(TOFCmd_t *queue) {
    return BUFFER_SIZE - Command_GetLength(queue);
}


/**
 * @brief 向缓冲区写入数据
 * @param queue 队列实例指针
 * @param data  要写入的数据指针
 * @param length 要写入的数据长度
 * @return 实际写入的数据长度（0 表示空间不足未写入）
 */
uint8_t Command_Write(TOFCmd_t *queue, uint8_t *data, uint8_t length) {
    // 剩余空间不足，直接返回 0
    if (Command_GetRemain(queue) < length) {
        return 0;
    }

    // 分两次写入数据（处理环形边界）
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
 * @brief 尝试获取一条指令
 * @param queue   队列实例指针
 * @param command 指令缓冲区的指针
 * @return 读取到的指令长度（0 表示未找到有效指令）
 */
uint8_t Command_GetCommand(TOFCmd_t *queue, uint8_t *command) {
    while (1) {
        // 数据长度不够指令长度，直接退出
        uint8_t currLen = Command_GetLength(queue);
        if (currLen < COMMAND_LENGTH) {
            return 0;
        }

        // 校验帧头和帧尾是否符合格式（根据实际协议修改）
        if (Command_Read(queue, queue->readIndex) != 0xAC ||
            Command_Read(queue, queue->readIndex + 1) != 0xCA ||
            Command_Read(queue, queue->readIndex + 8) != 0xDC ||
            Command_Read(queue, queue->readIndex + 9) != 0xCD ||
            Command_Read(queue, queue->readIndex + 7) == 0x00
        ) {
            // 格式不对，移动 1 字节继续扫描
            Command_AddReadIndex(queue, 1);
            continue;
        }

        // 找到有效指令，复制到缓冲区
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
    // 雷达 90~270 度的数据
    memcpy(SPI_DATA + 1, LIDAR_DISTANCE + 90, 180 * sizeof(uint16_t));
    // YAW 方向角
    SPI_DATA[181] = Lidar_Dir;
    // TOF 左右距离
    SPI_DATA[182] = TOF_Distance_L, SPI_DATA[183] = TOF_Distance_R;
}

void Check_TimeOut(void)
{
    if(LIDAR_RESV_TIMEOUT > 20)
    {
        memset(SPI_DATA + 1, 0xFFFF, 180 * sizeof(uint16_t));
        // YAW 方向角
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
