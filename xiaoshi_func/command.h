#ifndef __COMMAND_H
#define __COMMAND_H

#include <stdint.h>
#include <string.h>

#define Frame_B 0xAFFA
#define Frame_E 0xBEEB

// 指令最小长度
#define COMMAND_LENGTH 10
// 循环队列结构体大小（必须大于同一数据包大小）
#define BUFFER_SIZE 20

// 循环队列结构体（每个实例对应一个实体）
typedef struct {
    uint8_t buffer[BUFFER_SIZE];  // 数据缓冲区
    uint8_t readIndex;            // 读指针
    uint8_t writeIndex;           // 写指针
} TOFCmd_t;

// TOF_L 的实例（外部调用/修改用）
extern TOFCmd_t TOFCmd_L;
// TOF_R 的实例（外部调用/修改用）
extern TOFCmd_t TOFCmd_R;
extern uint16_t SPI_DATA[190];
extern  uint8_t TOF_L_RESV_TIMEOUT, TOF_R_RESV_TIMEOUT, LIDAR_RESV_TIMEOUT;


/* ----------------------- 通用操作（所有实例共用） ----------------------- */
// 移动队列读指针
void Command_AddReadIndex(TOFCmd_t *queue, uint8_t length);

// 从队列中读取数据
uint8_t Command_Read(TOFCmd_t *queue, uint8_t i);

// 获取未处理数据长度
uint8_t Command_GetLength(TOFCmd_t *queue);

// 获取队列剩余空间
uint8_t Command_GetRemain(TOFCmd_t *queue);

// 向缓冲区写入数据
uint8_t Command_Write(TOFCmd_t *queue, uint8_t *data, uint8_t length);

// 尝试获取一条指令
uint8_t Command_GetCommand(TOFCmd_t *queue, uint8_t *command);

void SPI_Encode_Data(void);

void SPI_Data_Init(void);

void Check_TimeOut(void);

#endif
