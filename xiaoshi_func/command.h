#ifndef __COMMAND_H
#define __COMMAND_H

#include <stdint.h>
#include <string.h>

#define Frame_B 0xAFFA
#define Frame_E 0xBEEB

// 指令最小长度
#define COMMAND_LENGTH 10  
// 循环缓冲区大小（两个串口共用同一份大小定义）
#define BUFFER_SIZE 20         

// 循环队列结构体（每个串口对应一个实例）
typedef struct {
    uint8_t buffer[BUFFER_SIZE];  // 数据缓冲区
    uint8_t readIndex;            // 读索引
    uint8_t writeIndex;           // 写索引
} TOFCmd_t;

// TOF_L 队列实例（外部需定义/声明）
extern TOFCmd_t TOFCmd_L;  
// TOF_R 队列实例（外部需定义/声明）
extern TOFCmd_t TOFCmd_R;  
extern uint16_t SPI_DATA[190];
extern  uint8_t TOF_L_RESV_TIMEOUT, TOF_R_RESV_TIMEOUT, LIDAR_RESV_TIMEOUT;


/* ----------------------- 通用操作函数声明（带队列参数） ----------------------- */
// 增加读索引（带队列参数）
void Command_AddReadIndex(TOFCmd_t *queue, uint8_t length);

// 按索引读取数据（带队列参数）
uint8_t Command_Read(TOFCmd_t *queue, uint8_t i);

// 获取未处理数据长度（带队列参数）
uint8_t Command_GetLength(TOFCmd_t *queue);

// 获取缓冲区剩余空间（带队列参数）
uint8_t Command_GetRemain(TOFCmd_t *queue);

// 向缓冲区写入数据（带队列参数）
uint8_t Command_Write(TOFCmd_t *queue, uint8_t *data, uint8_t length);

// 尝试获取一条指令（带队列参数）
uint8_t Command_GetCommand(TOFCmd_t *queue, uint8_t *command);

void SPI_Encode_Data(void);

void SPI_Data_Init(void);

void Check_TimeOut(void);

#endif
