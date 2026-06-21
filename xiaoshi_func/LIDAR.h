#ifndef _LIDAR_H_
#define _LIDAR_H_
#include "stdint.h"
#include "stdbool.h"

#define LIDAR_RX_SIZE 2400
#define M_PI 3.14159265358979323846
#define R_MAX 25
#define DETECT_RADIUS 400

#define LIDAR_POINTS 360
#define MAX_DISTANCE_DIFF 50     // 允许的最大距离波动，毫米
#define MAX_MISSING_POINTS 5      // 允许的最大连续无效点数
#define MIN_VALID_POINTS 30       // 最小有效点数量，用于确认墙壁



// 墙壁结构体
typedef struct {
    int start_angle;          // 墙壁起始角度
    int end_angle;            // 墙壁结束角度
    float distance;           // 平均距离
    int angle;              // 墙壁相对于正前方的角度
    int valid_points;         // 有效点数量
} Wall;

extern uint16_t Lidar_Dir;
extern uint8_t DATA[LIDAR_RX_SIZE];
extern bool Lidar_Rx_Finish_Flag;
int Detect_LIDAR_DISTANCE(uint32_t begin_angle, uint32_t end_angle, uint32_t min_LIDAR_DISTANCE);

//LIDAR连接的串口
#define LIDAR_USART huart1

//用户使用函数
extern uint16_t LIDAR_DISTANCE[360];
extern void Update_LIDAR(void); //执行一次开启数据接收
extern void Decode_Lidar_Data(void); //放在接收中断里，自动解包数据
extern int Detect_LIDAR_DISTANCE(uint32_t begin_angle, uint32_t end_angle, uint32_t min_LIDAR_DISTANCE); //判断是否有物体靠近
#endif
