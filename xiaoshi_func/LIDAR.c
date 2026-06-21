//初始化加入Update_LIDAR();


/* LIDAR CODE BEGIN Includes */
#include "stdbool.h"
#include "stdio.h"
#include "usart.h"
#include "LIDAR.h"
#include <math.h>
#include <string.h>
#include "OLED.h"
#include "usb_func.h"
#include "command.h"

/* LIDAR CODE BEGIN PV */
uint16_t LIDAR_DISTANCE[360] = {0};    //360度方位的距离,mm
uint8_t DATA[LIDAR_RX_SIZE] = {0};   //接收雷达数据的缓冲池
bool Lidar_Rx_Finish_Flag = false;
Wall main_wall;
uint16_t Lidar_Dir = 0;
/* LIDAR CODE BEGIN */


// 计算坐标点
void CalculatePoint(int angle, int radius, int* x, int* y) 
{
    *x = 64 + (int)(radius * cos((double)angle * M_PI / 180.0));
    *y = 32 + (int)(radius * sin((double)angle * M_PI / 180.0));
}

// 绘制雷达点图函数 
void DrawRadarPoints(void) 
{
    OLED_Clear();
    int unget = 0;
    int x, y;
    for (int i = 0; i < 360; i++) 
    {
       if(LIDAR_DISTANCE[i] == 65535) //无效点
        {
            unget++;
            continue;
            //CalculatePoint(i, R_MAX + 8, &x, &y);
        }
        else //可用点
        {
            int radius = LIDAR_DISTANCE[i] * R_MAX / DETECT_RADIUS; // 将数组值映射到0 - R_MAX
            //if (radius > R_MAX) radius = R_MAX;
            //printf("%d , %d\r", LIDAR_DISTANCE[i], radius);
            CalculatePoint(i, radius, &x, &y);
        }
        OLED_DrawPoint(x, y);
       
    }
    OLED_DrawCircle(64, 32, 2, 1);
    //OLED_ShowNum(1, 1, unget, 3, OLED_6X8);
    OLED_Update();

}




//DMA_CIRCULAR模式下更新LIDAR数据, 执行一次即可
void Update_LIDAR(void)
{
    //DMA接收
    HAL_UART_Receive_DMA(&LIDAR_USART, DATA, sizeof(DATA));
}

int Detect_Distance(uint32_t begin_angle, uint32_t end_angle, uint32_t min_distance)
{
    if ((begin_angle > 359) || (end_angle > 359)) return 0;
    //假设最小
    int min_data = 65535, min_angle = 0;
    if (end_angle >= begin_angle) 
    {
        //正常范围
        for (int i = begin_angle; i <= end_angle; i++) 
        {
            if (LIDAR_DISTANCE[i] < min_data && LIDAR_DISTANCE[i] != 0) min_angle = i, min_data = LIDAR_DISTANCE[i];
        }
    } 
    else 
    {
        //跨0度范围
        for (int i = begin_angle; i < 360; i++) 
        {
            if (LIDAR_DISTANCE[i] < min_data && LIDAR_DISTANCE[i] != 0) min_angle = i, min_data = LIDAR_DISTANCE[i];
        }
        for (int i = 0; i <= end_angle; i++) 
        {
            if (LIDAR_DISTANCE[i] < min_data && LIDAR_DISTANCE[i] != 0) min_angle = i, min_data = LIDAR_DISTANCE[i];
        }
    }
    //printf("min：%d mm\r", min_data);
    if (min_data < min_distance) return min_angle;
    return -1;
}


int round_manual(float x) {
    if (x >= 0) {
        return (int)(x + 0.5f);
    } else {
        return (int)(x - 0.5f);
    }
}

// 寻找最大的墙壁，容忍丢包和距离波动
int findLargestWall(uint16_t* lidar_data, Wall* main_wall) {
    int best_start = -1;
    int best_end = -1;
    int best_valid_points = 0;
    int current_start = -1;
    int current_end = -1;
    int missing_points = 0;
    int valid_points = 0;
    float current_avg_distance = 0;
    
    // 遍历90到270度范围
    for (int i = 120; i < 240; i++) {
        uint16_t current_dist = lidar_data[i];
        
        // 处理无效点(65535)
        if (current_dist == 65535) {
            if (current_start == -1) continue; // 尚未开始记录墙壁
            
            missing_points++;
            if (missing_points > MAX_MISSING_POINTS) {
                // 连续无效点过多，结束当前墙壁
                current_end = i - 1;
                
                // 检查是否是更好的墙壁候选
                if (valid_points > best_valid_points && valid_points >= MIN_VALID_POINTS) {
                    best_start = current_start;
                    best_end = current_end;
                    best_valid_points = valid_points;
                }
                
                // 重置状态
                current_start = -1;
                missing_points = 0;
                valid_points = 0;
                current_avg_distance = 0;
            }
            continue;
        }
        
        // 重置连续无效点计数
        missing_points = 0;
        
        // 开始新墙壁或延续当前墙壁
        if (current_start == -1) {
            // 开始新墙壁
            current_start = i;
            valid_points = 1;
            current_avg_distance = current_dist;
        } else {
            // 计算与当前平均距离的差异
            float diff = fabs(current_dist - current_avg_distance);
            
            // 如果差异在允许范围内，延续当前墙壁
            if (diff <= MAX_DISTANCE_DIFF) {
                // 更新平均距离 (使用增量更新以避免累积误差)
                current_avg_distance = current_avg_distance + 
                                     (current_dist - current_avg_distance) / (valid_points + 1);
                valid_points++;
            } else {
                // 差异过大，结束当前墙壁
                current_end = i - 1;
                
                // 检查是否是更好的墙壁候选
                if (valid_points > best_valid_points && valid_points >= MIN_VALID_POINTS) {
                    best_start = current_start;
                    best_end = current_end;
                    best_valid_points = valid_points;
                }
                
                // 开始新墙壁
                current_start = i;
                valid_points = 1;
                current_avg_distance = current_dist;
            }
        }
    }
    
    // 处理最后一个墙壁
    if (current_start != -1) {
        current_end = 239;
        
        // 检查是否是更好的墙壁候选
        if (valid_points > best_valid_points && valid_points >= MIN_VALID_POINTS) {
            best_start = current_start;
            best_end = current_end;
            best_valid_points = valid_points;
        }
    }
    
    // 如果找到墙壁，计算其属性
    if (best_start != -1) {
        main_wall->start_angle = best_start;
        main_wall->end_angle = best_end;
        main_wall->valid_points = best_valid_points;
        
        // 计算平均距离，忽略无效点
        float sum_dist = 0;
        int valid_count = 0;
        for (int i = best_start; i <= best_end; i++) {
            if (lidar_data[i] != 65535) {
                sum_dist += lidar_data[i];
                valid_count++;
            }
        }
        main_wall->distance = sum_dist / valid_count;
        
        // 计算墙壁拟合直线的角度
        float sum_x = 0, sum_y = 0;
        float sum_xx = 0, sum_xy = 0;
        
        // 收集有效点并转换为笛卡尔坐标
        for (int i = best_start; i <= best_end; i++) {
            if (lidar_data[i] != 65535) {
                float angle_rad = (i - 90) * M_PI / 180.0f;
                float x = lidar_data[i] * cosf(angle_rad);
                float y = lidar_data[i] * sinf(angle_rad);
                
                sum_x += x;
                sum_y += y;
                sum_xx += x * x;
                sum_xy += x * y;
            }
        }
        
        // 计算拟合直线的斜率 k = Δy/Δx
        float delta_x = sum_xx - sum_x * sum_x / valid_count;
        float delta_y = sum_xy - sum_x * sum_y / valid_count;
        
        // 计算拟合直线的角度（与x轴的夹角）
        float line_angle_rad;
        if (fabs(delta_x) < 1e-6) {
            // 垂直墙（平行于y轴）
            line_angle_rad = M_PI / 2;
        } else {
            line_angle_rad = atan2f(delta_y, delta_x);
        }
        
        // 计算墙壁法向量的角度（垂直于墙壁的方向）
        float normal_angle_rad = line_angle_rad + M_PI / 2;
        
//        // 规范化到 [-π, π]
        while (normal_angle_rad > M_PI) normal_angle_rad -= 2 * M_PI;
        while (normal_angle_rad < -M_PI) normal_angle_rad += 2 * M_PI;
        
        // 转换为角度制，并调整方向：正前方为0，偏左为负，偏右为正
        int angle_deg = round_manual(normal_angle_rad * 180.0f / M_PI);
        
        // 符号调整可根据实际坐标系和旋转方向调整
        main_wall->angle = angle_deg;
        
        return 1;
    }
    
    return 0;
}

void Find_Wall_Angle(void)
{
    if (findLargestWall(LIDAR_DISTANCE, &main_wall)) {
        Lidar_Dir = main_wall.angle;
//        USBVcom_printf("检测到最大墙壁:");
//        USBVcom_printf("  起始角度: %d 度", main_wall.start_angle);
//        USBVcom_printf("  结束角度: %d 度", main_wall.end_angle);
//        USBVcom_printf("  有效点数: %d", main_wall.valid_points);
//        USBVcom_printf("  平均距离: %.2f 毫米", main_wall.distance);
//        USBVcom_printf("  与正前方夹角: %.2f 度\n", main_wall.angle);
    } else {
        Lidar_Dir = 0xFFFF;
        //USBVcom_printf("未检测到墙壁\n");
    }
}

void Decode_Lidar_Data(void)
{
    if(Lidar_Rx_Finish_Flag == true)
    {
        Lidar_Rx_Finish_Flag = false;
        
        HAL_UART_DMAPause(&LIDAR_USART);
        // 初始化距离数组为最大值（65535），表示未获取到数据
        memset(LIDAR_DISTANCE, 0xFFFF, 360 * sizeof(uint16_t));
        
        // 缓存DATA缓冲区大小，避免重复计算
        const uint16_t data_size = sizeof(DATA);
        
        uint16_t i = 0; // 遍历缓冲区的索引

        while (i < data_size) 
        {
            // 边界检查1：确保访问DATA[i+1]、DATA[i+3]时不越界
            if (i + 10 >= data_size)
            {
                i++;
                break;
            }
            
            // 匹配数据包帧头（0xAA 0x55），且排除特定无效类型（DATA[i+3] != 0x01）
            if (DATA[i] == 0xAA && DATA[i+1] == 0x55 && DATA[i+3] != 0x01) 
            {
                const uint8_t len = DATA[i+3];
                const uint16_t packet_total_len = len * 2 + 10;
                
                // 边界检查2：确保当前数据包完整，避免解析时越界
                if (i + packet_total_len > data_size)
                {
                    i++; // 数据包不完整，跳过当前字节
                    break;
                }
                
                const uint16_t start_angle_raw = (DATA[i+5] << 8) | DATA[i+4];
                const uint16_t end_angle_raw = (DATA[i+7] << 8) | DATA[i+6];
                const float begin_angle = start_angle_raw / 2.0f / 64.0f; // 起始角度（度）
                const float end_angle = end_angle_raw / 2.0f / 64.0f;     // 结束角度（度）

                
                // 计算角度差值（处理跨360度的情况）
                float diff_angle = end_angle - begin_angle;
                if (diff_angle <= 0)
                {
                    diff_angle += 360.0f; // 若结束角小于起始角，视为跨360度
                }
                

                // 计算单步角度增量（避免len=1时除以0）
                const float delta_angle = (len > 1) ? (diff_angle / (len - 1)) : 0.0f;
                
                
                
                //printf("起始角度角度：%d， 角变化量：%f\r", begin_angle, delta_angle);
                //n指向处理位置，m代表处理次数
               for (int m = 0; m < len; m++)
                {
                    const int data_idx = i + 10 + m * 2; // 当前数据在缓冲区中的索引
                    // 提取距离原始值（2字节），转换为实际距离（mm）
                    const uint16_t distance_raw = (DATA[data_idx + 1] << 8) | DATA[data_idx];
                    if (distance_raw == 0)
                    {
                        continue;
                    }
                    const float distance = distance_raw / 4.0f;

                    // 计算角度修正值（根据距离修正）
                    const float angcorrect =  (atan(21.8f * (155.3f - distance) / (155.3f * distance)) * 180.0f / M_PI);
                    
                    // 计算最终角度（含修正）
                    float final_angle_float = begin_angle + m * delta_angle + angcorrect;
                    // 修正角度到0~359度范围
                    int final_angle = (int)final_angle_float;
                    if (final_angle < 0)
                    {
                        final_angle += 360;
                    }
                    else if (final_angle >= 360)
                    {
                        final_angle -= 360;
                    }

                    // 更新距离数组（仅保留更小的距离值，避免障碍物数据丢失）
                    if (distance < LIDAR_DISTANCE[final_angle])
                    {
                        LIDAR_DISTANCE[final_angle] = (uint16_t)distance;
                    }
                }
                // 移动索引到当前数据包末尾（跳过已处理数据）
                i += packet_total_len;

            }
            else 
            {
                i++;
            }
        }
        HAL_UART_DMAResume(&LIDAR_USART);

        //在OLED画出雷达图
        //DrawRadarPoints();
        //找出与墙壁的偏移量
        Find_Wall_Angle();
//        OLED_Update();
        //USBVcom_printf("LIDAR_FINISH\n\r");
//        int min_dis = Detect_Distance(1, 350, 300);
//        if (min_dis > 0) USBVcom_printf("检测到物体靠近，方向：%d\n\r", min_dis);
    }

}


