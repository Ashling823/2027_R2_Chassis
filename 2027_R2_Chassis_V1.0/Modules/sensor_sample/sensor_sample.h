#ifndef __SENSOR_SAMPLE_H
#define __SENSOR_SAMPLE_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/* ==================== 遥控器数据 ==================== */
typedef struct {
    int16_t  ch_x;              // 摇杆 X（左右）
    int16_t  ch_y;              // 摇杆 Y（前后）
    int16_t  ch_z;              // 通道 Z
    int16_t  ch_w;              // 摇杆 W（旋转）
    uint8_t  target_step;       // 上台阶目标步数
    uint8_t  step_update_flag;  // 新任务标志
    uint32_t last_time;         // 最近一次收到遥控的 tick
    uint32_t rx_cnt;            // 接收计数
} Robot_RC_t;

extern Robot_RC_t robot_rc;

/* 三个接收任务句柄（各自在 sample 文件中定义，freertos.c 创建时赋值） */
extern TaskHandle_t Joystick_RxHandle;
extern TaskHandle_t DT35_RxHandle;
extern TaskHandle_t Odom_RxHandle;

void Joystick_Rx_task(void *arg);
void DT35_Rx_task(void *arg);
void Odom_Rx_task(void *arg);

/* ==================== 码盘（里程计）解码结果 ==================== */
typedef struct {
    float x, y, z;           // 位置 (m)
    float roll, pitch, yaw;  // 姿态 (rad)
} Odom_Pose_t;

typedef struct {
    float vx, vy, vz;        // 线速度 (m/s)
    float wx, wy, wz;        // 角速度 (rad/s)
} Odom_Vel_t;

typedef struct {
    uint32_t    ts_ms;       // 时间戳 ms
    Odom_Pose_t pose;
    Odom_Vel_t  vel;
    uint8_t     crc_ok;      // CRC 校验结果
} Odom_t;

extern Odom_t odom;

#endif
