#ifndef __SENSOR_SAMPLE_H
#define __SENSOR_SAMPLE_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

//===================== 遥控器数据 =====================//
#define R2_STEP_UP   0x01u
#define R2_STEP_DOWN 0x02u

typedef struct
{
    int16_t ch_x; // RX 右摇杆X
    int16_t ch_y; // RY 右摇杆Y
    int16_t ch_z; // LX 左摇杆X
    int16_t ch_w; // LY 左摇杆Y

    uint8_t keys; // 8个按键状态

    uint8_t target_step;      // 1 上台阶，2 下台阶
    uint8_t step_update_flag; // 收到新指令置 1，处理后清零

    uint8_t arm_id;          // 0x21 左臂，0x22 右臂，0x7F 双臂急停
    uint8_t arm_action;      // 0 急停，1 取，2 放1/放，3 放2，4 翻块
    uint8_t arm_update_flag; // 收到新指令置 1，处理后清零

    uint32_t last_time;
    uint32_t rx_cnt;
} Robot_RC_t;

//===================== 码盘解码结果 ====================//
typedef struct
{
    float x, y, z;          // 位置 (m)
    float roll, pitch, yaw; // 姿态 (rad)
} Odom_Pose_t;

typedef struct
{
    float vx, vy, vz; // 线速度 (m/s)
    float wx, wy, wz; // 角速度 (rad/s)
} Odom_Vel_t;

typedef struct
{
    uint32_t ts_ms; // 时间戳 ms
    Odom_Pose_t pose;
    Odom_Vel_t vel;
    uint8_t crc_ok;
} Odom_t;

//===================== IMU解码结果 ====================//
typedef struct
{
    float roll, pitch, yaw; 
    float gx, gy, gz;       
    float ts_ms;            
    TickType_t last_time;   
    uint32_t rx_cnt;
} IMU_t;

// =======================外部声明=======================//
extern TaskHandle_t Joystick_RxHandle;
extern TaskHandle_t DT35_RxHandle;
extern TaskHandle_t Odom_RxHandle;
extern TaskHandle_t IMU_RxHandle;

void Joystick_Rx_task(void *arg);
void DT35_Rx_task(void *arg);
void Odom_Rx_task(void *arg);
void IMU_Rx_task(void *arg);

extern Odom_t odom;
extern IMU_t imu;
extern Robot_RC_t robot_rc;
extern float dt35_distance[];
extern TickType_t dt35_last_time;

#endif
