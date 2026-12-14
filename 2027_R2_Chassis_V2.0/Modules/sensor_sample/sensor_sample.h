#ifndef __SENSOR_SAMPLE_H
#define __SENSOR_SAMPLE_H

#include <stdint.h>

void Joystick_Rx_task(void);
void DT35_Rx_task(void);
void Odom_Rx_task(void);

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
