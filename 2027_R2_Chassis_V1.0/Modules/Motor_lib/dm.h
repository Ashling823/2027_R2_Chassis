#ifndef __DM_H
#define __DM_H

#include <stdint.h>

//控制模式的偏移，每个模式偏移0x100，256，把控制帧的八字节间隔分开
#define DM_MIT_MODE 0x000 
#define DM_POS_MODE 0x100 
#define DM_SPD_MODE 0x200

// DM-S3519 的反馈首字节高四位同时表示使能状态和故障。
#define DM_STATUS_DISABLED 0x00U
#define DM_STATUS_ENABLED  0x01U

//MIT模式下的参数量程
#define DM_KP_MIN 0.0f
#define DM_KP_MAX 500.0f
#define DM_KD_MIN 0.0f
#define DM_KD_MAX 5.0f

//达妙电机反馈量程 
#define DM_P_MAX 12.5f
#define DM_V_MAX 45.0f
#define DM_T_MAX 18.0f

#define DM_LIFT_ID 0x05u
#define DM_GEAR_RATIO 10.0f  // 反馈轴角度 / 机构角度，需按实际传动标定
#define DM_POS_RANGE (2.0f * DM_P_MAX)
#define DM_RAD_PER_DEG (DM_GEAR_RATIO * 3.14159265f / 180.0f)
#define DM_FEEDBACK_TIMEOUT_MS 100u

//达妙的反馈
typedef struct {
    uint16_t master_id;   // 反馈报文的CAN ID
    uint8_t  id;          // 电机ID
    uint8_t  error;       // 原始 ERR 字段：0 失能，1 已使能，其他值按异常处理
    float    pos;         // 位置 rad
    float    vel;         // 速度 rad/s
    float    tor;         // 扭矩 Nm
    int8_t   Tmos;        // MOS 温度 ℃
    int8_t   Tcoil;       // 线圈温度 ℃
    uint32_t last_tick;   // 收到反馈的时间戳 ms
    uint8_t  online;      // 1=反馈正常，0=通讯超时丢失
} dm_feedback_t;

typedef struct {
    dm_feedback_t fb;
    float pos_last;
    float zero_pos;      // 上电手动归位时的电机位置 rad
    float total_angle;   // 相对手动零点的机构累计角度 °
    uint8_t zero_valid;
} dm_motor_t;

extern dm_motor_t dm_motor;


void dm_enable(uint16_t motor_id, uint16_t mode);
void dm_disable(uint16_t motor_id, uint16_t mode);
void dm_save_pos_zero(uint16_t motor_id, uint16_t mode);

void dm_mit_ctrl(uint16_t motor_id, float pos, float vel, float kp, float kd, float tor);
void dm_pos_ctrl(uint16_t motor_id, float pos, float vel);
void dm_spd_ctrl(uint16_t motor_id, float vel);

void dm_feedback_handler(uint16_t id, uint8_t *data);
uint8_t dm_check_online(uint32_t timeout_ms);   // 周期调用，超时清 online 并返回 0

#endif
