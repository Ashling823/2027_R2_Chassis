#ifndef __CHASSIS_CONTROL_H
#define __CHASSIS_CONTROL_H

#include <stdint.h>

typedef enum{
    CHASSIS_IDIE,
    CHASSIS_REMOTE,
    CHASSIS_UP_STAIRS,
    CHASSIS_DOWN_STAIRS,
    CHASSIS_FAULT
}Chassis_State_e;

#define REMOTE_SPEED_CAN_ID     0x100u      /* 遥控速度帧 CAN ID */

/* 摇杆通道 -> 底盘速度 映射：
 *   vx (前后/X轴) <- 右摇杆Y (ch_y)
 *   vy (左右/Y轴) <- 右摇杆X (ch_x)
 *   vw (角速度)   <- 左摇杆X (ch_z)
 */
#define RC_JOYSTICK_DEADZONE    50          /* 摇杆死区（原始值范围 ±999） */
#define RC_MAX_VX               3000.0f     /* 前后最大速度 (mm/s) */
#define RC_MAX_VY               3000.0f     /* 左右最大速度 (mm/s) */
#define RC_MAX_VW               600.0f      /* 最大角速度 (0.01 rad/s) */
#define RC_SPEED_FIX_POINT      1u          /* 物理量 -> int16 的定点放大系数 */

/* 急停触发：遥控器 keys 位图，按实际遥控器按键定义修改 */
#define RC_ESTOP_KEY_MASK       0x01u

/* 遥控数据超时时间，超过则帧内 ctrl 置 1（急停），单位 ms */
#define RC_TIMEOUT_MS           200u

/* 遥控速度下发帧：8 字节，对应 CAN_ID 0x100
 * (int16*3 + uint8*2，自然对齐下无填充，sizeof == 8) */
typedef struct
{
    int16_t vx;     /* X轴速度 */
    int16_t vy;     /* Y轴速度 */
    int16_t vw;     /* 角速度 */
    uint8_t ctrl;   /* 0 正常运行，1 急停 */
    uint8_t seq;    /* 帧序号，每帧 +1 */
} Remote_Speed_Msg_t;

void Chassis_Control(void);

#endif
