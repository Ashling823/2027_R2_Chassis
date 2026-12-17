#ifndef __CHASSIS_CONTROL_H
#define __CHASSIS_CONTROL_H

#include <stdint.h>

//=================================速度参数======================================//
//摇杆参数
#define RC_JOYSTICK_DEADZONE    30          //摇杆死区
#define RC_MAX_VX               3.0f        //前后最大物理速度 m/s
#define RC_MAX_VY               3.0f        //左右最大物理速度 m/s
#define RC_MAX_VW               600.0f      //旋转最大物理速度 rad/s
#define SPEED_FIX_POINT      1000        //物理量转换成定点数的放大倍数

//
//抬升参数
#ifndef UP_LIFT_ENABLED
#define UP_LIFT_ENABLED 0
#endif
#define UP_LIFT_TARGET_ANGLE  0.0f   // 相对手动零点的有符号机构角度 °，实测后填写
#define UP_LIFT_SPEED         0.0f   // 电机限速 rad/s，实测后填写
#define UP_LIFT_ANGLE_TOL     1.0f   // 机构角度误差 °
#define UP_LIFT_VEL_TOL       0.1f   // 电机停稳速度 rad/s
#define UP_LIFT_TIMEOUT_MS    5000u  // 抬升超时

//================================机械参数=======================================//
#define UP_DT35_DIFF_THRESHOLD  0.0f        // 前左、前右允许距离差
#define UP_DT35_STOP_DISTANCE   0.0f        // 较近一侧的停车距离

#define REMOTE_SPEED_CAN_ID 0x100u          // 遥控速度控制帧
#define RC_ESTOP_KEY_MASK       0x01u       //急停
#define RC_TIMEOUT_MS           200u        //遥控超时时间


typedef enum{
    CHASSIS_IDIE,
    CHASSIS_REMOTE,
    CHASSIS_UP_STAIRS,
    CHASSIS_DOWN_STAIRS,
    CHASSIS_FAULT
}Chassis_State_e;

typedef enum {
    UP_APPROACH, 
	UP_LIFT, 
		UP_CROSS, 
		UP_RETRACT
} Up_Stairs_e;

typedef enum {
    DOWN_APPROACH, 
		DOWN_LIFT, 
		DOWN_CROSS, 
		DOWN_RETRACT
} Down_Stairs_e;

typedef struct{
    int16_t vx;     /* X轴速度 */
    int16_t vy;     /* Y轴速度 */
    int16_t vw;     /* 角速度 */
    uint8_t ctrl;   /* 0 正常运行，1 急停 */
    uint8_t seq;    /* 帧序号，每帧 +1 */
} Remote_Speed_t;

void Chassis_Control(void *arg);

#endif
