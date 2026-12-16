#include "chassis_control.h"
#include "sensor_sample.h"
#include "../Bsp/bsp_can.h"
#include "../Modules/joystick/joystick.h"
#include "dt35.h"

Chassis_State_e state = CHASSIS_IDIE;

static uint8_t remote_seq = 0;

static int16_t Chassis_RawToSpeed(int32_t raw, int16_t deadzone,
                                  float max_speed, uint16_t fix_point)
{
    float norm = Normalize_joystick(raw, deadzone);
    float phy  = Joystick_to_actual_speed(norm, max_speed);
    return Phy_speed_to_send(phy, fix_point);
}

static void Chassis_SendRemoteSpeed(void)
{
    Remote_Speed_Msg_t msg;
    uint32_t now = xTaskGetTickCount();

    /* 摇杆 -> 速度：
     *   vx 前后 <- 右摇杆Y (ch_y)
     *   vy 左右 <- 右摇杆X (ch_x)
     *   vw 旋转 <- 左摇杆X (ch_z)
     */
    msg.vx = Chassis_RawToSpeed(robot_rc.ch_y, RC_JOYSTICK_DEADZONE, RC_MAX_VX, RC_SPEED_FIX_POINT);
    msg.vy = Chassis_RawToSpeed(robot_rc.ch_x, RC_JOYSTICK_DEADZONE, RC_MAX_VY, RC_SPEED_FIX_POINT);
    msg.vw = Chassis_RawToSpeed(robot_rc.ch_z, RC_JOYSTICK_DEADZONE, RC_MAX_VW, RC_SPEED_FIX_POINT);

    /* 急停：按键急停 或 遥控数据超时 */
    msg.ctrl = ((robot_rc.keys & RC_ESTOP_KEY_MASK) ||
                ((now - robot_rc.last_time) > pdMS_TO_TICKS(RC_TIMEOUT_MS))) ? 1u : 0u;

    /* 帧序号每帧 +1，接收端对比相邻两帧是否连续以判断丢帧 */
    msg.seq = remote_seq++;

    /* 小端打包（Cortex-M7 为小端，packed 结构体可直接按字节发送） */
    BSP_CAN_Send(REMOTE_SPEED_CAN_ID, 0, sizeof(msg), (const uint8_t *)&msg);
}

void Chassis_Control(void)
{
    BSP_CAN_Init();   /* 配置接收滤波并启动 FDCAN1（发送前只需调用一次） */

    uint32_t last_rx_cnt = robot_rc.rx_cnt;

    for(;;)
    {
        switch (state)
        {
        case CHASSIS_IDIE:
            /* 收到遥控数据后进入遥控模式（占位转移，可按需替换） */
            if (robot_rc.rx_cnt != last_rx_cnt)
                state = CHASSIS_REMOTE;
            last_rx_cnt = robot_rc.rx_cnt;
            break;

        case CHASSIS_REMOTE:
            Chassis_SendRemoteSpeed();
            break;

        case CHASSIS_UP_STAIRS:

            break;

        case CHASSIS_DOWN_STAIRS:

            break;

        case CHASSIS_FAULT:

            break;

        }

        vTaskDelay(pdMS_TO_TICKS(10));   /* 100Hz 下发 */
    }
}
