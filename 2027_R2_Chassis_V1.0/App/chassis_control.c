#include "chassis_control.h"
#include "sensor_sample.h"
#include "../Bsp/bsp_can.h"
#include "../Modules/joystick/joystick.h"
#include "dt35.h"
#include <math.h>
#include "../Modules/Motor_lib/dm.h"

extern Odom_t odom;
extern IMU_t imu;
extern Robot_RC_t robot_rc;
extern float dt35_distance[];
extern dm_motor_t dm_motor;

Remote_Speed_t cmd;
Chassis_State_e state = CHASSIS_IDIE;
Up_Stairs_e step = UP_APPROACH;
Down_Stairs_e down = DOWN_APPROACH;
static uint8_t remote_seq = 0;

//将遥控数据下发到底盘
static void Chassis_SendRemoteSpeed(void)
{
    uint32_t now = xTaskGetTickCount();

    cmd.vx = Joystick_Process(robot_rc.ch_w, RC_JOYSTICK_DEADZONE, RC_MAX_VX, SPEED_FIX_POINT);
    cmd.vy = Joystick_Process(robot_rc.ch_z, RC_JOYSTICK_DEADZONE, RC_MAX_VY, SPEED_FIX_POINT);
    cmd.vw = Joystick_Process(robot_rc.ch_x, RC_JOYSTICK_DEADZONE, RC_MAX_VW, SPEED_FIX_POINT);

    //超时处理
    cmd.ctrl = ((robot_rc.keys & RC_ESTOP_KEY_MASK) ||
                ((now - robot_rc.last_time) > pdMS_TO_TICKS(RC_TIMEOUT_MS))) ? 1u : 0u;

    //帧序号+1
    cmd.seq = remote_seq++;

    //CAN发送
    BSP_CAN_Send(REMOTE_SPEED_CAN_ID, 0, sizeof(cmd), (const uint8_t *)&cmd);
}

//底盘异常处理
static void Chassis_Faults(void)
{
    cmd.ctrl = 1;
    cmd.vx=0;
    cmd.vy=0;
    cmd.vw=0;
    cmd.seq = remote_seq++;
    BSP_CAN_Send(REMOTE_SPEED_CAN_ID, 0, sizeof(cmd), (const uint8_t *)&cmd);
} 

//上台阶接近并且对齐
static uint8_t Chassis_Up_Approach(void)
{
    float left = dt35_distance[DT35_FRONT_LEFT];
    float right = dt35_distance[DT35_FRONT_RIGHT];
    TickType_t age = xTaskGetTickCount() - dt35_last_time;

    // 左右两侧都大于前腿到位阈值，就持续前进 0.1m/s
    if (left > UP_DT35_STOP_DISTANCE && right > UP_DT35_STOP_DISTANCE)
        cmd.vx = 0.1f * SPEED_FIX_POINT;

    // 如果两侧差值为进入平行度阈值，就持续旋转 0.1rad/s
    float diff = left - right;
    if (fabsf(diff) > UP_DT35_DIFF_THRESHOLD)
    {
        if (diff > 0.0f)
        {
            cmd.vw = (int16_t)(0.10f * SPEED_FIX_POINT);
        }
        else
        {
            cmd.vw = (int16_t)(-0.10f * SPEED_FIX_POINT);
        }
    }

    if (cmd.vx == 0 && cmd.vw == 0)
        return 1;//接近对齐完成
    else
        return 0;
}

// 3519 位置速度模式，使用相对手动零点的累计角度判断到位。
static uint8_t Chassis_Up_Lift(void)
{
#if UP_LIFT_ENABLED
    static uint8_t active, stable_count;
    static uint32_t start_tick, last_sample;

    taskENTER_CRITICAL();
    dm_motor_t motor = dm_motor;
    taskEXIT_CRITICAL();

    uint32_t now = HAL_GetTick();
    float target = motor.zero_pos + UP_LIFT_TARGET_ANGLE * DM_RAD_PER_DEG;
    float error = UP_LIFT_TARGET_ANGLE - motor.total_angle;

    // 绝对位置指令不跨越反馈回绕点，防止把目标折返到反方向。
    if (!motor.zero_valid || !motor.fb.online || motor.fb.id != DM_LIFT_ID ||
        motor.fb.error != DM_STATUS_ENABLED || now - motor.fb.last_tick > DM_FEEDBACK_TIMEOUT_MS ||
        !isfinite(target) || !isfinite(error) || !isfinite(motor.fb.vel) ||
        fabsf(target) >= DM_P_MAX || fabsf(UP_LIFT_TARGET_ANGLE) <= UP_LIFT_ANGLE_TOL ||
        UP_LIFT_SPEED <= 0.0f || UP_LIFT_SPEED > DM_V_MAX)
        goto fault;

    if (!active)
    {
        active = 1;
        start_tick = now;
        last_sample = motor.fb.last_tick;
    }
    if (now - start_tick >= UP_LIFT_TIMEOUT_MS)
        goto fault;

    dm_pos_ctrl(DM_LIFT_ID, target, UP_LIFT_SPEED);

    // 同一帧只计一次，连续 5 次新反馈满足位置和速度条件后进入跨越。
    if (last_sample == motor.fb.last_tick)
        return 0;
    last_sample = motor.fb.last_tick;
    if (fabsf(error) > UP_LIFT_ANGLE_TOL || fabsf(motor.fb.vel) > UP_LIFT_VEL_TOL)
    {
        stable_count = 0;
        return 0;
    }
    if (++stable_count < 5)
        return 0;

    active = stable_count = 0;
    return 1;

fault:
    active = stable_count = 0;
#endif
    state = CHASSIS_FAULT;
    return 0;
}

static void Chassis_Up_Stairs(void)
{
    uint8_t done = 0;
    switch (step)
    {
    case UP_APPROACH:
        done = Chassis_Up_Approach();
        if (done) 
        step = UP_LIFT;
        break;
    case UP_LIFT:
        done = Chassis_Up_Lift();
        if (done) 
        step = UP_CROSS;
        break;
    case UP_CROSS:
//        done = Chassis_Up_Cross();
        if (done) 
        step = UP_RETRACT;
        break;
    case UP_RETRACT:
//        done = Chassis_Up_Retact(); 
        if (done) state = CHASSIS_IDIE;
        break;
    default:
        state = CHASSIS_FAULT;
        break;
    }
}

static void Chassis_Down_Stairs(void)
{
    uint8_t done = 0;
    switch (down)
    {
    case DOWN_APPROACH:
        // 主轮慢倒并对正。C 组探边，后支撑可下放且主轮仍在台上，停稳后 done = 1。
        if (done) down = DOWN_LIFT;
        break;
    case DOWN_LIFT:
        // 3519 展开，确认前支撑在上层、后支撑在下层且均承重，再抬起主轮，离地后 done = 1。
        if (done) down = DOWN_CROSS;
        break;
    case DOWN_CROSS:
        // 3519 保持，2325 同步倒车。A 组确认前主轮已越边、前支撑仍在台上，停稳后 done = 1。
        if (done) down = DOWN_RETRACT;
        break;
    case DOWN_RETRACT:
        // 2325 停车，3519 慢放至下层。主轮承重后收回机构，回零后 done = 1。
        if (done) state = CHASSIS_IDIE;
        break;
    default:
        state = CHASSIS_FAULT;
        break;
    }
}

void Chassis_Control(void *arg)
{
    uint32_t last_rx_cnt = robot_rc.rx_cnt;

    for(;;)
    {
        taskENTER_CRITICAL();
        if (robot_rc.step_update_flag)
        {
            robot_rc.step_update_flag = 0;
            if (state == CHASSIS_REMOTE && !(robot_rc.keys & RC_ESTOP_KEY_MASK) &&
                (xTaskGetTickCount() - robot_rc.last_time) <= pdMS_TO_TICKS(RC_TIMEOUT_MS))
            {
                if (robot_rc.target_step == 1)
                    state = CHASSIS_UP_STAIRS;
                else if (robot_rc.target_step == 2)
                    state = CHASSIS_DOWN_STAIRS;
            }
        }
        taskEXIT_CRITICAL();

        switch (state)
        {
        case CHASSIS_IDIE:
            if (robot_rc.rx_cnt != last_rx_cnt)
                state = CHASSIS_REMOTE;
            last_rx_cnt = robot_rc.rx_cnt;
            break;

        case CHASSIS_REMOTE:
            Chassis_SendRemoteSpeed();
            break;

        case CHASSIS_UP_STAIRS:
        case CHASSIS_DOWN_STAIRS:
            cmd.vx = cmd.vy = cmd.vw = 0;
            cmd.ctrl = 0;
            if ((robot_rc.keys & RC_ESTOP_KEY_MASK) ||
                (xTaskGetTickCount() - robot_rc.last_time > pdMS_TO_TICKS(RC_TIMEOUT_MS)))
                state = CHASSIS_FAULT;
            else if (state == CHASSIS_UP_STAIRS)
                Chassis_Up_Stairs();
            else
                Chassis_Down_Stairs();

            if (state == CHASSIS_FAULT)
            {
                // TODO: 停止 2325，3519 保持防坠，禁止自动收腿。
                Chassis_Faults();
                break;
            }
            if (state == CHASSIS_IDIE)
            {
                // 收回后停车，等待下一帧遥控数据。
                step = UP_APPROACH;
                down = DOWN_APPROACH;
                last_rx_cnt = robot_rc.rx_cnt;
                cmd.vx = cmd.vy = cmd.vw = 0;
            }
            cmd.seq = remote_seq++;
            BSP_CAN_Send(REMOTE_SPEED_CAN_ID, 0, sizeof(cmd), (const uint8_t *)&cmd);
            break;

        case CHASSIS_FAULT:
            Chassis_Faults();
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
