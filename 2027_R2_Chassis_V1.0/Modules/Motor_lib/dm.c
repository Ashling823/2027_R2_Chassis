#include "main.h"
#include "dm.h"
#include "bsp_dm.h"
#include <math.h>
#include <string.h>

dm_motor_t dm_motor;
//中断自动字节填充，从这里来看最后的数值

//============================系统控制：使能+失能+标定零点=============================//
//系统控制就是CAN帧的最后一位不一样                                                                                                                                     
void dm_enable(uint16_t motor_id, uint16_t mode)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    if (dm_send_cmd(motor_id + mode, data, 8) == HAL_OK)
        dm_diag.enable_queued++;
}

void dm_disable(uint16_t motor_id, uint16_t mode)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    dm_send_cmd(motor_id + mode, data, 8);
}

void dm_save_pos_zero(uint16_t motor_id, uint16_t mode)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    dm_send_cmd(motor_id + mode, data, 8);
}

//=============================CAN配置命令：见电机手册===============================//
// 写入参数，掉电丢失
// 写入 uint32_t 参数
void dm_write_parameter_u32(uint16_t motor_id,
                            uint8_t rid,
                            uint32_t value)
{
    uint8_t data[8] = {0};

    data[0] = motor_id & 0xFF;
    data[1] = (motor_id >> 8) & 0xFF;

    data[2] = 0x55;
    data[3] = rid;

    data[4] = (value >> 0) & 0xFF;
    data[5] = (value >> 8) & 0xFF;
    data[6] = (value >> 16) & 0xFF;
    data[7] = (value >> 24) & 0xFF;

    dm_send_cmd(0x7FF, data, 8);
}

//保存参数
void dm_save_parameters(uint16_t motor_id)
{
    uint8_t data[8] = {0};
    data[0] = motor_id & 0xFF;        // CANID_L
    data[1] = (motor_id >> 8) & 0xFF; // CANID_H
    data[2] = 0xAA;                   // 存储参数指令
    data[3] = 0x01;                   // 固定值

    dm_send_cmd(0x7FF, data, 8);
}

//=============================模式控制：MIT+位置速度+速度============================//
//辅助函数，将物理量转换成原始值
//DM在收到控制帧一段时间之后收不到下一帧就会自己失能！！！CAN_timeout
//通过反馈帧来看这个具体的反馈，D--通讯丢失
static uint32_t float_to_uint(float x, float x_min, float x_max, uint32_t bits)
{
    float span = x_max - x_min;
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    return (uint32_t)((x - x_min) * (float)((1u << bits) - 1u) / span);
}

//MIT模式
void dm_mit_ctrl(uint16_t motor_id, float pos, float vel, float kp, float kd, float tor)
{
    uint16_t p = (uint16_t)float_to_uint(pos, -DM_P_MAX, DM_P_MAX, 16);
    uint16_t v = (uint16_t)float_to_uint(vel, -DM_V_MAX, DM_V_MAX, 12);
    uint16_t kpp = (uint16_t)float_to_uint(kp, DM_KP_MIN, DM_KP_MAX, 12);
    uint16_t kdd = (uint16_t)float_to_uint(kd, DM_KD_MIN, DM_KD_MAX, 12);
    uint16_t t = (uint16_t)float_to_uint(tor, -DM_T_MAX, DM_T_MAX, 12);

    uint8_t data[8];
    data[0] = (uint8_t)(p >> 8);                        
    data[1] = (uint8_t)p;                                
    data[2] = (uint8_t)(v >> 4);                        
    data[3] = (uint8_t)(((v & 0x0F) << 4) | (kpp >> 8)); 
    data[4] = (uint8_t)kpp;                             
    data[5] = (uint8_t)(kdd >> 4);                       
    data[6] = (uint8_t)(((kdd & 0x0F) << 4) | (t >> 8)); 
    data[7] = (uint8_t)t;                                

    dm_send_cmd(motor_id + DM_MIT_MODE, data, 8);
}

//位置速度
void dm_pos_ctrl(uint16_t motor_id, float pos, float vel)
{
    uint8_t data[8];
    memcpy(data, &pos, 4);
    memcpy(data + 4, &vel, 4);
    dm_send_cmd(motor_id + DM_POS_MODE, data, 8);
}

//速度模式
void dm_spd_ctrl(uint16_t motor_id, float vel)
{
    uint8_t data[4];
    memcpy(data, &vel, 4);
    dm_send_cmd(motor_id + DM_SPD_MODE, data, 4);
}

//======================================反馈========================================//
// 辅助函数，CAN帧解码公式，把原始值转换成物理量
static float uint_to_float(uint32_t x, float x_min, float x_max, uint32_t bits)
{
    float span = x_max - x_min;
    return ((float)x) * span / (float)((1u << bits) - 1u) + x_min;
}

//需要来设定Master_ID，也就是那个电机反馈上来的报文
void dm_feedback_handler(uint16_t id, uint8_t *data)
{
    static uint8_t first_frame = 1;
    dm_feedback_t *fb = &dm_motor.fb;
    if (!data || (data[0] & 0x0Fu) != DM_LIFT_ID)
        return;

    uint32_t now = HAL_GetTick();
    if (!first_frame && now - fb->last_tick > DM_FEEDBACK_TIMEOUT_MS)
        dm_motor.zero_valid = 0;  // 断帧期间无法保证累计角度连续

    fb->master_id = id;
    fb->id    = data[0] & 0x0F; // 反馈的是电机ID
    fb->error = data[0] >> 4;   // 0 失能，1 已使能，其余状态交给故障检查

    //把反馈的字节拼起来
    uint32_t p_int = ((uint32_t)data[1] << 8) | data[2];
    uint32_t v_int = ((uint32_t)data[3] << 4) | (data[4] >> 4);
    uint32_t t_int = (((uint32_t)data[4] & 0x0F) << 8) | data[5];

    //线性映射，从CAN的返回帧当中解码位置值
    fb->pos = uint_to_float(p_int, -DM_P_MAX, DM_P_MAX, 16);
    fb->vel = uint_to_float(v_int, -DM_V_MAX, DM_V_MAX, 12);
    fb->tor = uint_to_float(t_int, -DM_T_MAX, DM_T_MAX, 12);
    fb->Tmos  = (int8_t)data[6]; // mos管温度，带符号
    fb->Tcoil = (int8_t)data[7];

    //记录本次接收时刻并置在线
    fb->last_tick = now;
    fb->online = 1;

    if (fb->error > DM_STATUS_ENABLED)
    {
        dm_motor.zero_valid = 0;
        return;
    }

    // 上电前手动靠到固定零位。只在冷启动第一帧建立软件零点。
    if (first_frame)
    {
        first_frame = 0;
        uint8_t cold_start = __HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) &&
                             !__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) &&
                             !__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST) &&
                             !__HAL_RCC_GET_FLAG(RCC_FLAG_WWDG1RST);
        __HAL_RCC_CLEAR_RESET_FLAGS();
        if (cold_start && fabsf(fb->vel) < 0.1f)
        {
            dm_motor.zero_pos = fb->pos;
            dm_motor.pos_last = fb->pos;
            dm_motor.total_angle = 0.0f;
            dm_motor.zero_valid = 1;
        }
        return;
    }
    if (!dm_motor.zero_valid)
        return;

    //电机角度回绕问题
    // 角度在物理上是连续转圈的，但是编码器计数值可以表示的范围是有限的
    // 当电机越过这个边界，数值跳变，如果使用跳变前后的差值，就会得到完全错误的巨大反向值
    float delta = fb->pos - dm_motor.pos_last;
    if (delta > DM_POS_RANGE / 2.0f) {
        delta -= DM_POS_RANGE;
    } else if (delta < -DM_POS_RANGE / 2.0f) {
        delta += DM_POS_RANGE;
    }

    dm_motor.total_angle += delta / DM_RAD_PER_DEG;
    dm_motor.pos_last = fb->pos;
}

//周期调用：判断反馈是否超时，超时清 online 并返回 0，否则返回 1
uint8_t dm_check_online(uint32_t timeout_ms)
{
    if ((HAL_GetTick() - dm_motor.fb.last_tick) > timeout_ms) {
        dm_motor.fb.online = 0;
    }
    return dm_motor.fb.online;
}

