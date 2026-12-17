#include "joystick.h"
#include <math.h>

//对摇杆的单个通道做归一化处理，并确定死区
//归一化+死区处理
float Normalize_joystick(int32_t raw,int16_t deadzone)
{
    if (raw >= -deadzone && raw <= deadzone)
        return 0.0f;

    int16_t v = (raw > 0) ? (raw - deadzone) : (raw + deadzone);

    float norm = (float)v / (float)(999 - deadzone);

    if (norm > 1.0f)
        norm = 1.0f;
    if (norm < -1.0f)
        norm = -1.0f;

    return norm;
}

//把归一化之后的摇杆数值转换成物理量
float Joystick_to_actual_speed(float joystick,float max_phy_speed)
{
    return joystick * max_phy_speed;
}

//把物理量速度值传输给独立舵，乘以整数成为定点数
int16_t Phy_speed_to_send(float phy_speed,uint16_t fix_point)
{
    return phy_speed*fix_point;
}

int16_t Joystick_Process(int32_t raw, int16_t deadzone,float max_speed, uint16_t fix_point)
{
    float norm = Normalize_joystick(raw, deadzone);  //归一化并确定死区
    float phy = Joystick_to_actual_speed(norm, max_speed);//转换成实际物理值
    return Phy_speed_to_send(phy, fix_point);//乘以定点数准备下发
}

//手感优化
float Joystick_feel_optimizing(float input, float *previous,
                              float expo, float tau, float dt)
{
    input = fmaxf(-1.0f, fminf(1.0f, input));
    expo = fmaxf(0.0f, fminf(1.0f, expo));
    float target = (1.0f - expo) * input + expo * input * input * input;
    *previous = fmaxf(-1.0f, fminf(1.0f, *previous + dt / (tau + dt) * (target - *previous)));
    return *previous;
}

