#ifndef JOYSTICK_H
#define JOYSTICK_H
#include <stdint.h>

float Normalize_joystick(int32_t raw, int16_t deadzone);
float Joystick_to_actual_speed(float joystick, float max_phy_speed);
int16_t Phy_speed_to_send(float phy_speed, uint16_t fix_point);
/* 每个通道使用独立的 previous；输入输出均为 [-1,1]。
 * expo: 0=线性，1=三次曲线；tau/dt 单位秒，tau=0关闭滤波。 */
float Joystick_feel_optimizing(float input, float *previous,
                              float expo, float tau, float dt);
#endif
