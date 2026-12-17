#ifndef __JOYSTICK_H
#define __JOYSTICK_H
#include <stdint.h>

float Normalize_joystick(int32_t raw, int16_t deadzone);
float Joystick_to_actual_speed(float joystick, float max_phy_speed);
int16_t Phy_speed_to_send(float phy_speed, uint16_t fix_point);
int16_t Joystick_Process(int32_t raw, int16_t deadzone, float max_speed, uint16_t fix_point) ;
float Joystick_feel_optimizing(float input, float *previous, float expo, float tau, float dt);

#endif
