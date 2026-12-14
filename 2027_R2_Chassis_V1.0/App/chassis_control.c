#include "chassis_control.h"
#include "sensor_sample.h"
#include "joystick.h"
#include "dt35.h"

extern Odom_t odom;
extern Joystick_t joystick;
extern DT35_t dt35;

Chassis_State_e state=0;

void Chassis_Control(void)
{
    for(;;)
    {
        switch (state)
        {
        case CHASSIS_IDIE:
            
            break;
        
        case CHASSIS_REMOTE:

            break;
        
        case CHASSIS_UP_STAIRS:

            break;
        
        case CHASSIS_DOWN_STAIRS:

            break;

        case CHASSIS_FAULT:

            break;

        }
    }
}
