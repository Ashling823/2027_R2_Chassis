#ifndef __DT35_H_
#define __DT35_H_

#define DT35_NUM 4
#define PI 3.1415926

typedef enum{
    DT35_FRONT,
    DT35_LEFT,
    DT35_BACK,
    DT35_RIGHT
}DT35_ID_e;

typedef struct{
    float x;
    float y;
    float z;
    float yaw;
}DT35_calibration_t;

typedef struct {
    float x;
    float y;
    float z;
}DT35_point_t;

void DT35_Distance_to_baselink(DT35_ID_e dt35_id, DT35_point_t *distance, float measure);

#endif
