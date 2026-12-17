#ifndef __DT35_H_
#define __DT35_H_

#define DT35_NUM 4
#define PI 3.1415926

typedef enum{
    DT35_FRONT_LEFT = 0,   // 0 前左
    DT35_FRONT_RIGHT,      // 1 前右
    DT35_LEFT,             // 2 左
    DT35_RIGHT             // 3 右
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
