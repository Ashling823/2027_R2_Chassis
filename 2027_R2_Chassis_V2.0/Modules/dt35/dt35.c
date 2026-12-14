#include "dt35.h"
#include <math.h>

extern float dt35_distance[DT35_NUM];

//extern const DT35_calibration_t dt35[DT35_NUM];
//DT35标定表
//X,Y,Z,yaw
//最后主要来测量这个激光发射点距离底盘原点的距离
//原点的距离需要包括高度（0.0.0）
const DT35_calibration_t dt35[DT35_NUM] =
{
    {0.35f, 0.0f, 0.05f, 0.0f}, // 前-01
    {0.35f, 0.0f, 0.05f, 0.0f}, // 左-02
    {0.35f, 0.0f, 0.05f, 0.0f}, // 后-03
    {0.35f, 0.0f, 0.05f, 0.0f}, // 右-04
};

void DT35_Distance_to_baselink(DT35_ID_e dt35_id, DT35_point_t *real_distance, float measure)
{
    const DT35_calibration_t *sensor = &dt35[dt35_id];

    real_distance->x = sensor->x + measure * cosf(sensor->yaw);
    real_distance->y = sensor->y + measure * sinf(sensor->yaw);
    real_distance->z = sensor->z;
}


