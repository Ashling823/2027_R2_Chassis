#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "fdcan.h"

/* ==================== 接收滤波配置 ====================
 * 底盘主要是"发指令给电机、收电机回传"，所以标准帧按 ID 范围
 * 收进 FIFO0。范围按你的电机回传 ID 改。
 */
#define BSP_CAN_RX_STD_MIN   0x200u   /* 标准帧 ID 下界 */
#define BSP_CAN_RX_STD_MAX   0x2FFu   /* 标准帧 ID 上界 */

/* 电机指令字节序：0=小端(低字节在前) 1=大端(高字节在前) */
#define BSP_CAN_MOTOR_BIG_ENDIAN  0

/* ==================== 通用 CAN 帧 ==================== */
typedef struct {
    uint32_t id;       /* CAN ID */
    uint8_t  is_ext;   /* 1:扩展帧  0:标准帧 */
    uint8_t  dlc;      /* 数据字节数 0~8 */
    uint8_t  data[8];
} BSP_CAN_Frame_t;

/* 初始化：全局滤波 + 接收滤波 + 启动 FDCAN（需先 MX_FDCAN1_Init） */
void BSP_CAN_Init(void);

/* 通用发送：标准/扩展帧，dlc 0~8 字节 */
void BSP_CAN_Send(uint32_t id, uint8_t is_ext, uint8_t dlc, const uint8_t *data);

/* 兼容旧接口：4 个 int16 -> 8 字节，标准帧（joystick_sample.c 里已 extern） */
void send_can_data(FDCAN_HandleTypeDef *hfdcan, uint32_t id, int16_t *data);

/* 非阻塞接收：FIFO0 有帧则返回 1 并填入 frame，否则返回 0 */
uint8_t BSP_CAN_Recv(BSP_CAN_Frame_t *frame);

#endif
