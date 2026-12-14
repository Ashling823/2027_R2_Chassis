#include "sensor_sample.h"
#include "usart.h"
#include "fdcan.h"
#include <stdint.h>

/* 摇杆接收：UART6 */
#define JOYSTICK_UART         huart6
#define JOYSTICK_RX_BUF_SIZE  256

static uint8_t joystick_rx_buf[JOYSTICK_RX_BUF_SIZE];

Robot_RC_t   robot_rc = {0};
TaskHandle_t Joystick_RxHandle = NULL;

/* 未来路径规划任务句柄（暂未创建，收到相关命令时再通知） */
TaskHandle_t Area1_Path_PlanHandle = NULL;
TaskHandle_t Area2_Path_PlanHandle = NULL;

extern FDCAN_HandleTypeDef hfdcan1;
extern void send_can_data(FDCAN_HandleTypeDef *hfdcan, uint32_t id, int16_t *data);

/* ==================== 遥控器协议解码 (FF 55) ====================
 * 帧格式：0xFF 0x55 | cmd高 | cmd低 | len | payload(len) | 校验(1)
 * 共 len + 6 字节
 */
static uint8_t  rc_buf[128];
static uint16_t rc_idx = 0;
static uint8_t  target_len = 0;

typedef enum {
    STATE_H1 = 0, STATE_H2, STATE_CMD_H, STATE_CMD_L, STATE_LEN, STATE_PAYLOAD
} RC_State_e;
static RC_State_e rc_state = STATE_H1;

/* 收齐一帧后解包并分类 */
static void Joystick_Parse_Data(uint8_t *buf)
{
    uint8_t cmd_high = buf[2];
    uint8_t cmd_low  = buf[3];
    uint8_t len      = buf[4];

    /* 1. 摇杆数据：命令字 0x05 0x00，长度 0x10 */
    if (cmd_high == 0x05 && cmd_low == 0x00 && len == 0x10)
    {
        robot_rc.ch_y = (int16_t)(buf[14] << 8 | buf[13]);
        robot_rc.ch_x = (int16_t)(buf[16] << 8 | buf[15]);
        robot_rc.ch_w = (int16_t)(buf[18] << 8 | buf[17]);
        robot_rc.ch_z = (int16_t)(buf[20] << 8 | buf[19]);

        robot_rc.last_time = xTaskGetTickCount();
        robot_rc.rx_cnt++;
    }
    /* 2. UI 寻路触控数据 (FF 55 04 01 02 xx xx) */
    else if (cmd_high == 0x04 && cmd_low == 0x01 && len == 0x02)
    {
        robot_rc.target_step = buf[5];
        robot_rc.step_update_flag = 1;

        robot_rc.last_time = xTaskGetTickCount();
        robot_rc.rx_cnt++;
        if (Area2_Path_PlanHandle != NULL)
            xTaskNotifyGive(Area2_Path_PlanHandle);
    }
    else if (cmd_high == 0xFF && cmd_low == 0xFF)
    {
        int16_t Self_locking[4] = {0xFFF, 0xFFF, 0xFFF, 0x00};
        send_can_data(&hfdcan1, 0x201, Self_locking);
    }
    else if (cmd_high == 0xFF && cmd_low == 0xFE)
    {
        if (Area1_Path_PlanHandle != NULL)
            xTaskNotifyGive(Area1_Path_PlanHandle);   // 一区取棍路径算法
    }
    else if (cmd_high == 0xFF && cmd_low == 0xFD)
    {
        /* code */
    }
}

static void Joystick_Decode(uint8_t *buf, uint8_t pos)
{
    for (uint8_t i = 0; i < pos; i++)
    {
        uint8_t byte = buf[i];

        switch (rc_state)
        {
        case STATE_H1:
            if (byte == 0xFF) { rc_idx = 0; rc_buf[rc_idx++] = byte; rc_state = STATE_H2; }
            break;

        case STATE_H2:
            if (byte == 0x55) { rc_buf[rc_idx++] = byte; rc_state = STATE_CMD_H; }
            else rc_state = STATE_H1;
            break;

        case STATE_CMD_H: rc_buf[rc_idx++] = byte; rc_state = STATE_CMD_L; break;
        case STATE_CMD_L: rc_buf[rc_idx++] = byte; rc_state = STATE_LEN;   break;

        case STATE_LEN:
            rc_buf[rc_idx++] = byte;
            target_len = byte + 6;   // 5 字节头 + len + 1 字节校验
            rc_state = STATE_PAYLOAD;
            break;

        case STATE_PAYLOAD:
            rc_buf[rc_idx++] = byte;
            if (rc_idx >= target_len)
            {
                Joystick_Parse_Data(rc_buf);   // 收齐一帧，送去解包
                rc_state = STATE_H1;
            }
            break;
        }
    }
}

/* ==================== 统一 UART 接收回调 ====================
 * 三个接收任务共用一个 HAL 回调，按 huart 实例分发通知。
 * UART6 -> 摇杆，UART4 -> DT35，UART7 -> odom。
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    BaseType_t woken = pdFALSE;

    if (huart->Instance == UART6)
        vTaskNotifyGiveFromISR(Joystick_RxHandle, &woken);
    else if (huart->Instance == UART4)
        vTaskNotifyGiveFromISR(DT35_RxHandle, &woken);
    else if (huart->Instance == UART7)
        vTaskNotifyGiveFromISR(Odom_RxHandle, &woken);

    portYIELD_FROM_ISR(woken);
}

void Joystick_Rx_task(void *arg)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&JOYSTICK_UART, joystick_rx_buf, JOYSTICK_RX_BUF_SIZE);

    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint16_t len = JOYSTICK_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(JOYSTICK_UART.hdmarx);
        if (len > 0 && len <= JOYSTICK_RX_BUF_SIZE)
            Joystick_Decode(joystick_rx_buf, len);

        HAL_UARTEx_ReceiveToIdle_DMA(&JOYSTICK_UART, joystick_rx_buf, JOYSTICK_RX_BUF_SIZE);
    }
}
