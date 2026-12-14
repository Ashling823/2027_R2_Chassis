#include "sensor_sample.h"
#include "usart.h"
#include "dma.h"
#include "task.h"
#include "fdcan.h"
#include "cmsis_os2.h"
#include <stdint.h>

#define JOYSTICK_UART huart4

TaskHandle_t Joystick_RxHandle;

#define JOYSTICK_RX_BUF_SIZE 256
uint8_t joystick_rx_buf[JOYSTICK_RX_BUF_SIZE];
uint16_t last_pos;

/* ==================== 遥控器数据 ==================== */
typedef struct {
    int16_t  ch_x;
    int16_t  ch_y;
    int16_t  ch_z;
    int16_t  ch_w;
    uint8_t  target_step;       // UI 触控目标步数
    uint8_t  step_update_flag;  // 新任务标志
    uint32_t last_time;         
    uint32_t rx_cnt;
} Joystick_t;

Robot_RC_t robot_rc = {0};

/* 外部依赖：需在其它模块中定义 */
extern FDCAN_HandleTypeDef hfdcan1;              // fdcan.c 中已定义
extern osThreadId_t Area1_Path_PlanHandle;       // 一区取棍路径任务句柄
extern osThreadId_t Area2_Path_PlanHandle;       // 二区路径任务句柄
extern void send_can_data(FDCAN_HandleTypeDef *hfdcan, uint32_t id, int16_t *data);

static void Joystick_Init(void)
{
    if (Joystick_RxHandle != NULL)

        HAL_UARTEx_ReceiveToIdle_DMA(&JOYSTICK_UART, joystick_rx_buf, JOYSTICK_RX_BUF_SIZE);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == JOYSTICK_UART)
    {
        vTaskNotifyGiveFromISR(Joystick_RxHandle, &xHigherPriorityTaskWoken);

        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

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
        xTaskNotifyGive(Area2_Path_PlanHandle);
    }
    else if (cmd_high == 0xFF && cmd_low == 0xFF)
    {
        int16_t Self_locking[4] = {0xFFF, 0xFFF, 0xFFF, 0x00};
        send_can_data(&hfdcan1, 0x201, Self_locking);
    }
    else if (cmd_high == 0xFF && cmd_low == 0xFE)
    {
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

static void Joystick_dma_process(void)
{
    uint16_t current_pos;

    current_pos = JOYSTICK_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(JOYSTICK_UART.hdmarx);

    if (current_pos >= JOYSTICK_RX_BUF_SIZE)
        current_pos = 0;

    if (current_pos > last_pos)
    {
        Joystick_Decode(&joystick_rx_buf[last_pos], current_pos - last_pos);
    }
    else if (current_pos < last_pos)
    {
        Joystick_Decode(&joystick_rx_buf[last_pos], JOYSTICK_RX_BUF_SIZE - last_pos);

        if (current_pos > 0)
        {
            Joystick_Decode(&joystick_rx_buf[0], current_pos);
        }
    }
    last_pos = current_pos;
}

void Joystick_Rx_task(void)
{
    Joystick_Init();

    for (;;)
    {
        vTaskNotifyTake(Joystick_RxHandle, &xHigherPriorityTaskWoken);
        Joystick_dma_process();
    }
}
