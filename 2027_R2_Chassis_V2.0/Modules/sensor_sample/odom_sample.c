#include "sensor_sample.h"
#include "usart.h"
#include "dma.h"
#include "task.h"
#include <stdint.h>
#include <string.h>

#define ODOM_UART huart4

TaskHandle_t Odom_RxHandle;

#define ODOM_RX_BUF_SIZE 256
uint8_t odom_rx_buf[ODOM_RX_BUF_SIZE];
uint16_t last_pos;

static void Odom_Init(void)
{
    if (Odom_RxHandle != NULL)

        HAL_UARTEx_ReceiveToIdle_DMA(&ODOM_UART, odom_rx_buf, ODOM_RX_BUF_SIZE);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == ODOM_UART)
    {
        vTaskNotifyGiveFromISR(Odom_RxHandle, &xHigherPriorityTaskWoken);

        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* ==================== 码盘协议解码 ====================
 * 帧格式（共 58 字节，小端）：
 *   0xAA 0x55 | Payload长度(2B) | 时间戳ms(4B) |
 *   位姿 6×float(24B) | 速度 6×float(24B) | CRC16(2B)
 * =====================================================*/
Odom_t odom;

static uint8_t odom_idx = 0;
static uint8_t odom_frame[58];

static uint16_t Odom_CRC16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    while (len--)
    {
        crc ^= *p++;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x0001) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

static void Odom_Decode(uint8_t *buf, uint8_t pos)
{
    for (uint8_t i = 0; i < pos; i++)
    {
        uint8_t byte = buf[i];

        switch (odom_idx)
        {
        case 0:
            if (byte == 0xAA)
                odom_frame[odom_idx++] = byte;
            break;

        case 1:
            if (byte == 0x55)
                odom_frame[odom_idx++] = byte;
            else if (byte == 0xAA)
                odom_frame[0] = 0xAA;
            else
                odom_idx = 0;
            break;

        default:
            odom_frame[odom_idx++] = byte;
            if (odom_idx >= 58)
            {
                odom_idx = 0;

                memcpy(&odom.ts_ms, &odom_frame[4], 4);   // 时间戳 4B 小端
                memcpy(&odom.pose, &odom_frame[8], 24);   // 位姿 6×float
                memcpy(&odom.vel, &odom_frame[32], 24);   // 速度 6×float

                uint16_t crc_calc = Odom_CRC16(odom_frame, 56);
                uint16_t crc_recv = odom_frame[56] | (odom_frame[57] << 8);
                odom.crc_ok = (crc_calc == crc_recv);
            }
            break;
        }
    }
}

static void Odom_dma_process(void)
{
    uint16_t current_pos;

    current_pos = ODOM_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(ODOM_UART.hdmarx);

    if (current_pos >= ODOM_RX_BUF_SIZE)
        current_pos = 0;

    if (current_pos > last_pos)
    {
        Odom_Decode(&odom_rx_buf[last_pos], current_pos - last_pos);
    }
    else if (current_pos < last_pos)
    {
        Odom_Decode(&odom_rx_buf[last_pos], ODOM_RX_BUF_SIZE - last_pos);

        if (current_pos > 0)
        {
            Odom_Decode(&odom_rx_buf[0], current_pos);
        }
    }
    last_pos = current_pos;
}

void Odom_Rx_task(void)
{
    Odom_Init();

    for (;;)
    {
        vTaskNotifyTake(Odom_RxHandle, &xHigherPriorityTaskWoken);
        Odom_dma_process();
    }
}
