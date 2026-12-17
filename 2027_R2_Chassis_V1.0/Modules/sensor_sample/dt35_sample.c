#include "sensor_sample.h"
#include "dt35.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>

#define DT35_UART         huart4
#define DT35_RX_BUF_SIZE  256

static uint8_t dt35_rx_buf[DT35_RX_BUF_SIZE];
TaskHandle_t DT35_RxHandle = NULL;
float dt35_distance[DT35_NUM];
TickType_t dt35_last_time;
static uint8_t dt35_idx  = 0;
static uint8_t dt35_data[16];

static void DT35_Decode(uint8_t *buf, uint16_t pos)
{
    for (uint16_t i = 0; i < pos; i++)
    {
        uint8_t byte = buf[i];

        switch (dt35_idx)
        {
        case 0:                                     // 帧头第 1 字节 0xFF
            if (byte == 0xFF)
                dt35_idx = 1;
            break;

        case 1:                                     // 帧头第 2 字节 0x55
            if (byte == 0x55)
                dt35_idx = 2;
            else if (byte != 0xFF)
                dt35_idx = 0;                       // byte==0xFF 时当作新帧头，idx 保持 1
            break;

        case 2:                                     // 命令字低字节 0x01
            if (byte == 0x01)
                dt35_idx = 3;
            else if (byte == 0xFF)
                dt35_idx = 1;
            else
                dt35_idx = 0;
            break;

        case 3:                                     // 命令字高字节 0x00
            if (byte == 0x00)
                dt35_idx = 4;
            else if (byte == 0xFF)
                dt35_idx = 1;
            else
                dt35_idx = 0;
            break;

        case 4:
            if (byte == 16)
                dt35_idx = 5;
            else if (byte == 0xFF)
                dt35_idx = 1;
            else
                dt35_idx = 0;
            break;

        default:
            dt35_data[dt35_idx - 5] = byte;
            if (dt35_idx >= 20)
            {
                dt35_idx = 0;
                taskENTER_CRITICAL();
                memcpy(dt35_distance, dt35_data, sizeof(dt35_distance));
                dt35_last_time = xTaskGetTickCount();
                taskEXIT_CRITICAL();
            }
            else
            {
                dt35_idx++;
            }
            break;
        }
    }
}

void DT35_Rx_task(void *arg)
{
    (void)arg;
    uint16_t last = 0;

    for (;;)
    {
        if (DT35_UART.RxState == HAL_UART_STATE_READY)
        {
            last = 0;
            dt35_idx = 0;
            SCB_CleanInvalidateDCache_by_Addr(dt35_rx_buf, DT35_RX_BUF_SIZE);
            HAL_UARTEx_ReceiveToIdle_DMA(&DT35_UART, dt35_rx_buf, DT35_RX_BUF_SIZE);
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
        if (DT35_UART.RxState != HAL_UART_STATE_BUSY_RX) continue;

        uint16_t pos = (DT35_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(DT35_UART.hdmarx)) % DT35_RX_BUF_SIZE;
        if (pos == last) continue;
        SCB_InvalidateDCache_by_Addr(dt35_rx_buf, DT35_RX_BUF_SIZE);
        if (pos < last)
        {
            DT35_Decode(dt35_rx_buf + last, DT35_RX_BUF_SIZE - last);
            last = 0;
        }
        DT35_Decode(dt35_rx_buf + last, pos - last);
        last = pos;
    }
}
