#include "sensor_sample.h"
#include "dt35.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>

/* DT35 接收：UART4 */
#define DT35_UART         huart4
#define DT35_RX_BUF_SIZE  256

static uint8_t dt35_rx_buf[DT35_RX_BUF_SIZE];

TaskHandle_t DT35_RxHandle = NULL;

float dt35_distance[DT35_NUM];  // DT35 测量得到的实际距离

static uint8_t dt35_idx  = 0;
static uint8_t dt35_data[16];

static void DT35_Decode(uint8_t *buf, uint8_t pos)
{
    for (uint8_t i = 0; i < pos; i++)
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
                memcpy(dt35_distance, dt35_data, sizeof(dt35_distance));   // 小端，直接拷贝还原 float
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
    HAL_UARTEx_ReceiveToIdle_DMA(&DT35_UART, dt35_rx_buf, DT35_RX_BUF_SIZE);

    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint16_t len = DT35_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(DT35_UART.hdmarx);
        if (len > 0 && len <= DT35_RX_BUF_SIZE)
            DT35_Decode(dt35_rx_buf, len);

        HAL_UARTEx_ReceiveToIdle_DMA(&DT35_UART, dt35_rx_buf, DT35_RX_BUF_SIZE);
    }
}
