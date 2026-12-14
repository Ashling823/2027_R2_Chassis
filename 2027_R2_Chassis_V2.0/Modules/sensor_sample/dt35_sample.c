#include "dt35.h"
#include "usart.h"
#include "dma.h"
#include "task.h"
#include <stdint.h>

#define JOYSTICK_UART huart4

TaskHandle_t DT35_RxHandle;

#define JOYSTICK_RX_BUF_SIZE 256
uint8_t joystick_rx_buf[JOYSTICK_RX_BUF_SIZE];
uint16_t last_pos;


static void DT35_Init(void)
{
    if (DT35_RxHandle != NULL)

        HAL_UARTEx_ReceiveToIdle_DMA(&JOYSTICK_UART, joystick_rx_buf, JOYSTICK_RX_BUF_SIZE);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == JOYSTICK_UART)
    {
        vTaskNotifyGiveFromISR(DT35_RxHandle, &xHigherPriorityTaskWoken);

        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

float dt35_distance[DT35_NUM];  //DT35测量得到的实际距离

static uint8_t dt35_idx = 0;   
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

static void DT35_dma_process(void)
{
    uint16_t current_pos;

    current_pos = JOYSTICK_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(JOYSTICK_UART.hdmarx);

    if (current_pos >= JOYSTICK_RX_BUF_SIZE)
        current_pos = 0;

    if (current_pos > last_pos)
    {
        DT35_Decode(&joystick_rx_buf[last_pos], current_pos - last_pos);
    }
    else if (current_pos < last_pos)
    {
        DT35_Decode(&joystick_rx_buf[last_pos], JOYSTICK_RX_BUF_SIZE - last_pos);

        if (current_pos > 0)
        {
            DT35_Decode(&joystick_rx_buf[0], current_pos);
        }
    }
    last_pos = current_pos;
}

void DT35_Rx_task(void)
{
    DT35_Init();

    for (;;)
    {
        vTaskNotifyTake(DT35_RxHandle, &xHigherPriorityTaskWoken);
        DT35_dma_process();
    }
}
