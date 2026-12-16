#include "sensor_sample.h"
#include "usart.h"
#include <string.h>

TaskHandle_t IMU_RxHandle;
IMU_t imu;

static uint8_t frame[30];
static uint8_t used;

void IMU_GetSnapshot(IMU_t *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    *out = imu;
    taskEXIT_CRITICAL();
}

static float read_float(const uint8_t *src)
{
    float value;
    memcpy(&value, src, sizeof(value));
    return value;
}

static uint8_t publish_frame(void)
{
    IMU_t sample;
    for (unsigned i = 2; i < sizeof(frame); i += 4) {
        uint32_t bits;
        memcpy(&bits, frame + i, sizeof(bits));
        if ((bits & 0x7F800000U) == 0x7F800000U) return 0;
    }
    sample.roll  = read_float(frame + 2);
    sample.pitch = read_float(frame + 6);
    sample.yaw   = read_float(frame + 10);
    sample.gx    = read_float(frame + 14);
    sample.gy    = read_float(frame + 18);
    sample.gz    = read_float(frame + 22);
    sample.ts_ms = read_float(frame + 26);
    if (sample.pitch < -1.5708f || sample.pitch > 1.5708f ||
        sample.yaw < -3.1416f || sample.yaw > 3.1416f ||
        sample.ts_ms < 0.0f) return 0;

    sample.last_time = xTaskGetTickCount();
    taskENTER_CRITICAL();
    sample.rx_cnt = imu.rx_cnt + 1U;
    imu = sample;
    taskEXIT_CRITICAL();
    return 1;
}

static void IMU_Decode(uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; ++i) {
        uint8_t b = data[i];
        if (!used && b != 0xAA) continue;
        if (used == 1 && b != 0x55) {
            used = (b == 0xAA);
            continue;
        }
        frame[used++] = b;
        if (used != sizeof(frame)) continue;
        used = 0;
        if (publish_frame()) continue;

        for (unsigned j = 1; j < sizeof(frame); ++j) {
            if (frame[j] == 0xAA &&
                (j + 1 == sizeof(frame) || frame[j + 1] == 0x55)) {
                used = (uint8_t)(sizeof(frame) - j);
                memmove(frame, frame + j, used);
                break;
            }
        }
    }
}

#define RX_SIZE 256U
__attribute__((aligned(32))) static uint8_t ring[RX_SIZE];
static volatile uint32_t produced;
static volatile uint8_t failed;

static void track_position(void)
{
    uint32_t pos = RX_SIZE - __HAL_DMA_GET_COUNTER(huart7.hdmarx);
    produced += (pos - produced) & (RX_SIZE - 1U);
}

static uint32_t snapshot_position(void)
{
    uint32_t end;
    taskENTER_CRITICAL();
    track_position();
    end = produced;
    taskEXIT_CRITICAL();
    return end;
}

static void wake_receiver(TaskHandle_t task)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(task, &wake);
    portYIELD_FROM_ISR(wake);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    (void)size;
    if (uart == &huart6 && Joystick_RxHandle)
        wake_receiver(Joystick_RxHandle);
    else if (uart == &huart4 && DT35_RxHandle)
        wake_receiver(DT35_RxHandle);
    else if (uart == &huart7 && IMU_RxHandle) {
        track_position();
        wake_receiver(IMU_RxHandle);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart7 || !IMU_RxHandle) return;
    failed = 1;
    wake_receiver(IMU_RxHandle);
}


void IMU_Rx_task(void *arg)
{
    (void)arg;
    uint8_t data[RX_SIZE];
    for (;;) {
        uint32_t consumed = 0;
        produced = 0;
        failed = 0;
        used = 0;
        SCB_CleanInvalidateDCache_by_Addr(ring, RX_SIZE);
        if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, ring, RX_SIZE) != HAL_OK)
            failed = 1;
        while (!failed) {
            uint32_t end, n, offset, first;
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
            if (failed) break;
            end = snapshot_position();
            n = end - consumed;
            if (!n) continue;
            offset = consumed % RX_SIZE;
            if (n <= RX_SIZE) {
                first = n < RX_SIZE - offset ? n : RX_SIZE - offset;
                SCB_InvalidateDCache_by_Addr(ring, RX_SIZE);
                memcpy(data, ring + offset, first);
                if (n > first) memcpy(data + first, ring, n - first);
            }
            if (n > RX_SIZE || snapshot_position() - consumed > RX_SIZE)
                used = 0;
            else if (!failed)
                IMU_Decode(data, (uint16_t)n);
            consumed = end;
        }
        HAL_UART_AbortReceive(&huart7);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
