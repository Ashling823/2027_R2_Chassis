#include "sensor_sample.h"
#include "usart.h"
#include <stdint.h>

/*
 * R2遥控的3类帧：
 *   硬件输入(TYPE=0x02, CMD=0x0010)：摇杆+按键，INPUT_STATE
 *   上下台阶指令(TYPE=0x01, CMD=0x0040)：屏幕经遥控器转发
 *   机械臂指令(TYPE=0x01, CMD=0x0030)：臂编号、动作、保留字节
 */
#define JOYSTICK_UART huart6
#define JOYSTICK_RX_BUF_SIZE 256

#define R2_HEAD1 0xA5u
#define R2_HEAD2 0x5Au
#define R2_TYPE_TO_STM32 0x01u
#define R2_TYPE_FROM_STM32 0x02u
#define R2_CMD_INPUT_STATE 0x0010u
#define R2_CMD_ARM 0x0030u
#define R2_CMD_STAIRS 0x0040u
#define R2_MAX_DATA 64u
#define R2_INPUT_STATE_N 10u /* keys + four int16 axes + flags */

__attribute__((aligned(32))) static uint8_t joystick_rx_buf[JOYSTICK_RX_BUF_SIZE];

TaskHandle_t Joystick_RxHandle = NULL;
Robot_RC_t robot_rc;

//===============================CRC校验=================================//
static uint16_t R2_CRC16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    while (len--)
    {
        crc ^= (uint16_t)(*p++) << 8;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

// ============================== 字节解析 ============================== //
static uint8_t js_idx = 0;
static uint8_t js_frame[8 + R2_MAX_DATA];
static uint8_t js_type = 0;
static uint16_t js_cmd = 0;
static uint8_t js_n = 0;

static void Joystick_Parse(const uint8_t *f, uint8_t type, uint16_t cmd, uint8_t n)
{
    if (type == R2_TYPE_FROM_STM32 && cmd == R2_CMD_INPUT_STATE && n == R2_INPUT_STATE_N)
    {
        const uint8_t *d = &f[6]; /* DATA 起始 B6 */

        robot_rc.keys = d[0];                                    /* 按键位图 */
        robot_rc.ch_x = (int16_t)(d[1] | ((uint16_t)d[2] << 8)); /* RX 右摇杆 X */
        robot_rc.ch_y = (int16_t)(d[3] | ((uint16_t)d[4] << 8)); /* RY 右摇杆 Y */
        robot_rc.ch_z = (int16_t)(d[5] | ((uint16_t)d[6] << 8)); /* LX 左摇杆 X */
        robot_rc.ch_w = (int16_t)(d[7] | ((uint16_t)d[8] << 8)); /* LY 左摇杆 Y */

        robot_rc.last_time = xTaskGetTickCount();
        robot_rc.rx_cnt++;
    }
    else if (type == R2_TYPE_TO_STM32 && cmd == R2_CMD_STAIRS && n == 3 &&
             (f[6] == R2_STEP_UP || f[6] == R2_STEP_DOWN))
    {
        robot_rc.target_step = f[6]; /* DATA[0] */
        robot_rc.step_update_flag = 1;
    }
    else if (type == R2_TYPE_TO_STM32 && cmd == R2_CMD_ARM && n == 3)
    {
        robot_rc.arm_id = f[6];
        robot_rc.arm_action = f[7];
        robot_rc.arm_update_flag = 1;
    }
}

static void Joystick_Decode(uint8_t *buf, uint16_t pos)
{
    for (uint16_t i = 0; i < pos; i++)
    {
        uint8_t byte = buf[i];

        switch (js_idx)
        {
        case 0: /* 帧头1 */
            if (byte == R2_HEAD1)
                js_frame[js_idx++] = byte;
            break;

        case 1: /* 帧头2 */
            if (byte == R2_HEAD2)
                js_frame[js_idx++] = byte;
            else if (byte == R2_HEAD1)
                js_frame[0] = byte; /* 连续 0xA5，当作新帧头 */
            else
                js_idx = 0;
            break;

        case 2: /* TYPE */
            js_frame[js_idx++] = byte;
            js_type = byte;
            break;

        case 3: /* CMD_H */
            js_frame[js_idx++] = byte;
            js_cmd = (uint16_t)byte << 8;
            break;

        case 4: /* CMD_L */
            js_frame[js_idx++] = byte;
            js_cmd |= byte;
            break;

        case 5: /* N（DATA 长度） */
            if (byte > R2_MAX_DATA)
            {
                if (byte == R2_HEAD1)
                {
                    js_frame[0] = byte; /* 非法长度，若为帧头则重新同步 */
                    js_idx = 1;
                }
                else
                {
                    js_idx = 0;
                }
                break;
            }
            js_frame[js_idx++] = byte;
            js_n = byte;
            break;

        default: /* DATA + CRC_L + CRC_H */
            js_frame[js_idx++] = byte;
            if (js_idx >= (uint8_t)(8 + js_n))
            {
                js_idx = 0;

                uint16_t crc_len = 6 + js_n; /* 帧头到 DATA 末尾 */
                uint16_t crc_calc = R2_CRC16(js_frame, crc_len);
                uint16_t crc_recv = js_frame[crc_len] | ((uint16_t)js_frame[crc_len + 1] << 8);

                if (crc_calc == crc_recv)
                    Joystick_Parse(js_frame, js_type, js_cmd, js_n);
            }
            break;
        }
    }
}

//=============================== 接收任务 ===============================//
void Joystick_Rx_task(void *arg)
{
    (void)arg;
    uint16_t last = 0;

    for (;;)
    {
        if (JOYSTICK_UART.RxState == HAL_UART_STATE_READY)
        {
            last = 0;
            js_idx = 0;
            SCB_CleanInvalidateDCache_by_Addr(joystick_rx_buf, JOYSTICK_RX_BUF_SIZE);
            HAL_UARTEx_ReceiveToIdle_DMA(&JOYSTICK_UART, joystick_rx_buf, JOYSTICK_RX_BUF_SIZE);
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
        if (JOYSTICK_UART.RxState != HAL_UART_STATE_BUSY_RX) continue;

        uint16_t pos = (JOYSTICK_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(JOYSTICK_UART.hdmarx)) % JOYSTICK_RX_BUF_SIZE;
        if (pos == last) continue;
        SCB_InvalidateDCache_by_Addr(joystick_rx_buf, JOYSTICK_RX_BUF_SIZE);
        if (pos < last)
        {
            Joystick_Decode(joystick_rx_buf + last, JOYSTICK_RX_BUF_SIZE - last);
            last = 0;
        }
        Joystick_Decode(joystick_rx_buf + last, pos - last);
        last = pos;
    }
}
