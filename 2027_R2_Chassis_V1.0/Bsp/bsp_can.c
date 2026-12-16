#include "bsp_can.h"

static uint8_t bsp_can_inited = 0;

/* FDCAN1 配置为 3 个专用发送缓冲（TxBuffersNbr=3，无发送 FIFO），
 * 因此发送走专用发送缓冲，轮询 0/1/2 找一个空闲的用。 */
#define BSP_CAN_TX_BUFFER_NUM  3u
static uint8_t bsp_can_tx_buf_idx = 0;

/* 底层发送：指定 handle，dlc 为字节数(0~8) */
static void bsp_can_send_handle(FDCAN_HandleTypeDef *hfdcan,
                                uint32_t id, uint8_t is_ext,
                                uint8_t dlc, const uint8_t *data)
{
    FDCAN_TxHeaderTypeDef tx = {0};

    if (hfdcan == NULL || data == NULL || dlc > 8)
        return;

    tx.Identifier          = id;
    tx.IdType              = is_ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = ((uint32_t)dlc) << 16;   /* DLC 编码：n 字节 = n<<16 */
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;           /* 经典 CAN，不开 BRS */
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0;

    /* 轮询专用发送缓冲，找到空闲的立即发送；全部占用时本帧丢弃 */
    for (uint8_t i = 0; i < BSP_CAN_TX_BUFFER_NUM; i++)
    {
        uint32_t loc = (uint32_t)1u << bsp_can_tx_buf_idx;
        bsp_can_tx_buf_idx = (bsp_can_tx_buf_idx + 1u) % BSP_CAN_TX_BUFFER_NUM;

        if (HAL_FDCAN_AddMessageToTxBuffer(hfdcan, &tx, data, loc) == HAL_OK)
        {
            HAL_FDCAN_EnableTxBufferRequest(hfdcan, loc);
            return;
        }
    }
}

void BSP_CAN_Init(void)
{
    FDCAN_FilterTypeDef sFilter = {0};

    /* 1. 全局滤波：未匹配的帧一律丢弃（标准/扩展 + 远程帧） */
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                 FDCAN_REJECT,          /* 未匹配标准帧 */
                                 FDCAN_REJECT,          /* 未匹配扩展帧 */
                                 FDCAN_FILTER_REMOTE,   /* 拒绝标准远程帧 */
                                 FDCAN_FILTER_REMOTE);  /* 拒绝扩展远程帧 */

    /* 2. 标准帧 ID 范围滤波 -> FIFO0（电机回传） */
    sFilter.IdType       = FDCAN_STANDARD_ID;
    sFilter.FilterIndex  = 0;
    sFilter.FilterType   = FDCAN_FILTER_RANGE;
    sFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilter.FilterID1    = BSP_CAN_RX_STD_MIN;
    sFilter.FilterID2    = BSP_CAN_RX_STD_MAX;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilter);

    /* 3. 启动 FDCAN */
    HAL_FDCAN_Start(&hfdcan1);

    bsp_can_inited = 1;
}

void BSP_CAN_Send(uint32_t id, uint8_t is_ext, uint8_t dlc, const uint8_t *data)
{
    bsp_can_send_handle(&hfdcan1, id, is_ext, dlc, data);
}

/* 兼容旧接口：4 个 int16 -> 8 字节，标准帧 */
void send_can_data(FDCAN_HandleTypeDef *hfdcan, uint32_t id, int16_t *data)
{
    uint8_t buf[8];

    if (data == NULL)
        return;

#if BSP_CAN_MOTOR_BIG_ENDIAN
    for (uint8_t i = 0; i < 4; i++)
    {
        buf[2 * i]     = (uint8_t)(data[i] >> 8);
        buf[2 * i + 1] = (uint8_t)(data[i] & 0xFF);
    }
#else
    for (uint8_t i = 0; i < 4; i++)
    {
        buf[2 * i]     = (uint8_t)(data[i] & 0xFF);
        buf[2 * i + 1] = (uint8_t)(data[i] >> 8);
    }
#endif

    bsp_can_send_handle(hfdcan, id, 0, 8, buf);
}

uint8_t BSP_CAN_Recv(BSP_CAN_Frame_t *frame)
{
    FDCAN_RxHeaderTypeDef rx = {0};

    if (!bsp_can_inited || frame == NULL)
        return 0;

    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) == 0)
        return 0;

    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx, frame->data) != HAL_OK)
        return 0;

    frame->id     = rx.Identifier;
    frame->is_ext = (rx.IdType == FDCAN_EXTENDED_ID) ? 1 : 0;
    frame->dlc    = (uint8_t)(rx.DataLength >> 16);

    return 1;
}
