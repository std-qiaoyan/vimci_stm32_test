#include "bsp_fdcan.h"

#define M3508_FB_ID_BASE   0x201u

/* 4 个 C620 的反馈缓存, 下标 0~3 对应 CAN ID 1~4 */
volatile M3508_Feedback g_m3508[4];

/**
 * @brief  解析 M3508/C620 反馈帧, 数据为大端
 * @param  id   11 位标准帧 ID
 * @param  data 数据区
 * @param  len  数据长度
 */
static void m3508_parse(uint16_t id, const uint8_t *data, uint8_t len)
{
    uint8_t idx;

    if ((id < M3508_FB_ID_BASE) || (id > (M3508_FB_ID_BASE + 3u)) || (len < 7u))
    {
        return;
    }

    idx = (uint8_t)(id - M3508_FB_ID_BASE);
    g_m3508[idx].angle     = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    g_m3508[idx].speed     = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    g_m3508[idx].current   = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    g_m3508[idx].temp      = data[6];
    g_m3508[idx].last_tick = HAL_GetTick();
    g_m3508[idx].online    = 1u;
}

/**
 * @brief  CAN 初始化: 滤波器 + 启动 FDCAN1 (M3508 只用到 CAN1)
 */
void bsp_can_init(void)
{
    can_filter_init();

    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

/**
 * @brief  接收滤波器: 标准帧全部接收
 */
void can_filter_init(void)
{
    FDCAN_FilterTypeDef fdcan_filter;

    fdcan_filter.IdType       = FDCAN_STANDARD_ID;
    fdcan_filter.FilterIndex  = 0;
    fdcan_filter.FilterType   = FDCAN_FILTER_MASK;
    fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    fdcan_filter.FilterID1    = 0x00;
    fdcan_filter.FilterID2    = 0x00;   /* 掩码为 0, 接收所有标准 ID */

    HAL_FDCAN_ConfigFilter(&hfdcan1, &fdcan_filter);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);
}

/**
 * @brief  发送一帧经典 CAN 标准数据帧
 * @retval 0 成功, 1 失败
 */
uint8_t fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{
    FDCAN_TxHeaderTypeDef tx;

    if (len > 8u)
    {
        return 1u;
    }

    tx.Identifier           = id;
    tx.IdType               = FDCAN_STANDARD_ID;
    tx.TxFrameType          = FDCAN_DATA_FRAME;
    tx.DataLength           = len;                  /* 经典 CAN: 0~8 即 DLC */
    tx.ErrorStateIndicator  = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch        = FDCAN_BRS_OFF;
    tx.FDFormat             = FDCAN_CLASSIC_CAN;    /* M3508/C620 不支持 CAN FD */
    tx.TxEventFifoControl   = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker        = 0;

    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx, data) != HAL_OK)
    {
        return 1u;
    }

    return 0u;
}

/**
 * @brief  从 RX FIFO0 取一帧
 * @retval 数据长度, 0 表示没有数据
 */
uint8_t fdcanx_receive(hcan_t *hfdcan, uint16_t *rec_id, uint8_t *buf)
{
    FDCAN_RxHeaderTypeDef rx;

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, buf) != HAL_OK)
    {
        return 0u;
    }

    *rec_id = (uint16_t)rx.Identifier;

    if (rx.DataLength <= FDCAN_DLC_BYTES_8)
    {
        return (uint8_t)rx.DataLength;
    }

    return 8u;
}

/**
 * @brief  向 4 个 C620 发送电流指令
 * @param  current 4 路电流, 范围 -16384~16384, 对应 -20A~20A
 * @note   标准帧 ID 固定为 0x200; 数据大端, 每路 2 字节
 */
void m3508_send_current(hcan_t *hfdcan, const int16_t current[4])
{
    uint8_t data[8];
    uint8_t i;

    for (i = 0u; i < 4u; i++)
    {
        data[2u * i]      = (uint8_t)(((uint16_t)current[i]) >> 8);
        data[2u * i + 1u] = (uint8_t)(((uint16_t)current[i]) & 0xFFu);
    }

    (void)fdcanx_send_data(hfdcan, 0x200u, data, 8u);
}

/**
 * @brief  CAN1 接收回调: 取出帧并解析 M3508 反馈
 */
void fdcan1_rx_callback(void)
{
    uint8_t  rx_data[8];
    uint16_t rec_id;
    uint8_t  len;

    len = fdcanx_receive(&hfdcan1, &rec_id, rx_data);
    if (len > 0u)
    {
        m3508_parse(rec_id, rx_data, len);
    }
}

/**
 * @brief  RX FIFO0 中断入口
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (hfdcan == &hfdcan1)
    {
        fdcan1_rx_callback();
    }
}
