/**
  ******************************************************************************
  * @file    board_can.c
  * @brief   板间链路 CAN3 传输层实现，详见 board_can.h
  ******************************************************************************
  */

#include "board_can.h"
#include "board_role.h"
#include "board_link.h"

#include "main.h"
#include "fdcan.h"

#include <stddef.h>

#if ENABLE_BOARD_LINK

volatile bd_can_diag_t g_bd_can_diag;

/* bus-off 恢复的下次允许时刻，用于抑制单节点时的反复重试 */
static uint32_t s_retry_ms;

/* FD 的 DLC 是 8/12/16/20/24/32/48/64 的非线性编码，收发两侧都必须查表 */
static const uint8_t s_dlc_to_len[16] =
{
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
};

static uint8_t len_to_dlc(uint8_t len, uint32_t *dlc)
{
    if (len <= 8U)
    {
        *dlc = (uint32_t)len;
        return 1U;
    }
    if (len <= 12U) { *dlc = FDCAN_DLC_BYTES_12; return 1U; }
    if (len <= 16U) { *dlc = FDCAN_DLC_BYTES_16; return 1U; }
    if (len <= 20U) { *dlc = FDCAN_DLC_BYTES_20; return 1U; }
    if (len <= 24U) { *dlc = FDCAN_DLC_BYTES_24; return 1U; }
    if (len <= 32U) { *dlc = FDCAN_DLC_BYTES_32; return 1U; }
    if (len <= 48U) { *dlc = FDCAN_DLC_BYTES_48; return 1U; }
    if (len <= 64U) { *dlc = FDCAN_DLC_BYTES_64; return 1U; }

    return 0U;
}

void bd_can_init(void)
{
    FDCAN_FilterTypeDef filter = {0};

    g_bd_can_diag.ready = 0U;

    (void)HAL_FDCAN_DeInit(&hfdcan3);

    hfdcan3.Instance                  = BOARD_LINK_INSTANCE;
    hfdcan3.Init.FrameFormat          = FDCAN_FRAME_FD_BRS;
    hfdcan3.Init.Mode                 = FDCAN_MODE_NORMAL;
    /* 关闭自动重传：无对端时帧会在 TX FIFO 里无限重试，FIFO 塞满后
     * 连握手帧都发不出去。本协议全部是周期幂等广播，丢一帧由下一帧补上，
     * 不需要硬件重传，关掉反而能让故障期保持可用。 */
    hfdcan3.Init.AutoRetransmission   = DISABLE;
    hfdcan3.Init.TransmitPause        = DISABLE;
    hfdcan3.Init.ProtocolException    = ENABLE;

    hfdcan3.Init.NominalPrescaler     = BD_NOM_PRESCALER;
    hfdcan3.Init.NominalSyncJumpWidth = BD_NOM_SJW;
    hfdcan3.Init.NominalTimeSeg1      = BD_NOM_TS1;
    hfdcan3.Init.NominalTimeSeg2      = BD_NOM_TS2;

    hfdcan3.Init.DataPrescaler        = BD_DATA_PRESCALER;
    hfdcan3.Init.DataSyncJumpWidth    = BD_DATA_SJW;
    hfdcan3.Init.DataTimeSeg1         = BD_DATA_TS1;
    hfdcan3.Init.DataTimeSeg2         = BD_DATA_TS2;

    hfdcan3.Init.MessageRAMOffset     = BD_MESSAGE_RAM_OFFSET;
    hfdcan3.Init.StdFiltersNbr        = 1U;
    hfdcan3.Init.ExtFiltersNbr        = 0U;
    hfdcan3.Init.RxFifo0ElmtsNbr      = BD_RX_FIFO_ELMTS;
    hfdcan3.Init.RxFifo0ElmtSize      = FDCAN_DATA_BYTES_32;
    hfdcan3.Init.RxFifo1ElmtsNbr      = 0U;
    hfdcan3.Init.RxFifo1ElmtSize      = FDCAN_DATA_BYTES_32;
    hfdcan3.Init.RxBuffersNbr         = 0U;
    hfdcan3.Init.RxBufferSize         = FDCAN_DATA_BYTES_32;
    hfdcan3.Init.TxEventsNbr          = 0U;
    hfdcan3.Init.TxBuffersNbr         = 0U;
    hfdcan3.Init.TxFifoQueueElmtsNbr  = BD_TX_FIFO_ELMTS;
    hfdcan3.Init.TxFifoQueueMode      = FDCAN_TX_FIFO_OPERATION;
    hfdcan3.Init.TxElmtSize           = FDCAN_DATA_BYTES_32;

    if (HAL_FDCAN_Init(&hfdcan3) != HAL_OK)
    {
        return;
    }

    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000U;
    filter.FilterID2    = 0x000U;
    (void)HAL_FDCAN_ConfigFilter(&hfdcan3, &filter);

    (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan3,
                                       FDCAN_REJECT,
                                       FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE,
                                       FDCAN_REJECT_REMOTE);

    if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
    {
        return;
    }

    (void)HAL_FDCAN_ActivateNotification(&hfdcan3,
                                         FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF,
                                         0U);

    g_bd_can_diag.ready = 1U;
}

uint8_t bd_can_is_ready(void)
{
    return g_bd_can_diag.ready;
}

uint8_t bd_can_send(uint32_t id, const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef tx = {0};
    uint32_t dlc = 0U;

    /* 初始化失败时句柄不可用，避免向未配置的外设投递 */
    if (g_bd_can_diag.ready == 0U)
    {
        return 0U;
    }

    if ((data == NULL) || (len_to_dlc(len, &dlc) == 0U))
    {
        return 0U;
    }

    tx.Identifier          = id;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = dlc;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_ON;
    tx.FDFormat            = FDCAN_FD_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &tx, (uint8_t *)data) != HAL_OK)
    {
        g_bd_can_diag.tx_busy++;
        return 0U;
    }

    g_bd_can_diag.tx_frames++;
    return 1U;
}

void bd_can_rx_isr(uint32_t its)
{
    if ((its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) > 0U)
    {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t data[64];
        uint8_t len;

        if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &rx, data) != HAL_OK)
        {
            break;
        }

        if (rx.IdType != FDCAN_STANDARD_ID)
        {
            g_bd_can_diag.rx_id_err++;
            continue;
        }

        if (rx.DataLength >= 16U)
        {
            g_bd_can_diag.rx_len_err++;
            continue;
        }

        len = s_dlc_to_len[rx.DataLength];
        g_bd_can_diag.rx_all++;
        bd_link_rx_isr(rx.Identifier, data, len);
    }
}

void bd_can_poll(uint32_t now_ms)
{
    uint32_t ecr;

    if (g_bd_can_diag.ready == 0U)
    {
        return;
    }

    ecr = hfdcan3.Instance->ECR;
    g_bd_can_diag.tec = ecr & 0xFFU;
    g_bd_can_diag.rec = (ecr >> 8) & 0x7FU;

    if ((hfdcan3.Instance->PSR & FDCAN_PSR_BO) == 0U)
    {
        /* 总线正常时解除冷却，下一次出错可立即恢复 */
        s_retry_ms = now_ms;
        return;
    }

    /* 对端未上电时单节点会反复进入 bus-off。不加冷却会每毫秒 Stop/Start 一次，
     * 既浪费 CPU 又让 busoff 计数失去诊断意义，因此按固定间隔重试。 */
    if ((int32_t)(now_ms - s_retry_ms) < 0)
    {
        return;
    }

    s_retry_ms = now_ms + BD_BUS_RETRY_MS;

    g_bd_can_diag.busoff++;
    (void)HAL_FDCAN_AbortTxRequest(&hfdcan3, 0xFFU);
    (void)HAL_FDCAN_Stop(&hfdcan3);
    (void)HAL_FDCAN_Start(&hfdcan3);
}

void bd_can_set_loopback(uint8_t on)
{
    if (on != 0U)
    {
        hfdcan3.Instance->CCCR |= FDCAN_CCCR_TEST;
        hfdcan3.Instance->TEST |= FDCAN_TEST_LBCK;
        g_bd_can_diag.loopback = 1U;
    }
    else
    {
        hfdcan3.Instance->TEST &= ~FDCAN_TEST_LBCK;
        hfdcan3.Instance->CCCR &= ~FDCAN_CCCR_TEST;
        g_bd_can_diag.loopback = 0U;
    }
}

#else /* ENABLE_BOARD_LINK */

volatile bd_can_diag_t g_bd_can_diag;

void bd_can_init(void)
{
}

uint8_t bd_can_is_ready(void)
{
    return 0U;
}

uint8_t bd_can_send(uint32_t id, const uint8_t *data, uint8_t len)
{
    (void)id;
    (void)data;
    (void)len;
    return 0U;
}

void bd_can_rx_isr(uint32_t its)
{
    (void)its;
}

void bd_can_poll(uint32_t now_ms)
{
    (void)now_ms;
}

void bd_can_set_loopback(uint8_t on)
{
    (void)on;
}

#endif /* ENABLE_BOARD_LINK */
