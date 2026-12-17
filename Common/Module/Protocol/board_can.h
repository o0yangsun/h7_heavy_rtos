/**
  ******************************************************************************
  * @file    board_can.h
  * @brief   板间链路 CAN3 传输层：FDCAN FD 收发、bus-off 恢复与统计
  *
  *   CAN3 被本条链路独占，不经过 dj_motor 的电机收发路径。dj_motor 的
  *   RX/错误回调只负责把 FDCAN3 的报文转发进来。
  ******************************************************************************
  */

#ifndef BOARD_CAN_H
#define BOARD_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct
{
    uint32_t tx_frames;     /**< 成功入队帧数 */
    uint32_t tx_busy;       /**< TX FIFO 满或未就绪导致入队失败 */
    uint32_t rx_all;        /**< 收到的全部标准数据帧，含链路层随后丢弃的 */
    uint32_t rx_id_err;     /**< 非标准 ID 帧 */
    uint32_t rx_len_err;    /**< DLC 无法换算的帧 */
    uint32_t busoff;        /**< bus-off 次数 */
    uint32_t tec;           /**< 发送错误计数 */
    uint32_t rec;           /**< 接收错误计数 */
    uint8_t  ready;         /**< 1 = 初始化完成 */
    uint8_t  loopback;      /**< 1 = 内部自环 */
} bd_can_diag_t;

extern volatile bd_can_diag_t g_bd_can_diag;

/**
 * @brief 按 FD 参数重新初始化 FDCAN3
 * @note  必须在 MX_FDCAN3_Init() 之后调用；dj_motor_can_init() 会跳过 CAN3
 */
void bd_can_init(void);

/** 1 = 初始化成功 */
uint8_t bd_can_is_ready(void);

/**
 * @brief 发送一帧标准 FD 数据帧
 * @param len 必须落在 FD 合法长度：0~8、12、16、20、24、32、48、64
 * @return 1 = 已入队，0 = 参数非法或 FIFO 满
 */
uint8_t bd_can_send(uint32_t id, const uint8_t *data, uint8_t len);

/**
 * @brief 接收入口，由 dj_motor 的 HAL_FDCAN_RxFifo0Callback 转发
 * @note  中断上下文
 */
void bd_can_rx_isr(uint32_t its);

/**
 * @brief bus-off 恢复与错误计数刷新
 * @note  任务上下文，建议每 1 ms 调用一次
 */
void bd_can_poll(uint32_t now_ms);

/** 内部自环，单板验证用；上板架前必须关闭 */
void bd_can_set_loopback(uint8_t on);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CAN_H */
