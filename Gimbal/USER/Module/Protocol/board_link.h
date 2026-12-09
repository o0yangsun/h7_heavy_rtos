/**
  ******************************************************************************
  * @file    board_link.h
  * @brief   板间链路：消息快照、新鲜度判定与诊断
  *
  *   接收在 CAN 中断里完成解码并写入影子缓冲，任务侧通过 bd_link_get_*()
  *   取临界区快照。所有新鲜度都以本板 HAL_GetTick() 计算的接收年龄判定，
  *   不使用对端时间戳，避免两板上电时基不同。
  ******************************************************************************
  */

#ifndef BOARD_LINK_H
#define BOARD_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "board_proto.h"

typedef struct
{
    uint32_t rx_frames;         /**< 通过长度与方向校验、已解码的帧 */
    uint32_t rx_bad_id;         /**< 未知消息 ID */
    uint32_t rx_bad_len;        /**< 载荷长度与 ID 不符，或解码失败 */
    uint32_t rx_wrong_dir;      /**< 本板不该接收的方向 */
    uint32_t rx_alive_gap;      /**< alive 连续多帧不变，视为对端刷新异常 */
    uint32_t tx_frames;
    uint32_t tx_fail;
    uint32_t last_rx_ms;
    uint8_t  online;            /**< 1 = 任一帧在超时窗口内 */
    uint8_t  peer_version;
    uint8_t  peer_role;
    uint8_t  peer_ok;           /**< 1 = 版本与角色均匹配 */
} bd_link_diag_t;

extern volatile bd_link_diag_t g_bd_link_diag;

void bd_link_init(void);

/**
 * @brief 接收入口，CAN 中断上下文
 * @note  完成长度校验、alive 检查、解码与接收时刻更新
 */
void bd_link_rx_isr(uint32_t id, const uint8_t *data, uint8_t len);

/**
 * @brief 打包并发送一帧，末字节自动填 alive
 * @return 1 = 已入队，0 = ID 未知或 FIFO 满
 */
uint8_t bd_link_tx(uint32_t id, const void *msg);

/**
 * @brief 刷新各消息的新鲜度
 * @note  任务上下文，建议每 1 ms 调用
 */
void bd_link_update(uint32_t now_ms);

/* 取值接口，返回 1 表示该消息仍在超时窗口内；返回 0 时 out 被清零 */
uint8_t bd_link_get_cmd(bd_cmd_t *out);
uint8_t bd_link_get_status(bd_status_t *out);
uint8_t bd_link_get_power(bd_power_t *out);
uint8_t bd_link_get_referee(bd_referee_t *out);
uint8_t bd_link_get_gim_att(bd_gim_att_t *out);
uint8_t bd_link_get_chs_att(bd_chs_att_t *out);
uint8_t bd_link_get_fault(bd_fault_t *out);
uint8_t bd_link_get_hello(bd_hello_t *out);

/** 1 = 最近 BD_TIMEOUT_SLOW_MS 内收到过任意合法帧 */
uint8_t bd_link_online(void);

/** 1 = 对端角色与协议版本均匹配 */
uint8_t bd_link_peer_ok(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_LINK_H */
