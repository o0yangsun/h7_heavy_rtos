/**
  ******************************************************************************
  * @file    board_link.c
  * @brief   板间链路实现，详见 board_link.h
  ******************************************************************************
  */

#include "board_link.h"
#include "board_can.h"
#include "board_role.h"

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

#if ENABLE_BOARD_LINK

volatile bd_link_diag_t g_bd_link_diag;

/* ------------------------------- 槽位映射 -------------------------------- */

typedef enum
{
    BD_SLOT_CMD = 0,
    BD_SLOT_GIM_ATT,
    BD_SLOT_HELLO,
    BD_SLOT_STATUS,
    BD_SLOT_POWER,
    BD_SLOT_REFEREE,
    BD_SLOT_FAULT,
    BD_SLOT_CHS_ATT,
    BD_SLOT_COUNT
} bd_slot_e;

static const uint32_t s_slot_id[BD_SLOT_COUNT] =
{
    BD_ID_CMD,
    BD_ID_GIM_ATT,
    BD_ID_HELLO,
    BD_ID_STATUS,
    BD_ID_POWER,
    BD_ID_REFEREE,
    BD_ID_FAULT,
    BD_ID_CHS_ATT
};

/* ------------------------------- 内部状态 -------------------------------- */

/* 每个槽位独立存放原始载荷。
 * 不能用共享联合体：载荷长度不同，8 字节的 0x302 会截断并覆盖 16 字节的 0x300，
 * 消费方会把姿态角当成速度指令，表现为周期性抖动。 */
static uint8_t s_slot_buf[BD_SLOT_COUNT][BD_LEN_MAX];
static uint8_t s_slot_len[BD_SLOT_COUNT];

static uint32_t s_last_rx_ms[BD_SLOT_COUNT];
static uint8_t  s_rx_alive[BD_SLOT_COUNT];
static uint8_t  s_same_cnt[BD_SLOT_COUNT];
static uint8_t  s_tx_alive[BD_SLOT_COUNT];
static uint32_t s_last_rx_any_ms;

/* 最近一次握手的版本和角色，须与 HELLO 时效一起检查。 */
static volatile uint8_t s_peer_version;
static volatile uint8_t s_peer_role;

/* ------------------------------- 内部函数 -------------------------------- */

static uint8_t slot_of_id(uint32_t id)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)BD_SLOT_COUNT; i++)
    {
        if (s_slot_id[i] == id)
        {
            return i;
        }
    }

    return (uint8_t)BD_SLOT_COUNT;
}

/**
 * @brief 本板是否应当接收该 ID
 * @note  上板只收下板的状态类帧，下板只收上板的指令类帧；
 *        方向不符视为配置错误，计入 rx_wrong_dir 便于排查接反。
 *        握手帧双向发送，必须放行，否则对端版本与角色永远读不到。
 */
static uint8_t id_allowed(uint32_t id)
{
    if (id == BD_ID_HELLO)
    {
        return 1U;
    }

#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
    return ((id >= BD_ID_STATUS) && (id <= BD_ID_CHS_ATT)) ? 1U : 0U;
#else
    return ((id >= BD_ID_CMD) && (id <= BD_ID_EVENT_ACK)) ? 1U : 0U;
#endif
}

static uint32_t slot_timeout_ms(uint8_t slot)
{
    switch (slot)
    {
        case BD_SLOT_CMD:
        case BD_SLOT_STATUS:
            return BD_TIMEOUT_FAST_MS;
        default:
            return BD_TIMEOUT_SLOW_MS;
    }
}

static uint8_t slot_latest(uint8_t slot, void *out, uint8_t out_len)
{
    uint32_t now;
    uint8_t  ok;

    /* 新鲜度在此现算，不依赖 bd_link_update() 的调用时机：
     * 消费方可能跑在 MotorTask 回调里，早于链路线程。 */
    taskENTER_CRITICAL();
    now = HAL_GetTick();
    ok = ((s_last_rx_ms[slot] != 0U) &&
          ((uint32_t)(now - s_last_rx_ms[slot]) < slot_timeout_ms(slot))) ? 1U : 0U;

    if (ok != 0U)
    {
        ok = bd_proto_unpack(s_slot_id[slot], s_slot_buf[slot], s_slot_len[slot], out);
    }

    if (ok == 0U)
    {
        memset(out, 0, out_len);
    }
    taskEXIT_CRITICAL();

    return ok;
}

/* -------------------------------- 接口 ---------------------------------- */

void bd_link_init(void)
{
    memset((void *)&g_bd_link_diag, 0, sizeof(g_bd_link_diag));
    memset(s_slot_buf, 0, sizeof(s_slot_buf));
    memset(s_slot_len, 0, sizeof(s_slot_len));
    memset(s_last_rx_ms, 0, sizeof(s_last_rx_ms));
    memset(s_rx_alive, 0, sizeof(s_rx_alive));
    memset(s_same_cnt, 0, sizeof(s_same_cnt));
    memset(s_tx_alive, 0, sizeof(s_tx_alive));
    s_last_rx_any_ms = 0U;

    s_peer_version = 0U;
    s_peer_role    = 0U;
}

void bd_link_rx_isr(uint32_t id, const uint8_t *data, uint8_t len)
{
    uint8_t slot = slot_of_id(id);
    uint8_t expect;
    uint8_t alive;

    if (slot >= (uint8_t)BD_SLOT_COUNT)
    {
        g_bd_link_diag.rx_bad_id++;
        return;
    }

    if (id_allowed(id) == 0U)
    {
        g_bd_link_diag.rx_wrong_dir++;
        return;
    }

    expect = bd_proto_len(id);
    if ((expect == 0U) || (len != expect))
    {
        g_bd_link_diag.rx_bad_len++;
        return;
    }

    /* 连续多帧 alive 不变说明对端没有刷新发送计数，按丢帧统计 */
    alive = data[BD_ALIVE_OFFSET(len)];
    if (s_slot_len[slot] && alive == s_rx_alive[slot])
    {
        if (s_same_cnt[slot] < 0xFFU)
        {
            s_same_cnt[slot]++;
        }
        if (s_same_cnt[slot] >= BD_ALIVE_MAX_GAP)
        {
            g_bd_link_diag.rx_alive_gap++;
            s_same_cnt[slot] = 0U;
        }
        /* 重复控制、状态和握手帧不续期。同序号内容冲突时立即作废，
         * 防止旧的使能位掩盖急停。下一个新序号重新建立有效快照。 */
        if (slot == BD_SLOT_CMD || slot == BD_SLOT_STATUS || slot == BD_SLOT_HELLO)
        {
            if (memcmp(data, s_slot_buf[slot], len) != 0)
                s_last_rx_ms[slot] = 0U;
            return;
        }
    }
    else
    {
        s_rx_alive[slot] = alive;
        s_same_cnt[slot] = 0U;
    }

    /* 写入本槽位自己的缓冲，长度不同的消息不会互相截断 */
    memcpy(s_slot_buf[slot], data, len);
    s_slot_len[slot] = len;

    s_last_rx_ms[slot] = HAL_GetTick();
    s_last_rx_any_ms  = s_last_rx_ms[slot];
    g_bd_link_diag.rx_frames++;
    g_bd_link_diag.last_rx_ms = s_last_rx_any_ms;

    if (id == BD_ID_HELLO)
    {
        bd_hello_t h;

        if (bd_proto_unpack(BD_ID_HELLO, data, len, &h) != 0U)
        {
            s_peer_version = h.version;
            s_peer_role    = h.role;

            g_bd_link_diag.peer_version = s_peer_version;
            g_bd_link_diag.peer_role    = s_peer_role;
        }
    }
}

uint8_t bd_link_tx(uint32_t id, const void *msg)
{
    uint8_t buf[BD_LEN_MAX];
    uint8_t slot;
    uint8_t n;

    /* 事件通道自带 seq 与 CRC8，不使用 alive，也不占周期广播的槽位 */
    if ((id == BD_ID_EVENT) || (id == BD_ID_EVENT_ACK))
    {
        n = bd_proto_pack(id, msg, buf);
        if (n == 0U)
        {
            return 0U;
        }

        if (bd_can_send(id, buf, n) == 0U)
        {
            g_bd_link_diag.tx_fail++;
            return 0U;
        }

        g_bd_link_diag.tx_frames++;
        return 1U;
    }

    slot = slot_of_id(id);
    if (slot >= (uint8_t)BD_SLOT_COUNT)
    {
        return 0U;
    }

    n = bd_proto_pack(id, msg, buf);
    if (n == 0U)
    {
        return 0U;
    }

    buf[BD_ALIVE_OFFSET(n)] = s_tx_alive[slot]++;

    if (bd_can_send(id, buf, n) == 0U)
    {
        g_bd_link_diag.tx_fail++;
        return 0U;
    }

    g_bd_link_diag.tx_frames++;
    return 1U;
}

void bd_link_update(uint32_t now_ms)
{
    /* 以临界区内的当前时刻为准，避免 ISR 刚收到新帧导致无符号时间差回绕。 */
    taskENTER_CRITICAL();
    now_ms = HAL_GetTick();
    g_bd_link_diag.online = ((s_last_rx_any_ms != 0U) &&
                             ((uint32_t)(now_ms - s_last_rx_any_ms) < BD_TIMEOUT_SLOW_MS)) ? 1U : 0U;

    taskEXIT_CRITICAL();
    g_bd_link_diag.peer_ok = bd_link_peer_ok();
}

uint8_t bd_link_get_cmd(bd_cmd_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_CMD, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_get_status(bd_status_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_STATUS, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_get_power(bd_power_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_POWER, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_get_referee(bd_referee_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_REFEREE, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_get_gim_att(bd_gim_att_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_GIM_ATT, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_get_chs_att(bd_chs_att_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_CHS_ATT, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_get_fault(bd_fault_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_FAULT, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_get_hello(bd_hello_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }
    return slot_latest(BD_SLOT_HELLO, out, (uint8_t)sizeof(*out));
}

uint8_t bd_link_online(void)
{
    return g_bd_link_diag.online;
}

uint8_t bd_link_peer_ok(void)
{
    taskENTER_CRITICAL();
    uint32_t last = s_last_rx_ms[BD_SLOT_HELLO];
    uint8_t ok = last && (uint32_t)(HAL_GetTick() - last) < BD_TIMEOUT_SLOW_MS &&
                 s_peer_version == BD_PROTO_VERSION &&
#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
                 s_peer_role == BD_ROLE_CODE_CHASSIS;
#else
                 s_peer_role == BD_ROLE_CODE_GIMBAL;
#endif
    taskEXIT_CRITICAL();
    return ok;
}

#else /* ENABLE_BOARD_LINK */

volatile bd_link_diag_t g_bd_link_diag;

void bd_link_init(void) {}
void bd_link_rx_isr(uint32_t id, const uint8_t *data, uint8_t len) { (void)id; (void)data; (void)len; }
uint8_t bd_link_tx(uint32_t id, const void *msg) { (void)id; (void)msg; return 0U; }
void bd_link_update(uint32_t now_ms) { (void)now_ms; }
uint8_t bd_link_get_cmd(bd_cmd_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_get_status(bd_status_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_get_power(bd_power_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_get_referee(bd_referee_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_get_gim_att(bd_gim_att_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_get_chs_att(bd_chs_att_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_get_fault(bd_fault_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_get_hello(bd_hello_t *out) { if (out != NULL) { memset(out, 0, sizeof(*out)); } return 0U; }
uint8_t bd_link_online(void) { return 0U; }
uint8_t bd_link_peer_ok(void) { return 0U; }

#endif /* ENABLE_BOARD_LINK */
