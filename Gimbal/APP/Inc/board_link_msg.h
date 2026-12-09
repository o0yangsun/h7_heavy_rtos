/**
  ******************************************************************************
  * @file    board_link_msg.h
  * @brief   板间链路帧定义：ID、物理量结构体、缩放常量
  *
  * 帧格式固定 8 字节：载荷 7 字节 + CRC8（多项式 0x31，初值 0xFF）。
  * 多字节字段一律大端。
  ******************************************************************************
  */

#ifndef BOARD_LINK_MSG_H
#define BOARD_LINK_MSG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ------------------------------- 帧 ID 分配 ------------------------------- */
/* 0x1A0~0x1A2 上板发往下板，0x1B0~0x1B3 下板发往上板 */
#define LINK_ID_CHASSIS_CMD         0x1A0U
#define LINK_ID_YAW_CMD             0x1A1U
#define LINK_ID_SHOOT_CMD           0x1A2U
#define LINK_ID_CHASSIS_FB          0x1B0U
#define LINK_ID_YAW_FB              0x1B1U
#define LINK_ID_POWER_FB            0x1B2U
#define LINK_ID_TRIGGER_FB          0x1B3U
#define LINK_ID_HEALTH_FB           0x1B4U

#define LINK_FRAME_LEN              8U
#define LINK_PAYLOAD_LEN            7U
#define LINK_CRC_INDEX              7U

/* -------------------------------- 缩放常量 -------------------------------- */
#define LINK_VX_SCALE               1.0f        /* mm/s / LSB */
#define LINK_VW_SCALE               0.001f      /* rad/s / LSB */
#define LINK_YAW_DEG_SCALE          0.01f       /* ° / LSB，范围 ±327° */
#define LINK_YAW_DPS_SCALE          0.1f        /* °/s / LSB */
#define LINK_POWER_SCALE            0.01f       /* W / LSB */
#define LINK_TRIGGER_SCALE          1.0f        /* ° / LSB，拨盘为多圈累计角 */

/* ------------------------------ 发射指令编码 ------------------------------ */
#define LINK_TRIGGER_IDLE           0U
#define LINK_TRIGGER_SINGLE         1U
#define LINK_TRIGGER_AUTO           2U
#define LINK_TRIGGER_REVERSE        3U

/* ------------------------------ 故障标志（0x1B4 D1~D2） ------------------------------
 * 只放"会影响控制可用性"的异常，不放"子系统没接"这类常态信息：
 * 后者已由 0x1B0/0x1B1/0x1B2/0x1B3 各自的 online 字段表达。 */
#define LINK_FAULT_CAN_BUSOFF       0x0001U     /* 本板任一路 CAN 出现过 bus-off */
#define LINK_FAULT_RX_CRC           0x0002U     /* 本板 1s 窗口 CRC 错超限 */
#define LINK_FAULT_FRAME_LOSS       0x0004U     /* 本板 1s 窗口丢帧超限 */
#define LINK_FAULT_CMD_NACK         0x0008U     /* 一次性命令未被对端确认 */
#define LINK_FAULT_VERSION_MISMATCH 0x0010U     /* 对端协议版本不一致 */
#define LINK_FAULT_HEALTH_TIMEOUT   0x0020U     /* 健康帧超时（对端存在但不上报） */
#define LINK_FAULT_PEER_STALE       0x0040U     /* 对端 tick 不推进，帧内容被冻结 */
#define LINK_FAULT_TX_FAIL          0x0080U     /* 本板发送入队失败（TX FIFO 满等） */

/* -------------------------------- 载荷结构 -------------------------------- */

/** 0x1A0 底盘速度指令（上 -> 下） */
typedef struct
{
    float    vx_mm_s;
    float    vy_mm_s;
    float    vw_rad_s;
    uint8_t  mode;              /**< chassis_mode_e */
    uint8_t  supercap_en;
    uint8_t  seq;
    uint8_t  valid;
    uint32_t tick_ms;
} link_chassis_cmd_t;

/** 0x1A1 yaw 指令（上 -> 下） */
typedef struct
{
    float    target_deg;
    float    target_dps;
    uint8_t  mode;              /**< 0 松开，1 角度控制 */
    uint8_t  enable;
    uint8_t  seq;
    uint8_t  valid;
    uint32_t tick_ms;
} link_yaw_cmd_t;

/** 0x1A2 发射指令与功率预算（上 -> 下） */
typedef struct
{
    uint8_t  trigger_cmd;       /**< LINK_TRIGGER_* */
    uint8_t  shoot_flags;       /**< bit0 摩擦轮使能回显，bit1 清膛 */
    uint16_t budget_w;
    float    yaw_ff_dps;        /**< IMU yaw 角速度前馈，暂未使用 */
    uint8_t  cmd_seq;           /**< 一次性命令序号，1~255 循环，0 表示无命令 */
    uint8_t  valid;
    uint32_t tick_ms;
} link_shoot_cmd_t;

/** 0x1B0 底盘反馈（下 -> 上） */
typedef struct
{
    float    vx_mm_s;
    float    vy_mm_s;
    float    vw_rad_s;
    uint8_t  online_mask;
    uint8_t  mode;
    uint8_t  seq;
    uint8_t  valid;
    uint32_t tick_ms;
} link_chassis_fb_t;

/** 0x1B1 yaw 反馈（下 -> 上） */
typedef struct
{
    uint16_t ecd;
    float    speed_rpm;
    float    angle_deg;
    uint8_t  online;
    uint8_t  seq;
    uint8_t  valid;
    uint32_t tick_ms;
} link_yaw_fb_t;

/** 0x1B2 功率与超电状态（下 -> 上） */
typedef struct
{
    float    pbat_w;
    float    ptotal_w;
    uint8_t  energy_pct;
    uint8_t  state;             /**< bit0 超电在线，bit1 超电使能 */
    uint8_t  scale_pct;         /**< 功率限幅比例 0~100 */
    uint8_t  seq;
    uint8_t  valid;
    uint32_t tick_ms;
} link_power_fb_t;

/** 0x1B3 拨弹状态（下 -> 上） */
typedef struct
{
    float    target_deg;
    float    angle_deg;
    float    speed_rpm;
    uint8_t  state;             /**< shoot_trigger_mode_e */
    uint8_t  seq;
    uint8_t  valid;
    uint32_t tick_ms;
} link_trigger_fb_t;

/** 0x1B4 健康上报（下 -> 上）
 *  D0    version
 *  D1~D2 fault_flags（小端）
 *  D3    最近 1s CRC 错数量
 *  D4    最近 1s 丢帧数量
 *  D5    ack_seq，回显最近一次已执行的一次性命令序号
 *  D6    tick，每帧 +1，用于识别"帧在发但内容冻结" */
typedef struct
{
    uint8_t  version;
    uint16_t fault_flags;
    uint8_t  crc_err_1s;
    uint8_t  loss_1s;
    uint8_t  ack_seq;
    uint8_t  tick;
    uint8_t  valid;
    uint32_t tick_ms;
} link_health_fb_t;

#ifdef __cplusplus
}
#endif

#endif /* BOARD_LINK_MSG_H */
