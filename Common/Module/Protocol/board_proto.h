/**
  ******************************************************************************
  * @file    board_proto.h
  * @brief   BCP-B 板间消息：ID、载荷结构与编解码
  *
  *   全部载荷小端、定点整数，浮点不出板。缩放系数只在本文件与 board_proto.c
  *   中定义，两端必须使用同一份源文件。
  ******************************************************************************
  */

#ifndef BOARD_PROTO_H
#define BOARD_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ------------------------------- 消息 ID -------------------------------- */
/* 编号按方向分段：0x300~0x30F 上板发，0x310~0x31F 下板发。
 * 0x301 已被合并进 0x300（yaw 参考与拨弹命令同帧下发），号段留空不复用。 */

/* 上板 -> 下板 */
#define BD_ID_CMD                   0x300U  /* 底盘+云台指令 */
#define BD_ID_GIM_ATT               0x302U  /* 云台姿态 */
#define BD_ID_HELLO                 0x303U  /* 握手/版本 */
#define BD_ID_EVENT                 0x304U  /* 一次性事件，带 seq 与 CRC8 */
#define BD_ID_EVENT_ACK             0x316U  /* 事件应答 */

/* 下板 -> 上板 */
#define BD_ID_STATUS                0x310U  /* 底盘+yaw 状态 */
#define BD_ID_POWER                 0x311U  /* 功率/超电 */
#define BD_ID_REFEREE               0x312U  /* 裁判数据 */
#define BD_ID_FAULT                 0x313U  /* 下板错误与在线位图 */
#define BD_ID_CHS_ATT               0x314U  /* 底盘姿态 */

/* ------------------------------ 载荷长度 -------------------------------- */
#define BD_LEN_CMD                  20U
#define BD_LEN_GIM_ATT              8U
#define BD_LEN_HELLO                8U
#define BD_LEN_EVENT                8U
#define BD_LEN_EVENT_ACK            8U
#define BD_LEN_STATUS               20U
#define BD_LEN_POWER                8U
#define BD_LEN_REFEREE              24U
#define BD_LEN_FAULT                8U
#define BD_LEN_CHS_ATT              8U
#define BD_LEN_MAX                  24U

/* --------------------------- 线上字节布局 ------------------------------- */
/* 全部小端。除事件帧外，末字节恒为 alive 递增计数。
 *
 * 0x300 20B  vx(0-1) vy(2-3) vw(4-5) yaw_ref(6-7) trg_mode(8) shot_seq(9)
 *            flags(10) chs_mode(11) pitch(12-13) rod(14-15) aux(16)
 *            保留(17-18) alive(19)
 * 0x302  8B  pitch(0-1) roll(2-3) yaw(4-5) flags(6) alive(7)
 * 0x303  8B  version(0) role(1) fw(2) uptime(3-4) flags(5) 保留(6) alive(7)
 * 0x304  8B  seq(0) opcode(1) arg(2-4) 保留(5) crc8(6) 保留(7)  无 alive
 * 0x310 20B  vx(0-1) vy(2-3) vw(4-5) yaw_ecd(6-7) yaw_rpm(8-9)
 *            gyro_z(10-11) yaw_cur(12-13) flags(14) trig_fault(15)
 *            trig_temp(16) trig_ready(17) 保留(18) alive(19)
 * 0x311  8B  bat_pwr(0-1) tot_pwr(2-3) cap_pct(4) flags(5) scale(6) alive(7)
 * 0x312 24B  heat_lim(0-1) barrel(2-3) cool(4) bullets(5) hp(6-7)
 *            pwr_lim(8-9) buf_e(10-11) progress(12) robot_id(13) color(14)
 *            level(15) remain(16-17) chs_pwr(18-19) online(20) flags(21)
 *            保留(22) alive(23)
 * 0x313  8B  err(0-1) wheel_on(2) uptime(3-4) flags(5) 保留(6) alive(7)
 * 0x314  8B  roll(0-1) pitch(2-3) yaw_rate(4-5) flags(6) alive(7)
 * 0x316  8B  与 0x304 同构
 */

/* 每帧最后一个字节恒为 alive 递增计数，由链路层统一填写 */
#define BD_ALIVE_OFFSET(len)        ((uint8_t)((len) - 1U))

/* ------------------------------ 角色编码 -------------------------------- */
#define BD_ROLE_CODE_GIMBAL         0x01U
#define BD_ROLE_CODE_CHASSIS        0x02U

/* --------------------------- 0x300 指令标志 ----------------------------- */
/* bit0 保留给"角度参考"模式，当前不支持：置 1 时下板 yaw 速度环会拒绝出力，
 * 避免把角度值当作角速度使用。上板始终发 0。 */
#define BD_CMD_F_REF_ANGLE          0x01U
#define BD_CMD_F_YAW_EN             0x02U
#define BD_CMD_F_TRIGGER_EN         0x04U
#define BD_CMD_F_FRICTION_REQ       0x08U
#define BD_CMD_F_SUPERCAP_REQ       0x10U
#define BD_CMD_F_SPIN               0x20U
#define BD_CMD_F_RELAX              0x40U
#define BD_CMD_F_ESTOP              0x80U

/* 0x300 字节 16，保留 bit0 的对接标志，bit1 区分精细对接。 */
#define BD_AUX_ACTIVE               0x01U
#define BD_AUX_DOCK                 0x03U

/* 底盘模式，与 chassis_mode_e 的取值保持一致 */
#define BD_CHASSIS_RELAX            0U
#define BD_CHASSIS_NORMAL           1U
#define BD_CHASSIS_STOP             2U

/* 拨弹模式，与 shoot_trigger_mode_e 的取值保持一致。
 * 双板当前只下发 STOP/SINGLE/REVERSE，AUTO 由下板拒绝。 */
#define BD_TRIGGER_STOP             0U
#define BD_TRIGGER_SINGLE           1U
#define BD_TRIGGER_AUTO             2U
#define BD_TRIGGER_REVERSE          3U

/* 拨盘故障位，低三位沿用 SHOOT_FAULT_* 的定义。
 * 摩擦轮部分在上板本地判定，拨盘部分在下板判定后经 0x310 回传。 */
#define BD_TRIG_F_FRIC_STALL        0x01U
#define BD_TRIG_F_TRIGGER_STALL     0x02U  /* 动作阶段低速大电流锁存 */
#define BD_TRIG_F_OVERHEAT          0x04U
#define BD_TRIG_F_OFFLINE           0x08U
#define BD_TRIG_F_DRIVE             0x10U  /* 电调、超速、位置异常或初始化失败 */
#define BD_TRIG_F_LINK              0x20U  /* 下板未收到有效指令或握手 */
#define BD_TRIG_F_HOLD              0x40U  /* 保位阶段持续低速受力，可恢复活动故障 */
#define BD_TRIG_F_COMMAND           0x80U  /* 收到非法或不支持的拨盘模式 */

/* --------------------------- 0x310 状态标志 ----------------------------- */
#define BD_ST_F_CMD_APPLIED         0x01U
#define BD_ST_F_FALL                0x02U
#define BD_ST_F_OFF_GROUND          0x04U
#define BD_ST_F_STALL               0x08U
#define BD_ST_F_CAP_ONLINE          0x10U
#define BD_ST_F_MODE_SHIFT          5U
#define BD_ST_F_MODE_MASK           (0x03U << BD_ST_F_MODE_SHIFT)

/* --------------------------- 0x311 功率标志 ----------------------------- */
#define BD_PWR_F_CAP_ONLINE         0x01U
#define BD_PWR_F_CAP_NORMAL         0x02U
#define BD_PWR_F_SUPPLY_OK          0x04U
#define BD_PWR_F_LIMITED            0x08U
#define BD_PWR_F_SRC_SHIFT          4U
#define BD_PWR_F_SRC_MASK           (0x07U << BD_PWR_F_SRC_SHIFT)

/* --------------------------- 0x302 云台标志 ----------------------------- */
#define BD_GIM_F_IMU_OK             0x01U
#define BD_GIM_F_VISION_OK          0x02U
#define BD_GIM_F_RC_OK              0x04U
#define BD_GIM_F_STATE_SHIFT        3U
#define BD_GIM_F_STATE_MASK         (0x03U << BD_GIM_F_STATE_SHIFT)
#define BD_GIM_F_PROTO_BAD          0x20U

/* --------------------------- 0x314 姿态标志 ----------------------------- */
#define BD_ATT_F_IMU_OK             0x01U

/* --------------------------- 0x313 错误标志 ----------------------------- */
#define BD_FLT_F_REFEREE_ONLINE     0x01U
#define BD_FLT_F_CAP_ONLINE         0x02U
#define BD_FLT_F_TRIGGER_ONLINE     0x04U
#define BD_FLT_F_YAW_ONLINE         0x08U

/* --------------------------- 缩放系数 ----------------------------------- */
/* 只在收发两端真正做换算的地方定义，避免出现"定义了却没人用"的常量 */
#define BD_SCALE_MRPS               0.001f      /* 线速度 mm/s 与角速度 rad/s 的 0.001 倍 */
#define BD_SCALE_DPS10              0.1f        /* yaw 参考角的 0.1 deg/s 倍 */

/* ------------------------------ 数据结构 -------------------------------- */

/**
 * 0x300 底盘+云台指令，20 字节
 *
 *   0-1  vx_mmps       2-3  vy_mmps       4-5  vw_mrps
 *   6-7  yaw_ref       8    trigger_mode  9    shot_seq
 *   10   flags         11   chassis_mode  12-13 pitch_cdeg
 *   14-15 rod_cmd      16   aux_layer     17-18 yaw_speed_d10
 *   19   alive
 *
 * 字段按偏移打包，改动必须同步 bd_proto.c 的 pack/unpack 偏移。
 */
typedef struct
{
    int16_t  vx_mmps;
    int16_t  vy_mmps;
    int16_t  vw_mrps;           /**< 0.001 rad/s */
    int16_t  yaw_ref;           /**< 0.1 deg/s，仅在 flags.b0 为 0 时有效 */
    uint8_t  trigger_mode;      /**< BD_TRIGGER_* */
    uint8_t  shot_seq;          /**< 8 位循环序号，失联或跳号后不补执行 */
    uint8_t  flags;             /**< BD_CMD_F_* */
    uint8_t  chassis_mode;      /**< BD_CHASSIS_* */
    int16_t  pitch_cdeg;        /**< 云台俯仰，0.01 deg */
    int16_t  rod_cmd;           /**< 丝杆点动，-660~660 原始值，仅对接层有效 */
    uint8_t  aux_layer;         /**< 0 = 关闭，BD_AUX_ACTIVE = 普通对接，BD_AUX_DOCK = 精细对接 */
    int16_t  yaw_speed_d10;     /**< 上板 IMU 实测 yaw 角速度，0.1 deg/s，下板速度内环反馈 */
} bd_cmd_t;

/** 0x310 底盘+yaw+拨盘状态，20 字节 */
typedef struct
{
    int16_t  vx_mmps;
    int16_t  vy_mmps;
    int16_t  vw_mrps;
    uint16_t yaw_ecd;           /**< GM6020 机械角，0~8191 */
    int16_t  yaw_rpm;
    int16_t  gyro_z_dps10;      /**< 底盘角速度，0.1 deg/s */
    int16_t  yaw_current;
    uint8_t  flags;             /**< BD_ST_F_* */
    uint8_t  trig_fault;        /**< 拨盘故障位，位定义见 BD_TRIG_F_* */
    int8_t   trig_temp;         /**< 拨盘电机温度 °C */
    uint8_t  trig_ready;        /**< 1 = 反馈有效、无故障且位置到位，不代表动作完成 */
    uint8_t  reserved;
} bd_status_t;

/** 0x311 功率/超电 */
typedef struct
{
    int16_t  bat_power_dw;      /**< 0.1 W */
    int16_t  total_power_dw;    /**< 0.1 W */
    uint8_t  cap_energy;        /**< 0~100 % */
    uint8_t  flags;             /**< BD_PWR_F_* */
    uint8_t  scale;             /**< 0~255 映射 0~1 */
} bd_power_t;

/** 0x312 裁判数据 */
typedef struct
{
    uint16_t heat_limit;
    uint16_t barrel_heat;
    uint8_t  cooling;
    uint8_t  bullets;
    uint16_t hp;
    uint16_t power_limit;
    uint16_t buffer_energy;
    uint8_t  game_progress;
    uint8_t  robot_id;
    uint8_t  color;             /**< 0 红，1 蓝 */
    uint8_t  level;
    uint16_t stage_remain_time; /**< 秒 */
    uint16_t chassis_power_dw;  /**< 0.1 W */
    uint8_t  online;
    uint8_t  flags;
} bd_referee_t;

/** 0x302 云台姿态 */
typedef struct
{
    int16_t  pitch_cdeg;
    int16_t  roll_cdeg;
    int16_t  yaw_cdeg;          /**< 本板零点，仅供诊断，禁止与下板相减 */
    uint8_t  flags;             /**< BD_GIM_F_* */
} bd_gim_att_t;

/** 0x314 底盘姿态 */
typedef struct
{
    int16_t  roll_cdeg;
    int16_t  pitch_cdeg;
    int16_t  yaw_rate_dps10;
    uint8_t  flags;             /**< BD_ATT_F_* */
} bd_chs_att_t;

/** 0x313 下板错误与在线 */
typedef struct
{
    uint16_t err_code;
    uint8_t  wheel_online;      /**< bit0~3 对应 ID1~ID4 */
    uint16_t uptime_s;
    uint8_t  flags;             /**< BD_FLT_F_* */
} bd_fault_t;

/** 0x303 握手/版本 */
typedef struct
{
    uint8_t  version;
    uint8_t  role;              /**< BD_ROLE_CODE_* */
    uint8_t  fw_version;
    uint16_t uptime_s;
    uint8_t  flags;
} bd_hello_t;

/** 0x304 / 0x316 一次性事件与应答，本阶段只定义不启用 */
typedef struct
{
    uint8_t  seq;
    uint8_t  opcode;
    uint8_t  arg[3];
} bd_event_t;

/* ------------------------------ 编解码 ---------------------------------- */

/**
 * @brief 由消息 ID 取载荷长度
 * @return 载荷字节数，0 表示未知 ID
 */
uint8_t bd_proto_len(uint32_t id);

/**
 * @brief 打包一帧载荷
 * @param msg  对应 ID 的结构体指针
 * @param out  至少 BD_LEN_MAX 字节
 * @return 写出的载荷长度，0 表示 ID 未知或参数非法
 * @note  末字节固定写 0，由 bd_link_tx() 覆盖为 alive 计数
 */
uint8_t bd_proto_pack(uint32_t id, const void *msg, uint8_t *out);

/**
 * @brief 解包一帧载荷
 * @param len 实际收到长度，必须与 bd_proto_len(id) 相等
 * @return 1 = 成功，0 = 长度或 ID 不匹配
 */
uint8_t bd_proto_unpack(uint32_t id, const uint8_t *in, uint8_t len, void *msg);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_PROTO_H */
