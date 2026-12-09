/**
  ******************************************************************************
  * @file    board_link.c
  * @brief   板间链路实现，详见 board_link.h
  ******************************************************************************
  */

#include "board_link.h"

#include "main.h"
#include "dj_motor.h"
#include "robot.h"
#include "robot_config.h"
#include "crc8.h"

#include <string.h>

#if !defined(BOARD_UPPER) && !defined(BOARD_LOWER)
#error "BOARD_UPPER or BOARD_LOWER must be defined"
#endif

volatile link_diag_t g_link_diag;

/* 下行快照（下板使用） */
static link_chassis_cmd_t s_chassis_cmd;
static link_yaw_cmd_t     s_yaw_cmd;
static link_shoot_cmd_t   s_shoot_cmd;

/* 上行快照（上板使用） */
static link_chassis_fb_t  s_chassis_fb;
static link_yaw_fb_t      s_yaw_fb;
static link_power_fb_t    s_power_fb;
static link_trigger_fb_t  s_trigger_fb;
static link_health_fb_t   s_health_fb;

/* 本板健康状态（下板使用） */
static uint16_t s_local_fault;
static uint8_t  s_ack_seq;
static uint8_t  s_health_tick;
static volatile uint8_t s_health_dirty;

/* 1s 窗口统计：按帧周期推算应收帧数，与实收帧数比较得到丢帧数 */
static uint32_t s_stat_win_start;
static uint32_t s_stat_rx_expect;
static uint32_t s_stat_rx_actual;
static uint32_t s_stat_crc_in_win;
static uint8_t  s_crc_err_1s;
static uint8_t  s_loss_1s;
static uint16_t s_stat_fault;

/* 本板应收帧数/秒，用于丢帧估计 */
#if defined(BOARD_UPPER)
#define LINK_RX_EXPECT_1S   (1000U / LINK_CHS_FB_PERIOD_MS + 1000U / LINK_YAW_FB_PERIOD_MS \
                             + 1000U / LINK_POWER_FB_PERIOD_MS + 1000U / LINK_TRIGGER_FB_PERIOD_MS \
                             + 1000U / LINK_HEALTH_PERIOD_MS)
#else
#define LINK_RX_EXPECT_1S   (1000U / LINK_CHASSIS_PERIOD_MS + 1000U / LINK_YAW_PERIOD_MS \
                             + 1000U / LINK_CMD_PERIOD_MS)
#endif

/* 待发送量 */
static volatile float    s_tx_vx;
static volatile float    s_tx_vy;
static volatile float    s_tx_vw;
static volatile uint8_t  s_tx_chs_mode;
static volatile uint8_t  s_tx_supercap_en;

static volatile float    s_tx_yaw_deg;
static volatile float    s_tx_yaw_dps;
static volatile uint8_t  s_tx_yaw_mode;
static volatile uint8_t  s_tx_yaw_enable;

static volatile uint8_t  s_tx_trigger_cmd;
static volatile uint8_t  s_tx_shoot_flags;
static volatile uint16_t s_tx_budget_w;
static volatile uint8_t  s_tx_cmd_seq;

static volatile float    s_tx_fb_vx;
static volatile float    s_tx_fb_vy;
static volatile float    s_tx_fb_vw;
static volatile uint8_t  s_tx_fb_mask;
static volatile uint8_t  s_tx_fb_mode;

static volatile uint16_t s_tx_ecd;
static volatile float    s_tx_yaw_rpm;
static volatile float    s_tx_yaw_angle;
static volatile uint8_t  s_tx_yaw_online;

static volatile float    s_tx_pbat;
static volatile float    s_tx_ptotal;
static volatile uint8_t  s_tx_energy;
static volatile uint8_t  s_tx_cap_state;
static volatile uint8_t  s_tx_scale;

static volatile float    s_tx_trg_target;
static volatile float    s_tx_trg_angle;
static volatile float    s_tx_trg_rpm;
static volatile uint8_t  s_tx_trg_state;

static uint32_t s_last_tx_chassis_cmd;
static uint32_t s_last_tx_yaw_cmd;
static uint32_t s_last_tx_shoot_cmd;
static uint32_t s_last_tx_chassis_fb;
static uint32_t s_last_tx_yaw_fb;
static uint32_t s_last_tx_power_fb;
static uint32_t s_last_tx_trigger_fb;
static uint32_t s_last_tx_health_fb;

/* ------------------------------- 编解码工具 ------------------------------- */

static int16_t to_i16(float v, float scale)
{
    float x = v / scale;

    if (x > 32767.0f)
    {
        return 32767;
    }
    if (x < -32768.0f)
    {
        return -32768;
    }
    return (int16_t)x;
}

static uint16_t to_u16(float v, float scale)
{
    float x = v / scale;

    if (x > 65535.0f)
    {
        return 65535U;
    }
    if (x < 0.0f)
    {
        return 0U;
    }
    return (uint16_t)x;
}

static void put_i16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
    p[1] = (uint8_t)((uint16_t)v & 0xFFU);
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void put_u16(uint8_t *p, uint16_t v)
{
    put_i16(p, (int16_t)v);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)get_i16(p);
}

static void put_crc(uint8_t *frame)
{
    frame[LINK_CRC_INDEX] = crc8_calc(frame, LINK_PAYLOAD_LEN);
}

static void link_send(uint32_t std_id, uint8_t *frame)
{
    put_crc(frame);

    if (dj_motor_send_std(CAN_LINK, std_id, frame))
    {
        g_link_diag.tx_frames++;
    }
    else
    {
        g_link_diag.tx_error = 1U;
    }
}

/* -------------------------------- 接收处理 -------------------------------- */

static void link_rx_chassis_cmd(const uint8_t *d)
{
    s_chassis_cmd.vx_mm_s   = (float)get_i16(&d[0]) * LINK_VX_SCALE;
    s_chassis_cmd.vy_mm_s   = (float)get_i16(&d[2]) * LINK_VX_SCALE;
    s_chassis_cmd.vw_rad_s  = (float)get_i16(&d[4]) * LINK_VW_SCALE;
    s_chassis_cmd.mode      = (uint8_t)(d[6] & 0x0FU);
    s_chassis_cmd.supercap_en = (uint8_t)((d[6] >> 4) & 0x01U);
    s_chassis_cmd.seq       = (uint8_t)((d[6] >> 6) & 0x03U);
    s_chassis_cmd.tick_ms   = HAL_GetTick();
}

static void link_rx_yaw_cmd(const uint8_t *d)
{
    s_yaw_cmd.target_deg = (float)get_i16(&d[0]) * LINK_YAW_DEG_SCALE;
    s_yaw_cmd.target_dps = (float)get_i16(&d[2]) * LINK_YAW_DPS_SCALE;
    s_yaw_cmd.mode       = d[4];
    s_yaw_cmd.enable     = d[5];
    s_yaw_cmd.tick_ms    = HAL_GetTick();
}

static void link_rx_shoot_cmd(const uint8_t *d)
{
    s_shoot_cmd.trigger_cmd = d[0];
    s_shoot_cmd.shoot_flags = d[1];
    s_shoot_cmd.budget_w    = get_u16(&d[2]);
    s_shoot_cmd.yaw_ff_dps  = (float)get_i16(&d[4]) * LINK_YAW_DPS_SCALE;
    s_shoot_cmd.cmd_seq     = d[6];
    s_shoot_cmd.tick_ms     = HAL_GetTick();
}

static void link_rx_health_fb(const uint8_t *d)
{
    s_health_fb.version     = d[0];
    s_health_fb.fault_flags = get_u16(&d[1]);
    s_health_fb.crc_err_1s  = d[3];
    s_health_fb.loss_1s     = d[4];
    s_health_fb.ack_seq     = d[5];
    s_health_fb.tick        = d[6];
    s_health_fb.tick_ms     = HAL_GetTick();

    g_link_diag.peer_version = d[0];
}

static void link_rx_chassis_fb(const uint8_t *d)
{
    s_chassis_fb.vx_mm_s    = (float)get_i16(&d[0]) * LINK_VX_SCALE;
    s_chassis_fb.vy_mm_s    = (float)get_i16(&d[2]) * LINK_VX_SCALE;
    s_chassis_fb.vw_rad_s   = (float)get_i16(&d[4]) * LINK_VW_SCALE;
    s_chassis_fb.online_mask = (uint8_t)(d[6] & 0x0FU);
    s_chassis_fb.mode       = (uint8_t)((d[6] >> 4) & 0x03U);
    s_chassis_fb.tick_ms    = HAL_GetTick();
}

static void link_rx_yaw_fb(const uint8_t *d)
{
    s_yaw_fb.ecd       = get_u16(&d[0]);
    s_yaw_fb.speed_rpm = (float)get_i16(&d[2]);
    s_yaw_fb.angle_deg = (float)get_i16(&d[4]) * LINK_YAW_DEG_SCALE;
    s_yaw_fb.online    = d[6];
    s_yaw_fb.tick_ms   = HAL_GetTick();
}

static void link_rx_power_fb(const uint8_t *d)
{
    s_power_fb.pbat_w     = (float)get_u16(&d[0]) * LINK_POWER_SCALE;
    s_power_fb.ptotal_w   = (float)get_u16(&d[2]) * LINK_POWER_SCALE;
    s_power_fb.energy_pct = d[4];
    s_power_fb.state      = d[5];
    s_power_fb.scale_pct  = d[6];
    s_power_fb.tick_ms    = HAL_GetTick();
}

static void link_rx_trigger_fb(const uint8_t *d)
{
    s_trigger_fb.target_deg = (float)get_i16(&d[0]) * LINK_TRIGGER_SCALE;
    s_trigger_fb.angle_deg  = (float)get_i16(&d[2]) * LINK_TRIGGER_SCALE;
    s_trigger_fb.speed_rpm  = (float)get_i16(&d[4]);
    s_trigger_fb.state      = d[6];
    s_trigger_fb.tick_ms    = HAL_GetTick();
}

/**
 * @brief 非电机帧转发钩子，在 FDCAN 中断上下文执行
 */
static void link_rx_hook(uint8_t bus, uint32_t std_id, const uint8_t *data)
{
    if ((bus != CAN_LINK) || (std_id < LINK_ID_CHASSIS_CMD) || (std_id > LINK_ID_HEALTH_FB))
    {
        return;
    }

    if (crc8_calc(data, LINK_PAYLOAD_LEN) != data[LINK_CRC_INDEX])
    {
        g_link_diag.crc_err++;
        s_stat_crc_in_win++;
        return;
    }

    switch (std_id)
    {
        case LINK_ID_CHASSIS_CMD: link_rx_chassis_cmd(data); break;
        case LINK_ID_YAW_CMD:     link_rx_yaw_cmd(data);     break;
        case LINK_ID_SHOOT_CMD:   link_rx_shoot_cmd(data);   break;
        case LINK_ID_CHASSIS_FB:  link_rx_chassis_fb(data);  break;
        case LINK_ID_YAW_FB:      link_rx_yaw_fb(data);      break;
        case LINK_ID_POWER_FB:    link_rx_power_fb(data);    break;
        case LINK_ID_TRIGGER_FB:  link_rx_trigger_fb(data);  break;
        case LINK_ID_HEALTH_FB:   link_rx_health_fb(data);   break;
        default:                                             break;
    }

    /* 窗口统计：只统计门限内的入站帧 */
    s_stat_rx_actual++;

    g_link_diag.rx_frames++;
    g_link_diag.last_id   = (uint8_t)std_id;
    g_link_diag.last_rx_ms = HAL_GetTick();
    g_link_diag.online    = 1U;
}

/* --------------------------------- 发送 ---------------------------------- */

#if defined(BOARD_UPPER)

static void link_tx_chassis_cmd(void)
{
    uint8_t f[LINK_FRAME_LEN];

    put_i16(&f[0], to_i16(s_tx_vx, LINK_VX_SCALE));
    put_i16(&f[2], to_i16(s_tx_vy, LINK_VX_SCALE));
    put_i16(&f[4], to_i16(s_tx_vw, LINK_VW_SCALE));
    f[6] = (uint8_t)((s_tx_chs_mode & 0x0FU) | ((s_tx_supercap_en & 0x01U) << 4));

    link_send(LINK_ID_CHASSIS_CMD, f);
}

static void link_tx_yaw_cmd(void)
{
    uint8_t f[LINK_FRAME_LEN];

    put_i16(&f[0], to_i16(s_tx_yaw_deg, LINK_YAW_DEG_SCALE));
    put_i16(&f[2], to_i16(s_tx_yaw_dps, LINK_YAW_DPS_SCALE));
    f[4] = s_tx_yaw_mode;
    f[5] = s_tx_yaw_enable;
    f[6] = 0U;

    link_send(LINK_ID_YAW_CMD, f);
}

static void link_tx_shoot_cmd(void)
{
    uint8_t f[LINK_FRAME_LEN];

    f[0] = s_tx_trigger_cmd;
    f[1] = s_tx_shoot_flags;
    put_u16(&f[2], s_tx_budget_w);
    put_i16(&f[4], 0);
    f[6] = s_tx_cmd_seq;

    link_send(LINK_ID_SHOOT_CMD, f);
}

#else /* BOARD_LOWER */

static void link_tx_chassis_fb(void)
{
    uint8_t f[LINK_FRAME_LEN];

    put_i16(&f[0], to_i16(s_tx_fb_vx, LINK_VX_SCALE));
    put_i16(&f[2], to_i16(s_tx_fb_vy, LINK_VX_SCALE));
    put_i16(&f[4], to_i16(s_tx_fb_vw, LINK_VW_SCALE));
    f[6] = (uint8_t)((s_tx_fb_mask & 0x0FU) | ((s_tx_fb_mode & 0x03U) << 4));

    link_send(LINK_ID_CHASSIS_FB, f);
}

static void link_tx_yaw_fb(void)
{
    uint8_t f[LINK_FRAME_LEN];

    put_u16(&f[0], s_tx_ecd);
    put_i16(&f[2], to_i16(s_tx_yaw_rpm, 1.0f));
    put_i16(&f[4], to_i16(s_tx_yaw_angle, LINK_YAW_DEG_SCALE));
    f[6] = s_tx_yaw_online;

    link_send(LINK_ID_YAW_FB, f);
}

static void link_tx_power_fb(void)
{
    uint8_t f[LINK_FRAME_LEN];

    put_u16(&f[0], to_u16(s_tx_pbat, LINK_POWER_SCALE));
    put_u16(&f[2], to_u16(s_tx_ptotal, LINK_POWER_SCALE));
    f[4] = s_tx_energy;
    f[5] = s_tx_cap_state;
    f[6] = s_tx_scale;

    link_send(LINK_ID_POWER_FB, f);
}

static void link_tx_trigger_fb(void)
{
    uint8_t f[LINK_FRAME_LEN];

    put_i16(&f[0], to_i16(s_tx_trg_target, LINK_TRIGGER_SCALE));
    put_i16(&f[2], to_i16(s_tx_trg_angle, LINK_TRIGGER_SCALE));
    put_i16(&f[4], to_i16(s_tx_trg_rpm, 1.0f));
    f[6] = s_tx_trg_state;

    link_send(LINK_ID_TRIGGER_FB, f);
}

/**
 * @brief 发送健康上报
 * @note  tick 每帧自增：即便上层任务冻结、帧照旧在发，对端也能从 tick 停滞发现异常
 */
static void link_tx_health_fb(void)
{
    uint8_t f[LINK_FRAME_LEN];

    s_health_tick++;

    f[0] = (uint8_t)LINK_PROTO_VERSION;
    put_u16(&f[1], (uint16_t)(s_local_fault | s_stat_fault));
    f[3] = s_crc_err_1s;
    f[4] = s_loss_1s;
    f[5] = s_ack_seq;
    f[6] = s_health_tick;

    link_send(LINK_ID_HEALTH_FB, f);
}

#endif /* BOARD_UPPER */

/* ---------------------------------- 接口 ---------------------------------- */

void board_link_init(void)
{
    memset((void *)&g_link_diag, 0, sizeof(g_link_diag));
    memset(&s_chassis_cmd, 0, sizeof(s_chassis_cmd));
    memset(&s_yaw_cmd, 0, sizeof(s_yaw_cmd));
    memset(&s_shoot_cmd, 0, sizeof(s_shoot_cmd));
    memset(&s_chassis_fb, 0, sizeof(s_chassis_fb));
    memset(&s_yaw_fb, 0, sizeof(s_yaw_fb));
    memset(&s_power_fb, 0, sizeof(s_power_fb));
    memset(&s_trigger_fb, 0, sizeof(s_trigger_fb));
    memset(&s_health_fb, 0, sizeof(s_health_fb));

    s_local_fault       = 0U;
    s_ack_seq           = 0U;
    s_health_tick       = 0U;
    s_health_dirty      = 0U;
    s_tx_cmd_seq        = 0U;
    s_stat_fault        = 0U;
    s_crc_err_1s        = 0U;
    s_loss_1s           = 0U;
    s_stat_rx_expect    = LINK_RX_EXPECT_1S;
    s_stat_rx_actual    = 0U;
    s_stat_crc_in_win   = 0U;
    s_stat_win_start    = HAL_GetTick();

    s_tx_vx = 0.0f;
    s_tx_vy = 0.0f;
    s_tx_vw = 0.0f;
    s_tx_chs_mode = 0U;
    s_tx_supercap_en = 0U;
    s_tx_yaw_deg = 0.0f;
    s_tx_yaw_dps = 0.0f;
    s_tx_yaw_mode = 0U;
    s_tx_yaw_enable = 0U;
    s_tx_trigger_cmd = 0U;
    s_tx_shoot_flags = 0U;
    s_tx_budget_w = 0U;

    (void)dj_motor_add_rx_hook(link_rx_hook);
}

void board_link_poll(void)
{
    uint32_t now = HAL_GetTick();

    if ((g_link_diag.online != 0U) &&
        ((uint32_t)(now - g_link_diag.last_rx_ms) >= LINK_ONLINE_TMO_MS))
    {
        g_link_diag.online = 0U;
        g_link_diag.timeout_cnt++;
    }

    /* 1s 窗口统计：期望帧数由各帧周期推算，与实际收到数比较 */
    if ((uint32_t)(now - s_stat_win_start) >= LINK_STAT_WINDOW_MS)
    {
        uint32_t total = s_stat_rx_actual + s_stat_crc_in_win;
        uint32_t loss;

        s_stat_win_start = now;
        s_stat_rx_expect = LINK_RX_EXPECT_1S;

        loss = (s_stat_rx_expect > s_stat_rx_actual)
               ? (s_stat_rx_expect - s_stat_rx_actual) : 0U;

        s_crc_err_1s = (s_stat_crc_in_win > 255U) ? 255U : (uint8_t)s_stat_crc_in_win;
        s_loss_1s    = (loss > 255U) ? 255U : (uint8_t)loss;

        s_stat_fault = 0U;

        if ((total > 0U) &&
            ((100U * s_stat_crc_in_win) > (LINK_CRC_RATIO_PCT_MAX * total)))
        {
            s_stat_fault |= LINK_FAULT_RX_CRC;
        }

        if ((loss * 100U) > (LINK_RX_EXPECT_1S * LINK_LOSS_RATIO_PCT_MAX))
        {
            s_stat_fault |= LINK_FAULT_FRAME_LOSS;
        }

        /* bus-off 计数是累计量，一旦非零即持续上报 */
        if (dj_motor_get_busoff_count() > 0U)
        {
            s_stat_fault |= LINK_FAULT_CAN_BUSOFF;
        }

        g_link_diag.crc_err_1s = s_crc_err_1s;
        g_link_diag.loss_1s    = s_loss_1s;
        g_link_diag.local_fault = (uint16_t)(s_local_fault | s_stat_fault);

        s_stat_rx_actual   = 0U;
        s_stat_crc_in_win  = 0U;

        if (s_stat_fault != 0U)
        {
            s_health_dirty = 1U;    /* 故障变化立即补发一帧健康上报 */
        }
    }

#if defined(BOARD_UPPER)
    if ((uint32_t)(now - s_last_tx_chassis_cmd) >= LINK_CHASSIS_PERIOD_MS)
    {
        s_last_tx_chassis_cmd = now;
        link_tx_chassis_cmd();
    }
    if ((uint32_t)(now - s_last_tx_yaw_cmd) >= LINK_YAW_PERIOD_MS)
    {
        s_last_tx_yaw_cmd = now;
        link_tx_yaw_cmd();
    }
    if ((uint32_t)(now - s_last_tx_shoot_cmd) >= LINK_CMD_PERIOD_MS)
    {
        s_last_tx_shoot_cmd = now;
        link_tx_shoot_cmd();
    }
#else
    if ((uint32_t)(now - s_last_tx_chassis_fb) >= LINK_CHS_FB_PERIOD_MS)
    {
        s_last_tx_chassis_fb = now;
        link_tx_chassis_fb();
    }
    if ((uint32_t)(now - s_last_tx_yaw_fb) >= LINK_YAW_FB_PERIOD_MS)
    {
        s_last_tx_yaw_fb = now;
        link_tx_yaw_fb();
    }
    if ((uint32_t)(now - s_last_tx_power_fb) >= LINK_POWER_FB_PERIOD_MS)
    {
        s_last_tx_power_fb = now;
        link_tx_power_fb();
    }
    if ((uint32_t)(now - s_last_tx_trigger_fb) >= LINK_TRIGGER_FB_PERIOD_MS)
    {
        s_last_tx_trigger_fb = now;
        link_tx_trigger_fb();
    }
    /* 周期 20ms 上报；故障标志变化时不等周期，下一毫秒即发 */
    if ((s_health_dirty != 0U) ||
        ((uint32_t)(now - s_last_tx_health_fb) >= LINK_HEALTH_PERIOD_MS))
    {
        s_last_tx_health_fb = now;
        s_health_dirty      = 0U;
        link_tx_health_fb();
    }
#endif
}

uint8_t board_link_is_online(void)
{
    return g_link_diag.online;
}

/* ------------------------------- 上板侧接口 ------------------------------- */

void link_set_chassis_cmd(float vx_mm_s, float vy_mm_s, float vw_rad_s,
                          uint8_t mode, uint8_t supercap_en)
{
    s_tx_vx          = vx_mm_s;
    s_tx_vy          = vy_mm_s;
    s_tx_vw          = vw_rad_s;
    s_tx_chs_mode    = mode;
    s_tx_supercap_en = supercap_en;
}

void link_set_yaw_cmd(float target_deg, float target_dps, uint8_t mode, uint8_t enable)
{
    s_tx_yaw_deg    = target_deg;
    s_tx_yaw_dps    = target_dps;
    s_tx_yaw_mode   = mode;
    s_tx_yaw_enable = enable;
}

void link_set_shoot_cmd(uint8_t trigger_cmd, uint8_t shoot_flags, uint16_t budget_w,
                        uint8_t cmd_seq)
{
    s_tx_trigger_cmd = trigger_cmd;
    s_tx_shoot_flags = shoot_flags;
    s_tx_budget_w    = budget_w;
    s_tx_cmd_seq     = cmd_seq;
}

uint8_t link_get_chassis_fb(link_chassis_fb_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_chassis_fb;
    out->valid = ((s_chassis_fb.tick_ms != 0U) &&
                  ((uint32_t)(now - s_chassis_fb.tick_ms) < LINK_TMO_CHS_FB)) ? 1U : 0U;

    return out->valid;
}

uint8_t link_get_yaw_fb(link_yaw_fb_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_yaw_fb;
    out->valid = ((s_yaw_fb.tick_ms != 0U) &&
                  ((uint32_t)(now - s_yaw_fb.tick_ms) < LINK_TMO_YAW_FB)) ? 1U : 0U;

    return out->valid;
}

uint8_t link_get_power_fb(link_power_fb_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_power_fb;
    out->valid = ((s_power_fb.tick_ms != 0U) &&
                  ((uint32_t)(now - s_power_fb.tick_ms) < LINK_TMO_POWER_FB)) ? 1U : 0U;

    return out->valid;
}

uint8_t link_get_trigger_fb(link_trigger_fb_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_trigger_fb;
    out->valid = ((s_trigger_fb.tick_ms != 0U) &&
                  ((uint32_t)(now - s_trigger_fb.tick_ms) < LINK_TMO_TRIGGER_FB)) ? 1U : 0U;

    return out->valid;
}

/* ------------------------------- 下板侧接口 ------------------------------- */

uint8_t link_get_chassis_cmd(link_chassis_cmd_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_chassis_cmd;
    out->valid = ((s_chassis_cmd.tick_ms != 0U) &&
                  ((uint32_t)(now - s_chassis_cmd.tick_ms) < LINK_TMO_CHASSIS_CMD)) ? 1U : 0U;

    return out->valid;
}

uint8_t link_get_yaw_cmd(link_yaw_cmd_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_yaw_cmd;
    out->valid = ((s_yaw_cmd.tick_ms != 0U) &&
                  ((uint32_t)(now - s_yaw_cmd.tick_ms) < LINK_TMO_YAW_CMD)) ? 1U : 0U;

    return out->valid;
}

uint8_t link_get_shoot_cmd(link_shoot_cmd_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_shoot_cmd;
    out->valid = ((s_shoot_cmd.tick_ms != 0U) &&
                  ((uint32_t)(now - s_shoot_cmd.tick_ms) < LINK_TMO_CMD)) ? 1U : 0U;

    return out->valid;
}

void link_set_chassis_fb(float vx_mm_s, float vy_mm_s, float vw_rad_s,
                         uint8_t online_mask, uint8_t mode)
{
    s_tx_fb_vx   = vx_mm_s;
    s_tx_fb_vy   = vy_mm_s;
    s_tx_fb_vw   = vw_rad_s;
    s_tx_fb_mask = online_mask;
    s_tx_fb_mode = mode;
}

void link_set_yaw_fb(uint16_t ecd, float speed_rpm, float angle_deg, uint8_t online)
{
    s_tx_ecd        = ecd;
    s_tx_yaw_rpm    = speed_rpm;
    s_tx_yaw_angle  = angle_deg;
    s_tx_yaw_online = online;
}

void link_set_power_fb(float pbat_w, float ptotal_w, uint8_t energy_pct,
                       uint8_t state, uint8_t scale_pct)
{
    s_tx_pbat      = pbat_w;
    s_tx_ptotal    = ptotal_w;
    s_tx_energy    = energy_pct;
    s_tx_cap_state = state;
    s_tx_scale     = scale_pct;
}

void link_set_trigger_fb(float target_deg, float angle_deg, float speed_rpm, uint8_t state)
{
    s_tx_trg_target = target_deg;
    s_tx_trg_angle  = angle_deg;
    s_tx_trg_rpm    = speed_rpm;
    s_tx_trg_state  = state;
}

void link_fault_set(uint16_t bits)
{
    uint16_t before = s_local_fault;

    s_local_fault |= bits;

    if (s_local_fault != before)
    {
        s_health_dirty = 1U;    /* 故障出现：立即补发，不等 20ms 周期 */
    }
}

void link_fault_clear(uint16_t bits)
{
    uint16_t before = s_local_fault;

    s_local_fault &= (uint16_t)~bits;

    if (s_local_fault != before)
    {
        s_health_dirty = 1U;
    }
}

void link_set_ack_seq(uint8_t ack_seq)
{
    s_ack_seq = ack_seq;
}

/* ------------------------------- 健康上报接口 ------------------------------ */

uint8_t link_get_health_fb(link_health_fb_t *out)
{
    uint32_t now = HAL_GetTick();

    if (out == NULL)
    {
        return 0U;
    }

    *out = s_health_fb;
    out->valid = ((s_health_fb.tick_ms != 0U) &&
                  ((uint32_t)(now - s_health_fb.tick_ms) < LINK_TMO_HEALTH)) ? 1U : 0U;

    return out->valid;
}

void link_get_stats(uint8_t *crc_err_1s, uint8_t *loss_1s)
{
    if (crc_err_1s != NULL)
    {
        *crc_err_1s = s_crc_err_1s;
    }

    if (loss_1s != NULL)
    {
        *loss_1s = s_loss_1s;
    }
}
