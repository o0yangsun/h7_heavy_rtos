/**
  ******************************************************************************
  * @file    board_link_task.c
  * @brief   板间链路线程实现，详见 board_link_task.h
  ******************************************************************************
  */

#include "board_link_task.h"
#include "board_link.h"
#include "board_can.h"
#include "board_proto.h"
#include "trans_msg.h"
#include "board_role.h"

#include "task_common.h"
#include "log_uart.h"
#include "robot_config.h"
#include "robot.h"
#include "cmd_task.h"
#include "shoot_task.h"
#include "trigger_drive.h"
#include "ins_task.h"
#include "gimbal_task.h"
#include "chassis_task.h"
#include "power_task.h"
#include "supercap_task.h"
#include "referee_task.h"
#include "referee_system.h"
#include "motor_task.h"
#include "dj_motor.h"
#include "yaw_drive.h"
#include "cmsis_os.h"
#include "main.h"

#include <string.h>

static volatile uint8_t s_fire_can_fire      = 0U;
static volatile uint8_t s_fire_reject_reason = (uint8_t)TRANS_SHOOT_REJECT_UNKNOWN;

void board_link_get_fire_status(uint8_t *can_fire, uint8_t *reject_reason)
{
    if (can_fire != NULL)
    {
        *can_fire = s_fire_can_fire;
    }
    if (reject_reason != NULL)
    {
        *reject_reason = s_fire_reject_reason;
    }
}

#if ENABLE_BOARD_LINK

#define BD_RAD_TO_CDEG             57.2957795f
#define BD_VERSION_FW              1U

static task_stat_t s_stat;
static uint32_t    s_boot_ms;

/* ------------------------------- 数值限幅 -------------------------------- */

static int16_t clamp_i16(float v, float limit)
{
    if (v > limit)
    {
        v = limit;
    }
    else if (v < -limit)
    {
        v = -limit;
    }

    return (int16_t)v;
}

static int16_t rad_to_cdeg(float rad)
{
    return clamp_i16(rad * BD_RAD_TO_CDEG * 100.0f, 32767.0f);
}

/* ------------------------------ 上板数据源 ------------------------------- */

#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)

/* ----------------------------- 开火决策状态机 ----------------------------- */

/* 触发方式沿用原 shoot_task 的行为：ch4 上推单发（边沿触发，回落到
 * TRIGGER_CH_REARM 以下才重新武装），下推持续反转，中间保持位置。
 * 手动 ch4 优先；无手动输入时消费视觉开火请求，按拨盘到位与时间缓冲节拍发单发。
 * 决策结果经 0x300 的 trigger_mode / shot_seq 下发，拨弹位置环在下板闭合。 */
static volatile uint8_t s_trig_mode    = BD_TRIGGER_STOP;
static volatile uint8_t s_shot_seq     = 0U;
static uint8_t          s_ch4_armed    = 1U;
static uint32_t         s_last_shot_ms = 0U;

typedef enum
{
    VISION_FIRE_IDLE = 0,
    VISION_FIRE_WAIT_READY,
    VISION_FIRE_LOCKED
} vision_fire_state_e;

static volatile uint8_t s_vision_fire_state = (uint8_t)VISION_FIRE_IDLE;
static uint32_t s_vision_fire_t0 = 0U;
static uint8_t  s_vision_seen_not_ready = 0U;
static uint32_t s_trig_rdy_since = 0U;
static uint8_t  s_trig_rdy_prev = 0U;
static uint8_t  s_trig_rdy_stable = 0U;
static uint32_t s_fric_rdy_since = 0U;
static uint8_t  s_fric_rdy_prev = 0U;
static uint8_t  s_fric_rdy_stable = 0U;
static uint8_t  s_fire_trigger_en = 0U;

static void fire_track(uint32_t now, uint8_t have_st, const bd_status_t *st)
{
    uint8_t rdy = ((have_st != 0U) && (st->trig_fault == 0U) && (st->trig_ready != 0U))
                  ? 1U : 0U;
    uint8_t fr  = (shoot_get_friction_state() == SHOOT_FRIC_READY) ? 1U : 0U;

    if (rdy != 0U)
    {
        if (s_trig_rdy_prev == 0U)
        {
            s_trig_rdy_since = now;
        }
        if ((uint32_t)(now - s_trig_rdy_since) >= VISION_FIRE_READY_STABLE_MS)
        {
            s_trig_rdy_stable = 1U;
        }
    }
    else
    {
        s_trig_rdy_since  = now;
        s_trig_rdy_stable = 0U;
    }
    s_trig_rdy_prev = rdy;

    if (fr != 0U)
    {
        if (s_fric_rdy_prev == 0U)
        {
            s_fric_rdy_since = now;
        }
        if ((uint32_t)(now - s_fric_rdy_since) >= VISION_FIRE_FRICTION_STABLE_MS)
        {
            s_fric_rdy_stable = 1U;
        }
    }
    else
    {
        s_fric_rdy_since  = now;
        s_fric_rdy_stable = 0U;
    }
    s_fric_rdy_prev = fr;
}

/**
 * @brief 发射硬件与授权门控，不含视觉请求与自瞄状态
 * @param reject 输出拒绝原因，无拒绝为 NONE
 * @return 1 = 允许击发
 */
static uint8_t fire_base_allowed(uint8_t have_st, const bd_status_t *st, uint8_t *reject)
{
    bd_referee_t rf;

    *reject = (uint8_t)TRANS_SHOOT_REJECT_NONE;

    if (cmd_rc_online() == 0U)
    {
        *reject = (uint8_t)TRANS_SHOOT_REJECT_RC_OFFLINE;
        return 0U;
    }

    /* 上板：摩擦轮堵转或超温。忽略新驱动层在摩擦轮未接入时置的 DRIVE 位 */
    if ((shoot_get_fault() & (uint8_t)~SHOOT_FAULT_DRIVE) != 0U)
    {
        *reject = (uint8_t)TRANS_SHOOT_REJECT_SYSTEM_FAULT;
        return 0U;
    }

    if (have_st == 0U)
    {
        *reject = (uint8_t)TRANS_SHOOT_REJECT_SYSTEM_FAULT;
        return 0U;
    }

    if (st->trig_fault != 0U)
    {
        *reject = (uint8_t)TRANS_SHOOT_REJECT_TRIGGER_FAULT;
        return 0U;
    }

    /* 裁判：热量打满或没弹时禁止继续击发，离线不做约束 */
    if ((bd_link_get_referee(&rf) != 0U) && (rf.online != 0U))
    {
        if ((rf.heat_limit != 0U) && (rf.barrel_heat >= rf.heat_limit))
        {
            *reject = (uint8_t)TRANS_SHOOT_REJECT_HEAT_LIMIT;
            return 0U;
        }

        if (rf.bullets == 0U)
        {
            *reject = (uint8_t)TRANS_SHOOT_REJECT_NO_AMMO;
            return 0U;
        }
    }

    return 1U;
}

/**
 * @brief 生成拨弹模式、发数序号与 0x24 发射许可
 * @note  手动 ch4 优先；视觉请求按 WAIT_TRIGGER 状态机节拍发单发。
 *        shot_seq 单调递增，下板按增量补执行，丢一帧不会漏发。
 */
static void trig_decide(void)
{
    bd_status_t st;
    uint32_t now = HAL_GetTick();
    uint8_t have_st;
    uint8_t hw_ok;
    uint8_t friction_ok;
    uint8_t fire_ok;
    uint8_t vision_req;
    uint8_t manual_active;
    uint8_t reject = (uint8_t)TRANS_SHOOT_REJECT_NONE;
    int16_t ch4;

    have_st = (bd_link_get_status(&st) != 0U) ? 1U : 0U;
    if (have_st == 0U)
    {
        memset(&st, 0, sizeof(st));
    }

    fire_track(now, have_st, &st);

    hw_ok = fire_base_allowed(have_st, &st, &reject);

    friction_ok = 1U;
#if FIRE_REQUIRE_FRICTION
    if (s_fric_rdy_stable == 0U)
    {
        friction_ok = 0U;
    }
#endif
    fire_ok = ((hw_ok != 0U) && (friction_ok != 0U)) ? 1U : 0U;
    if ((hw_ok != 0U) && (friction_ok == 0U))
    {
        reject = (uint8_t)TRANS_SHOOT_REJECT_FRICTION_NOT_READY;
    }

    ch4 = cmd_get_ch4();
    manual_active = ((ch4 > TRIGGER_CH_REARM) || (ch4 < TRIGGER_CH_REVERSE)) ? 1U : 0U;
    vision_req = gimbal_vision_fire_request();

    if (manual_active != 0U)
    {
        if (s_vision_fire_state == (uint8_t)VISION_FIRE_WAIT_READY)
        {
            s_vision_fire_state = (uint8_t)VISION_FIRE_IDLE;
        }

        if (hw_ok == 0U)
        {
            s_trig_mode = BD_TRIGGER_STOP;
            s_ch4_armed = 1U;
        }
        else
        {
            if (ch4 > TRIGGER_CH_SINGLE)
            {
                if ((s_ch4_armed != 0U)
                    && ((uint32_t)(now - s_last_shot_ms) >= TRIGGER_MIN_INTERVAL_MS))
                {
                    s_shot_seq++;
                    s_last_shot_ms = now;
                    s_trig_mode    = BD_TRIGGER_SINGLE;
                }

                s_ch4_armed = 0U;
            }
            else if (ch4 < TRIGGER_CH_REARM)
            {
                s_ch4_armed = 1U;
            }

            if (ch4 < TRIGGER_CH_REVERSE)
            {
                s_trig_mode = BD_TRIGGER_REVERSE;
            }
            else if (s_trig_mode == BD_TRIGGER_REVERSE)
            {
                s_trig_mode = BD_TRIGGER_STOP;
            }
        }
    }
    else
    {
        if (ch4 < TRIGGER_CH_REARM)
        {
            s_ch4_armed = 1U;
        }
        if (s_trig_mode == BD_TRIGGER_REVERSE)
        {
            s_trig_mode = BD_TRIGGER_STOP;
        }

        if (fire_ok == 0U)
        {
            if ((s_vision_fire_state == (uint8_t)VISION_FIRE_LOCKED)
                && (vision_req == 0U))
            {
                s_vision_fire_state = (uint8_t)VISION_FIRE_IDLE;
            }
            if (s_vision_fire_state == (uint8_t)VISION_FIRE_WAIT_READY)
            {
                if ((have_st != 0U) && (st.trig_fault != 0U))
                {
                    s_vision_fire_state = (uint8_t)VISION_FIRE_LOCKED;
                }
                else
                {
                    s_vision_fire_state = (uint8_t)VISION_FIRE_IDLE;
                }
            }
            s_trig_mode = BD_TRIGGER_STOP;
        }
        else
        {
            if ((s_vision_fire_state == (uint8_t)VISION_FIRE_LOCKED)
                && ((vision_req == 0U) || (s_trig_rdy_stable != 0U)))
            {
                /* 视觉请求释放或拨盘恢复稳定后解除锁定 */
                s_vision_fire_state = (uint8_t)VISION_FIRE_IDLE;
            }

            if (s_vision_fire_state == (uint8_t)VISION_FIRE_WAIT_READY)
            {
                if ((have_st != 0U) && (st.trig_ready == 0U))
                {
                    s_vision_seen_not_ready = 1U;
                }
                if ((s_vision_seen_not_ready != 0U) && (s_trig_rdy_stable != 0U)
                    && ((uint32_t)(now - s_last_shot_ms) >= VISION_FIRE_HOLD_MS))
                {
                    s_vision_fire_state = (uint8_t)VISION_FIRE_IDLE;
                }
                else if ((uint32_t)(now - s_vision_fire_t0) >= VISION_FIRE_READY_TIMEOUT_MS)
                {
                    s_vision_fire_state = (uint8_t)VISION_FIRE_LOCKED;
                    s_trig_mode = BD_TRIGGER_STOP;
                }
            }
            else if (s_vision_fire_state == (uint8_t)VISION_FIRE_IDLE)
            {
                if ((vision_req != 0U) && (s_trig_rdy_stable != 0U)
                    && ((uint32_t)(now - s_last_shot_ms) >= VISION_FIRE_HOLD_MS))
                {
                    s_shot_seq++;
                    s_last_shot_ms = now;
                    s_trig_mode = BD_TRIGGER_SINGLE;
                    s_vision_fire_state = (uint8_t)VISION_FIRE_WAIT_READY;
                    s_vision_fire_t0 = now;
                    s_vision_seen_not_ready = 0U;
                }
                else if ((vision_req == 0U) && (s_trig_mode == BD_TRIGGER_SINGLE))
                {
                    s_trig_mode = BD_TRIGGER_STOP;
                }
            }
        }
    }

    if ((hw_ok != 0U) && (friction_ok != 0U)
        && (gimbal_get_auto_aim_armed() != 0U)
        && (manual_active == 0U)
        && (s_vision_fire_state == (uint8_t)VISION_FIRE_IDLE)
        && (s_trig_rdy_stable != 0U)
        && ((uint32_t)(now - s_last_shot_ms) >= VISION_FIRE_HOLD_MS))
    {
        s_fire_can_fire     = 1U;
        s_fire_reject_reason = (uint8_t)TRANS_SHOOT_REJECT_NONE;
    }
    else
    {
        s_fire_can_fire = 0U;
        if ((hw_ok != 0U) && (friction_ok != 0U)
            && (reject == (uint8_t)TRANS_SHOOT_REJECT_NONE))
        {
            if (gimbal_get_auto_aim_armed() == 0U)
            {
                reject = (uint8_t)TRANS_SHOOT_REJECT_VISION_NOT_ACTIVE;
            }
            else if ((manual_active != 0U)
                     || (s_vision_fire_state != (uint8_t)VISION_FIRE_IDLE)
                     || (s_trig_rdy_stable == 0U)
                     || ((uint32_t)(now - s_last_shot_ms) < VISION_FIRE_HOLD_MS))
            {
                reject = (uint8_t)TRANS_SHOOT_REJECT_TRIGGER_NOT_READY;
            }
        }
        s_fire_reject_reason = reject;
    }
    s_fire_trigger_en = hw_ok;
}

static void build_cmd(bd_cmd_t *m)
{
    cmd_chassis_t c;

    memset(m, 0, sizeof(*m));
    cmd_get_chassis(&c);

    if (c.online == 0U)
    {
        m->chassis_mode = BD_CHASSIS_STOP;
    }
    else if (c.mode == CMD_MODE_RELAX)
    {
        m->chassis_mode = BD_CHASSIS_RELAX;
    }
    else
    {
        m->chassis_mode = BD_CHASSIS_NORMAL;
    }

    if (c.mode == CMD_MODE_SPIN)
    {
        m->flags |= BD_CMD_F_SPIN;
    }
    if (c.mode == CMD_MODE_RELAX)
    {
        m->flags |= BD_CMD_F_RELAX;
    }
    if (cmd_get_friction_request() != 0U)
    {
        m->flags |= BD_CMD_F_FRICTION_REQ;
    }
    if (cmd_get_supercap_request() != 0U)
    {
        m->flags |= BD_CMD_F_SUPERCAP_REQ;
    }

    m->vx_mmps = clamp_i16(c.vx, 32767.0f);
    m->vy_mmps = clamp_i16(c.vy, 32767.0f);
    m->vw_mrps = clamp_i16(c.vw * 1000.0f, 32767.0f);

    /* yaw 角度外环输出 °/s 目标角速度，下板据此闭合速度内环。
     * IMU 未就绪或未出力时清使能位，下板速度环随之停转。 */
    {
        float yaw_dps = 0.0f;

        if (gimbal_get_yaw_ref(&yaw_dps) != 0U)
        {
            m->yaw_ref = clamp_i16(yaw_dps * 10.0f, 32767.0f);
            m->flags  |= BD_CMD_F_YAW_EN;
        }
        else
        {
            m->yaw_ref = 0;
            m->flags  &= (uint8_t)~BD_CMD_F_YAW_EN;
        }
    }

    /* 对接层：丝杆点动量与层标志随帧下发。层内底盘已由 cmd_rc_apply 限速 */
    m->rod_cmd   = clamp_i16((float)cmd_get_rod_cmd(), 32767.0f);
    m->aux_layer = c.aux_layer;

    /* 上板 IMU 实测角速度回传给下板速度内环，替代 GM6020 整数 rpm 反馈 */
    {
        float yaw_speed_dps = 0.0f;

        if (gimbal_get_yaw_speed(&yaw_speed_dps) != 0U)
        {
            m->yaw_speed_d10 = clamp_i16(yaw_speed_dps * 10.0f, 32767.0f);
        }
        else
        {
            m->yaw_speed_d10 = 0;
        }
    }

    /* 开火不看 sw2 档位：整车失能（sw2 上档）时仍可拨弹。
     * 门控见 fire_base_allowed() 与 trig_decide() 的视觉状态机。 */
    {
        trig_decide();

        m->trigger_mode = s_trig_mode;
        m->shot_seq     = s_shot_seq;

        if (s_fire_trigger_en != 0U)
        {
            m->flags |= BD_CMD_F_TRIGGER_EN;
        }
    }
}

static void build_gim_att(bd_gim_att_t *m)
{
    ins_attitude_t att;

    memset(m, 0, sizeof(*m));
    ins_get_attitude(&att);

    if (att.valid != 0U)
    {
        m->flags |= BD_GIM_F_IMU_OK;
    }

    m->pitch_cdeg = rad_to_cdeg(att.pitch);
    m->roll_cdeg  = rad_to_cdeg(att.roll);
    m->yaw_cdeg   = rad_to_cdeg(att.yaw);

    if (g_cmd_diag.rc_frames != 0U)
    {
        m->flags |= BD_GIM_F_RC_OK;
    }
}

#endif /* BOARD_ROLE_GIMBAL */

/* ------------------------------ 下板数据源 ------------------------------- */

#if (BOARD_ROLE == BOARD_ROLE_CHASSIS)

static void build_status(bd_status_t *m)
{
    chassis_fdb_t  f;
    ins_attitude_t att;

    memset(m, 0, sizeof(*m));
    chassis_get_fdb(&f);

    m->vx_mmps = clamp_i16(f.vx_act, 32767.0f);
    m->vy_mmps = clamp_i16(f.vy_act, 32767.0f);
    m->vw_mrps = clamp_i16(f.vw_act * 1000.0f, 32767.0f);

    m->yaw_ecd     = yaw_drive_get_ecd();
    m->yaw_rpm     = yaw_drive_get_rpm();
    m->yaw_current = yaw_drive_get_current();

    /* 底盘角速度供上板做 yaw 前馈 */
    ins_get_attitude(&att);
    m->gyro_z_dps10 = clamp_i16(att.gyro[2] * BD_RAD_TO_CDEG * 10.0f, 32767.0f);

    if (f.mode == CHASSIS_MODE_NORMAL)
    {
        m->flags |= BD_ST_F_CMD_APPLIED;
    }
    if (g_power_diag.cap_online != 0U)
    {
        m->flags |= BD_ST_F_CAP_ONLINE;
    }

    /* 拨盘状态回传上板：故障位与温度用于开火许可，到位位供上位机显示 */
    m->trig_fault = trigger_drive_get_fault();
    m->trig_temp  = trigger_drive_get_temp();
    m->trig_ready = trigger_drive_get_ready();

    m->flags |= (uint8_t)(((uint8_t)f.mode & 0x03U) << BD_ST_F_MODE_SHIFT);
}

static void build_power(bd_power_t *m)
{
    memset(m, 0, sizeof(*m));

    m->bat_power_dw   = clamp_i16(g_power_diag.bat_power_w * 10.0f, 32767.0f);
    m->total_power_dw = clamp_i16(g_power_diag.total_power_w * 10.0f, 32767.0f);
    m->cap_energy     = (uint8_t)g_power_diag.cap_energy;
    m->scale          = (uint8_t)(g_power_diag.scale * 255.0f);

    if (g_power_diag.cap_online != 0U)
    {
        m->flags |= BD_PWR_F_CAP_ONLINE;
    }
    if (g_supercap_fdb.normal_running != 0U)
    {
        m->flags |= BD_PWR_F_CAP_NORMAL;
    }
    if (g_supercap_fdb.supply_ready != 0U)
    {
        m->flags |= BD_PWR_F_SUPPLY_OK;
    }

    m->flags |= (uint8_t)(((uint8_t)g_power_diag.src & 0x07U) << BD_PWR_F_SRC_SHIFT);
}

static void build_referee(bd_referee_t *m)
{
    referee_fdb_t f;

    memset(m, 0, sizeof(*m));
    referee_get_fdb(&f);

    m->heat_limit        = f.robot_status.shooter_heat_limit;
    m->barrel_heat       = f.power_heat.shooter_42mm_heat;
    m->cooling           = (uint8_t)((f.robot_status.shooter_cooling_value > 255U)
                                     ? 255U : f.robot_status.shooter_cooling_value);
    m->bullets           = (uint8_t)((f.projectile.projectile_42mm > 255U)
                                     ? 255U : f.projectile.projectile_42mm);
    m->hp                = f.robot_status.current_hp;
    m->power_limit       = f.robot_status.chassis_power_limit;
    m->buffer_energy     = f.power_heat.buffer_energy;
    m->game_progress     = f.game_status.game_progress;
    m->robot_id          = f.robot_status.robot_id;
    /* 裁判协议里 id 1~16 为红方、101~116 为蓝方，无独立颜色字段 */
    m->color             = (f.robot_status.robot_id >= 100U) ? 1U : 0U;
    m->level             = f.robot_status.robot_level;
    m->stage_remain_time = f.game_status.stage_remain_time;
    m->chassis_power_dw  = 0;       /* 0x0202 的功率字段在现协议中为保留，暂不上报 */
    m->online            = f.online;
}

static void build_fault(bd_fault_t *m)
{
    chassis_fdb_t f;

    memset(m, 0, sizeof(*m));
    chassis_get_fdb(&f);

    m->wheel_online = (uint8_t)(f.online_mask & 0x0FU);
    m->err_code     = (uint16_t)g_motor_diag.dead_mask;
    m->uptime_s     = (uint16_t)((HAL_GetTick() - s_boot_ms) / 1000U);

    if (referee_is_online() != 0U)
    {
        m->flags |= BD_FLT_F_REFEREE_ONLINE;
    }
    if (g_power_diag.cap_online != 0U)
    {
        m->flags |= BD_FLT_F_CAP_ONLINE;
    }
    if (yaw_drive_is_enabled() != 0U)
    {
        m->flags |= BD_FLT_F_YAW_ONLINE;
    }
}

static void build_chs_att(bd_chs_att_t *m)
{
    ins_attitude_t att;

    memset(m, 0, sizeof(*m));
    ins_get_attitude(&att);

    m->roll_cdeg      = rad_to_cdeg(att.roll);
    m->pitch_cdeg     = rad_to_cdeg(att.pitch);
    m->yaw_rate_dps10 = clamp_i16(att.gyro[2] * BD_RAD_TO_CDEG * 10.0f, 32767.0f);

    if (att.valid != 0U)
    {
        m->flags |= BD_ATT_F_IMU_OK;
    }
}

#endif /* BOARD_ROLE_CHASSIS */

/* -------------------------------- 握手 ---------------------------------- */

static void build_hello(bd_hello_t *m)
{
    memset(m, 0, sizeof(*m));

    m->version    = BD_PROTO_VERSION;
#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
    m->role       = BD_ROLE_CODE_GIMBAL;
#else
    m->role       = BD_ROLE_CODE_CHASSIS;
#endif
    m->fw_version = BD_VERSION_FW;
    m->uptime_s   = (uint16_t)((HAL_GetTick() - s_boot_ms) / 1000U);
    m->flags      = (bd_link_peer_ok() != 0U) ? 0x01U : 0x00U;
}

/* -------------------------------- 诊断 ---------------------------------- */

static void print_diag(void)
{
    /* rx=合法帧/总线总帧，bad=未知ID/长度错，dir=方向不符 */
    log_printf("[LNK] on=%u peer=%u v%02X r%u rx=%lu/%lu bad=%lu/%lu dir=%lu gap=%lu "
               "tx=%lu fail=%lu bo=%lu tec=%lu rec=%lu",
               (unsigned)bd_link_online(),
               (unsigned)bd_link_peer_ok(),
               (unsigned)g_bd_link_diag.peer_version,
               (unsigned)g_bd_link_diag.peer_role,
               (unsigned long)g_bd_link_diag.rx_frames,
               (unsigned long)g_bd_can_diag.rx_all,
               (unsigned long)g_bd_link_diag.rx_bad_id,
               (unsigned long)g_bd_link_diag.rx_bad_len,
               (unsigned long)g_bd_link_diag.rx_wrong_dir,
               (unsigned long)g_bd_link_diag.rx_alive_gap,
               (unsigned long)g_bd_link_diag.tx_frames,
               (unsigned long)g_bd_link_diag.tx_fail,
               (unsigned long)g_bd_can_diag.busoff,
               (unsigned long)g_bd_can_diag.tec,
               (unsigned long)g_bd_can_diag.rec);

#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
    {
        bd_status_t  st;
        bd_referee_t rf;

        if (bd_link_get_status(&st) == 0U)
        {
            st.trig_fault = 0xFFU;      /* 0xFF = 上行状态取不到 */
            st.trig_temp  = 0;
            st.trig_ready = 0U;
        }

        if (bd_link_get_referee(&rf) == 0U)
        {
            rf.online = 0U;
        }

        log_printf(" tflt=%u ttmp=%d tready=%u heat=%u/%u ammo=%u fire=%u\r\n",
                   (unsigned)st.trig_fault,
                   (int)st.trig_temp,
                   (unsigned)st.trig_ready,
                   (unsigned)rf.barrel_heat,
                   (unsigned)rf.heat_limit,
                   (unsigned)rf.bullets,
                   (unsigned)s_fire_can_fire);
    }
#else
    log_printf("\r\n");
#endif
}

/* ------------------------------ 线程入口 -------------------------------- */

void StartBoardLinkTask(void const *argument)
{
    uint32_t last_cmd    = 0U;
    uint32_t last_status = 0U;
    uint32_t last_gim    = 0U;
    uint32_t last_chs    = 0U;
    uint32_t last_power  = 0U;
    uint32_t last_ref    = 0U;
    uint32_t last_fault  = 0U;
    uint32_t last_hello  = 0U;
    uint32_t last_print  = 0U;

    (void)argument;

    s_boot_ms = HAL_GetTick();

    bd_link_init();
    bd_can_init();

    task_stat_init(&s_stat, BD_TASK_PERIOD_MS);

    if (bd_can_is_ready() == 0U)
    {
        log_printf("[LNK] CAN%u init FAILED\r\n", (unsigned)BOARD_LINK_BUS);
    }

#if ENABLE_BOARD_LINK_LOOPBACK
    bd_can_set_loopback(1U);
    log_printf("[LNK] loopback ON, single-board self test\r\n");
#endif

    log_printf("[LNK] role=%d ver=0x%02X can%u fd 1M/5M\r\n",
               (int)BOARD_ROLE, (unsigned)BD_PROTO_VERSION, (unsigned)BOARD_LINK_BUS);

    for (;;)
    {
        uint32_t now = HAL_GetTick();

        task_stat_begin(&s_stat, now);

        bd_can_poll(now);
        bd_link_update(now);

#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
        if ((now - last_cmd) >= BD_PERIOD_CMD_MS)
        {
            bd_cmd_t m;

            last_cmd = now;
            build_cmd(&m);
            (void)bd_link_tx(BD_ID_CMD, &m);
        }

        if ((now - last_gim) >= BD_PERIOD_GIM_ATT_MS)
        {
            bd_gim_att_t m;

            last_gim = now;
            build_gim_att(&m);
            (void)bd_link_tx(BD_ID_GIM_ATT, &m);
        }
#else
        if ((now - last_status) >= BD_PERIOD_STATUS_MS)
        {
            bd_status_t m;

            last_status = now;
            build_status(&m);
            (void)bd_link_tx(BD_ID_STATUS, &m);
        }

        if ((now - last_chs) >= BD_PERIOD_CHS_ATT_MS)
        {
            bd_chs_att_t m;

            last_chs = now;
            build_chs_att(&m);
            (void)bd_link_tx(BD_ID_CHS_ATT, &m);
        }

        if ((now - last_power) >= BD_PERIOD_POWER_MS)
        {
            bd_power_t m;

            last_power = now;
            build_power(&m);
            (void)bd_link_tx(BD_ID_POWER, &m);
        }

        if ((now - last_ref) >= BD_PERIOD_REFEREE_MS)
        {
            bd_referee_t m;

            last_ref = now;
            build_referee(&m);
            (void)bd_link_tx(BD_ID_REFEREE, &m);
        }

        if ((now - last_fault) >= BD_PERIOD_FAULT_MS)
        {
            bd_fault_t m;

            last_fault = now;
            build_fault(&m);
            (void)bd_link_tx(BD_ID_FAULT, &m);
        }
#endif

        if ((now - last_hello) >= BD_PERIOD_HELLO_MS)
        {
            bd_hello_t m;

            last_hello = now;
            build_hello(&m);
            (void)bd_link_tx(BD_ID_HELLO, &m);
        }

#if ENABLE_DIAG_BOARD_LINK
        if ((now - last_print) >= BD_DIAG_PERIOD_MS)
        {
            last_print = now;
            print_diag();
        }
#endif

        task_stat_end(&s_stat, HAL_GetTick());
        osDelay(1);
    }
}

#else /* ENABLE_BOARD_LINK */

void StartBoardLinkTask(void const *argument)
{
    (void)argument;

    for (;;)
    {
        osDelay(1000);
    }
}

#endif /* ENABLE_BOARD_LINK */
