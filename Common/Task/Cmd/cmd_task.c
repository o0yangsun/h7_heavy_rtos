/**
  ******************************************************************************
  * @file    cmd_task.c
  * @brief   遥控线程：DBUS 帧转整车指令，1 ms 周期
  *
  *   流程：解包遥控 -> 按 sw1/sw2 判定模式（失能/行驶/自瞄）-> 输出底盘速度与各机构请求。
  *   注意：超过 CMD_RC_TIMEOUT_MS 未收到有效帧时按失能处理。
  ******************************************************************************
  */

#include "cmd_task.h"
#include "task_common.h"
#include "log_uart.h"
#include "robot.h"
#include "robot_config.h"
#include "board_role.h"
#include "board_link.h"
#include "rc_dbus.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "main.h"
#include "buzzer.h"

#include <math.h>
#include <string.h>

/* ------------------------------- 全局变量 -------------------------------- */

volatile cmd_chassis_t g_cmd_chassis;
volatile cmd_diag_t    g_cmd_diag;

static task_stat_t    s_stat;
static rc_dbus_obj_t  s_rc;             /* 最新一帧遥控输入（已居中） */
static volatile uint32_t s_rc_tick;        /* 最近一帧时基 */
static uint32_t       s_last_heartbeat; /* 已处理的遥控帧计数 */
static volatile uint8_t s_rc_online = 0U;   /* 1 = 遥控帧未超时 */
static cmd_mode_e     s_mode = CMD_MODE_RELAX;

#if ENABLE_AUX_LAYER
static volatile uint8_t s_aux_layer = 0U;      /* 1 = 对接层：丝杆 + yaw 手动 */
static uint8_t s_dock_prev = 0U;               /* 上周期是否为精细对接 */
static volatile uint8_t s_yaw_locked = 0U;     /* 1 = 精细对接 yaw 锁定 */
static volatile uint8_t s_yaw_lock_event = 0U; /* 1 = 锁定事件待云台消费 */
static uint8_t  s_lock_gesture_hold = 0U;      /* 1 = 内八手势保持，抑制对接输出 */
static uint8_t  s_lock_gesture_armed = 1U;
static uint32_t s_lock_gesture_ms = 0U;
static int8_t   s_yaw_manual_dir = 0;          /* yaw 摇杆方向：-1/0/+1 */
static uint32_t s_yaw_manual_ms = 0U;          /* yaw 摇杆连续有效时间 */
static uint8_t  s_yaw_manual_confirmed = 0U;   /* 1 = yaw 摇杆确认完成 */
#endif

/* 斜坡当前值 */
static float s_vx, s_vy, s_vw;

static uint16_t s_key = 0U;         /* PC 键鼠数据 */
static int16_t  s_mx, s_my, s_mz;

/* ------------------------------- 内部函数 -------------------------------- */

#if ENABLE_RC_RAMP
static float ramp_to(float cur, float target, float step)
{
    float d = target - cur;

    if (d > step)  { return cur + step; }
    if (d < -step) { return cur - step; }
    return target;
}
#endif

/**
 * @brief 按配置下标取遥控通道
 */
static int16_t cmd_rc_get_ch(uint8_t ch)
{
    switch (ch)
    {
        case 0U: return s_rc.ch1;
        case 1U: return s_rc.ch2;
        case 2U: return s_rc.ch3;
        case 3U: return s_rc.ch4;
        default: return 0;
    }
}

#if ENABLE_AUX_LAYER
/* 每轴单独扣掉死区，单向微调时过滤另一轴的轻微偏移。 */
static float dock_axis(int16_t ch)
{
    float mag = fabsf((float)ch) - CMD_DOCK_DEADBAND;

    if (mag <= 0.0f)
    {
        return 0.0f;
    }
    return (ch < 0 ? -mag : mag) / (RC_MAX_VALUE - CMD_DOCK_DEADBAND);
}

/* 收杆立即降目标，反打从零起步。只给需要提速的部分加斜坡。 */
static float dock_ramp_start(float cur, float target)
{
    if (!s_dock_prev || (cur * target <= 0.0f))
    {
        return 0.0f;
    }
    return (fabsf(cur) < fabsf(target)) ? cur : target;
}

static uint8_t dock_yaw_lock_gesture(void)
{
    return ((s_rc.ch1 <= -CMD_DOCK_YAW_LOCK_THRESHOLD) &&
            (s_rc.ch2 <= -CMD_DOCK_YAW_LOCK_THRESHOLD) &&
            (s_rc.ch3 >= CMD_DOCK_YAW_LOCK_THRESHOLD) &&
            (s_rc.ch4 <= -CMD_DOCK_YAW_LOCK_THRESHOLD)) ? 1U : 0U;
}

static uint8_t dock_yaw_lock_early(void)
{
    return ((s_rc.ch1 <= -CMD_DOCK_YAW_LOCK_EARLY) &&
            (s_rc.ch2 <= -CMD_DOCK_YAW_LOCK_EARLY) &&
            (s_rc.ch3 >= CMD_DOCK_YAW_LOCK_EARLY) &&
            (s_rc.ch4 <= -CMD_DOCK_YAW_LOCK_EARLY)) ? 1U : 0U;
}

static uint8_t dock_sticks_centered(void)
{
    return ((s_rc.ch1 <= CMD_DOCK_YAW_LOCK_CENTER) &&
            (s_rc.ch1 >= -CMD_DOCK_YAW_LOCK_CENTER) &&
            (s_rc.ch2 <= CMD_DOCK_YAW_LOCK_CENTER) &&
            (s_rc.ch2 >= -CMD_DOCK_YAW_LOCK_CENTER) &&
            (s_rc.ch3 <= CMD_DOCK_YAW_LOCK_CENTER) &&
            (s_rc.ch3 >= -CMD_DOCK_YAW_LOCK_CENTER) &&
            (s_rc.ch4 <= CMD_DOCK_YAW_LOCK_CENTER) &&
            (s_rc.ch4 >= -CMD_DOCK_YAW_LOCK_CENTER)) ? 1U : 0U;
}

static void cmd_dock_apply(void)
{
    float x = dock_axis(cmd_rc_get_ch(CMD_RC_CH_VX)) * CMD_RC_SIGN_VX;
    float y = dock_axis(cmd_rc_get_ch(CMD_RC_CH_VY)) * CMD_RC_SIGN_VY;
    float r = sqrtf(x * x + y * y);
    /* 用同一增益保留方向。杆量 r 映射为 (1-expo)*r + expo*r²，斜推也限速。 */
    float gain = CMD_DOCK_MAX_SPEED * ((r > 1.0f) ? (1.0f / r)
                                     : (1.0f - CMD_DOCK_EXPO + CMD_DOCK_EXPO * r));

    float vx = x * gain;
    float vy = y * gain;
    float start_x = dock_ramp_start(s_vx, vx);
    float start_y = dock_ramp_start(s_vy, vy);
    float dx = vx - start_x;
    float dy = vy - start_y;
    float delta = sqrtf(dx * dx + dy * dy);

    /* 两轴按同一比例提速，避免斜向起步时先走 45°。 */
    if (delta > CMD_DOCK_ACC_XY)
    {
        float scale = CMD_DOCK_ACC_XY / delta;
        vx = start_x + dx * scale;
        vy = start_y + dy * scale;
    }
    s_vx = vx;
    s_vy = vy;
    s_vw = 0.0f;
}
#endif

/**
 * @brief 常规遥控通道到底盘速度
 *
 *   通道、符号与比例见 CMD_RC_CH_* / CMD_RC_SIGN_* / CMD_RC_RATIO_*；
 *   小陀螺模式下 vw 固定为 CMD_SPIN_VW。
 */
static void cmd_rc_standard_apply(void)
{
    float tgt_vx = 0.0f;
    float tgt_vy = 0.0f;
    float tgt_vw = 0.0f;
    float max_vx = CMD_MAX_VX;
    float max_vy = CMD_MAX_VY;
    float max_vw = CMD_MAX_VR;

#if ENABLE_AUX_LAYER
    /* 对接层：底盘降速，禁止自转，前后左右仍由右摇杆控制 */
    if (s_aux_layer != 0U)
    {
        max_vx = CMD_AUX_MAX_VX;
        max_vy = CMD_AUX_MAX_VY;
        max_vw = 0.0f;
    }
#endif

    if ((s_mode == CMD_MODE_RC) || (s_mode == CMD_MODE_SPIN))
    {
        tgt_vx = (float)cmd_rc_get_ch(CMD_RC_CH_VX) * CMD_RC_SIGN_VX
                 * CMD_RC_RATIO_X / RC_MAX_VALUE * max_vx;
        tgt_vy = (float)cmd_rc_get_ch(CMD_RC_CH_VY) * CMD_RC_SIGN_VY
                 * CMD_RC_RATIO_Y / RC_MAX_VALUE * max_vy;
    }

    if ((s_mode == CMD_MODE_SPIN) && (max_vw > 0.0f))
    {
        tgt_vw = CMD_SPIN_VW;               /* 固定自转速度 */
    }
    else if (s_mode == CMD_MODE_RC)
    {
        tgt_vw = (float)cmd_rc_get_ch(CMD_RC_CH_VW) * CMD_RC_SIGN_VW
                 * CMD_RC_RATIO_R / RC_MAX_VALUE * max_vw;
    }

    tgt_vx = float_constrain(tgt_vx, -max_vx, max_vx);
    tgt_vy = float_constrain(tgt_vy, -max_vy, max_vy);
    tgt_vw = float_constrain(tgt_vw, -max_vw, max_vw);

#if ENABLE_RC_RAMP
    s_vx = ramp_to(s_vx, tgt_vx, CMD_RC_ACC_XY);
    s_vy = ramp_to(s_vy, tgt_vy, CMD_RC_ACC_XY);
    s_vw = ramp_to(s_vw, tgt_vw, CMD_RC_ACC_W);
#else
    /* 直通，不做斜坡 */
    s_vx = tgt_vx;
    s_vy = tgt_vy;
    s_vw = tgt_vw;
#endif
}

static void cmd_rc_apply(void)
{
    uint8_t aux = 0U;
#if ENABLE_AUX_LAYER
    uint8_t docking = (s_mode == CMD_MODE_RC) && (s_aux_layer != 0U) && (s_rc.sw1 == RC_MI);

    aux = s_aux_layer ? BD_AUX_ACTIVE : 0U;
    if (docking)
    {
        aux = BD_AUX_DOCK;
        if (s_lock_gesture_hold != 0U)
        {
            s_vx = 0.0f;
            s_vy = 0.0f;
            s_vw = 0.0f;
        }
        else
        {
            cmd_dock_apply();
        }
    }
    else
#endif
    {
        cmd_rc_standard_apply();
    }
#if ENABLE_AUX_LAYER
    s_dock_prev = docking;
#endif

    /* 同一帧速度与对接挡位一起发布，避免换挡时下板用错补偿。 */
    taskENTER_CRITICAL();
    g_cmd_chassis.aux_layer = aux;
    g_cmd_chassis.vx     = s_vx;
    g_cmd_chassis.vy     = s_vy;
    g_cmd_chassis.vw     = s_vw;
    g_cmd_chassis.mode   = s_mode;
    g_cmd_chassis.online = ((s_mode == CMD_MODE_RC) || (s_mode == CMD_MODE_SPIN)) ? 1U : 0U;
    taskEXIT_CRITICAL();
}

#if ENABLE_AUX_LAYER
static volatile uint8_t s_rod_armed = 0U;      /* 1 = ch4 已回中，允许丝杆响应 */

/**
 * @brief sw2 下档且 sw1 非下档进入对接层，其余档位退出
 * @note  sw1 下档复用为自瞄与摩擦轮确认，进层后先要求 ch4 回中，避免接管瞬间丝杆抽动
 */
static void cmd_aux_apply(uint8_t rc_online)
{
    uint8_t layer = ((rc_online != 0U) && (s_rc.sw2 == RC_DN) &&
                     (s_rc.sw1 != RC_DN)) ? 1U : 0U;

    if (layer != s_aux_layer)
    {
        s_aux_layer = layer;
        s_rod_armed = 0U;
    }
}

/**
 * @brief 精细对接内八手势切换 yaw 锁定，并在手势期间抑制对接输出
 * @note  只在 sw1 中档 + sw2 下档识别；退出该模式或遥控掉线时解除锁定。
 */
static void cmd_yaw_lock_gesture_apply(uint8_t rc_online)
{
    uint8_t docking = ((rc_online != 0U) && (s_mode == CMD_MODE_RC) &&
                       (s_aux_layer != 0U) && (s_rc.sw1 == RC_MI) &&
                       (s_rc.sw2 == RC_DN)) ? 1U : 0U;

    if (docking == 0U)
    {
        s_yaw_locked         = 0U;
        s_yaw_lock_event     = 0U;
        s_lock_gesture_hold  = 0U;
        s_lock_gesture_armed = 1U;
        s_lock_gesture_ms    = 0U;
        s_yaw_manual_dir     = 0;
        s_yaw_manual_ms      = 0U;
        s_yaw_manual_confirmed = 0U;
        return;
    }

    if (dock_yaw_lock_early() != 0U)
    {
        s_lock_gesture_hold = 1U;
    }

    if (dock_yaw_lock_gesture() != 0U)
    {
        s_lock_gesture_hold = 1U;
        if (s_lock_gesture_armed != 0U)
        {
            if (s_lock_gesture_ms < CMD_DOCK_YAW_LOCK_MS)
            {
                s_lock_gesture_ms++;
            }
            if (s_lock_gesture_ms >= CMD_DOCK_YAW_LOCK_MS)
            {
                s_lock_gesture_armed = 0U;
                if (s_yaw_locked == 0U)
                {
                    s_yaw_locked     = 1U;
                    s_yaw_lock_event = 1U;
#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
                    buzzer_play_tone(CMD_DOCK_YAW_BEEP_HZ,
                                     CMD_DOCK_YAW_BEEP_ON_MS,
                                     CMD_DOCK_YAW_BEEP_GAP_MS, 3U);
#endif
                }
                else
                {
                    s_yaw_locked = 0U;
#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
                    buzzer_play_tone(CMD_DOCK_YAW_BEEP_HZ,
                                     CMD_DOCK_UNLOCK_BEEP_ON_MS, 0U, 1U);
#endif
                }
            }
        }
    }
    else
    {
        s_lock_gesture_ms = 0U;
        if (dock_sticks_centered() != 0U)
        {
            s_lock_gesture_hold  = 0U;
            s_lock_gesture_armed = 1U;
        }
    }
}

/**
 * @brief 精细对接 yaw 手动摇杆起始确认，持续 0.5s 后才允许出力
 */
static void cmd_yaw_manual_confirm_apply(uint8_t rc_online)
{
    uint8_t fine = ((rc_online != 0U) && (s_mode == CMD_MODE_RC) &&
                    (s_aux_layer != 0U) && (s_rc.sw1 == RC_MI) &&
                    (s_rc.sw2 == RC_DN)) ? 1U : 0U;
    int16_t ch3 = s_rc.ch3;
    int8_t  dir;

    if ((fine == 0U) || (s_lock_gesture_hold != 0U) || (s_yaw_locked != 0U))
    {
        s_yaw_manual_dir       = 0;
        s_yaw_manual_ms        = 0U;
        s_yaw_manual_confirmed = 0U;
        return;
    }
    if ((ch3 <= CMD_AUX_YAW_DEADBAND) && (ch3 >= -CMD_AUX_YAW_DEADBAND))
    {
        s_yaw_manual_dir       = 0;
        s_yaw_manual_ms        = 0U;
        s_yaw_manual_confirmed = 0U;
        return;
    }

    dir = (ch3 > 0) ? 1 : -1;
    if (dir != s_yaw_manual_dir)
    {
        s_yaw_manual_dir       = dir;
        s_yaw_manual_ms        = 0U;
        s_yaw_manual_confirmed = 0U;
    }
    if (s_yaw_manual_ms < CMD_DOCK_YAW_CONFIRM_MS)
    {
        s_yaw_manual_ms++;
    }
    if (s_yaw_manual_ms >= CMD_DOCK_YAW_CONFIRM_MS)
    {
        s_yaw_manual_confirmed = 1U;
    }
}
#endif

#if ENABLE_SUPERCAP_BY_SW2
static volatile uint8_t s_supercap_req = 0U;   /* 1 = 请求超电工作 */

/**
 * @brief sw2 中/下档启用超电，上档（整车失能）请求停机
 * @note  与 pitch 使能、底盘使能共用同一条判据，失能档下所有储能装置一并停用
 */
static void cmd_supercap_apply(uint8_t rc_online)
{
    s_supercap_req = ((rc_online != 0U) && (s_rc.sw2 != RC_UP)) ? 1U : 0U;
}
#endif

#if ENABLE_FRICTION_BY_SW1
static volatile uint8_t s_friction_req = 0U;   /* 1 = 请求启动摩擦轮 */

/**
 * @brief 摩擦轮启动请求：sw1 上档，或 sw1 下档且 sw2 下档，且 sw2 不在上档
 * @note  sw1 下档 + sw2 下档为自瞄确认开启摩擦轮的组合键；sw2 上档为整车失能档
 */
static void cmd_friction_apply(uint8_t rc_online)
{
    uint8_t req = ((s_rc.sw1 == RC_UP) ||
                   ((s_rc.sw1 == RC_DN) && (s_rc.sw2 == RC_DN))) ? 1U : 0U;

    s_friction_req = ((rc_online != 0U) && (s_rc.sw2 != RC_UP) && (req != 0U)) ? 1U : 0U;
}
#endif

#if ENABLE_GIMBAL_BY_SW1
static volatile uint8_t s_gimbal_req = 0U;     /* 1 = 请求云台锁头 */

/**
 * @brief sw1 上/下拨为云台锁头请求，中档取消锁头
 * @note  锁头与中档均由上板 IMU yaw 角度外环保持目标方位
 */
static void cmd_gimbal_apply(uint8_t rc_online)
{
    s_gimbal_req = ((rc_online != 0U) && (s_rc.sw1 != RC_MI)) ? 1U : 0U;
}
#endif

static volatile uint8_t s_auto_aim_req = 0U;   /* 1 = 自瞄接管（sw1 下档，sw2 非上档） */

static void cmd_auto_aim_apply(uint8_t rc_online)
{
    s_auto_aim_req = ((rc_online != 0U) && (s_rc.sw1 == RC_DN) &&
                      (s_rc.sw2 != RC_UP)) ? 1U : 0U;
}

/* ---------------------- 重取 yaw 方位基准的拨杆手势 ---------------------- */

static volatile uint8_t s_yaw_recenter = 0U;   /* 1 = 请求重取，消费后清零 */
static uint8_t          s_sw2_prev     = 0U;
static uint32_t         s_sw2_up_ms    = 0U;
static uint8_t          s_sw2_up_cnt   = 0U;

/**
 * @brief sw2 快速上-下拨两次，请求重取 yaw 绝对方位基准
 * @note  统计上跳沿次数，两次间隔需在 CMD_YAW_RECENTER_GAP_MS 内，
 *        避免与正常换挡混淆。手势本身会让整车短暂失能两次，属预期。
 */
static void cmd_yaw_recenter_apply(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t  sw2 = s_rc.sw2;

    if ((sw2 == RC_UP) && (s_sw2_prev != RC_UP))
    {
        if ((s_sw2_up_ms != 0U) &&
            ((uint32_t)(now - s_sw2_up_ms) <= CMD_YAW_RECENTER_GAP_MS))
        {
            s_sw2_up_cnt++;
        }
        else
        {
            s_sw2_up_cnt = 1U;
        }

        s_sw2_up_ms = now;
    }

    s_sw2_prev = sw2;

    if (s_sw2_up_cnt >= 2U)
    {
        s_sw2_up_cnt   = 0U;
        s_sw2_up_ms    = 0U;
        s_yaw_recenter = 1U;
    }
}

uint8_t cmd_take_yaw_recenter(void)
{
    uint8_t v = s_yaw_recenter;

    s_yaw_recenter = 0U;

    return v;
}

uint8_t cmd_take_yaw_lock_event(void)
{
#if ENABLE_AUX_LAYER
    uint8_t v = s_yaw_lock_event;

    s_yaw_lock_event = 0U;
    return v;
#else
    return 0U;
#endif
}

uint8_t cmd_get_yaw_locked(void)
{
#if ENABLE_AUX_LAYER
    return s_yaw_locked;
#else
    return 0U;
#endif
}

#if ENABLE_PITCH_BY_WHEEL
static volatile uint8_t s_pitch_req = 0U;      /* 1 = 允许 pitch 出力 */

/**
 * @brief sw2 上档是整车失能，此时 pitch 一并松开，其余档位允许出力
 */
static void cmd_pitch_apply(uint8_t rc_online)
{
    s_pitch_req = ((rc_online != 0U) && (s_rc.sw2 != RC_UP)) ? 1U : 0U;
}
#endif

/**
 * @brief 底盘模式判定
 *
 * sw2 上档 = 失能，中/下档 = 正常行驶；小陀螺模式已停用，sw1 下档进入自瞄。
 */
static cmd_mode_e cmd_mode_from_sw(uint8_t rc_online)
{
    if (rc_online == 0U)
    {
        return CMD_MODE_RELAX;
    }

    if (s_rc.sw2 == RC_UP)
    {
        return CMD_MODE_RELAX;
    }
    return CMD_MODE_RC;
}

/* --------------------------------- 接口 ---------------------------------- */

void cmd_set_keyboard(uint16_t key_code, int16_t mouse_x, int16_t mouse_y, int16_t mouse_z)
{
    s_key = key_code;
    s_mx  = mouse_x;
    s_my  = mouse_y;
    s_mz  = mouse_z;
}

uint8_t cmd_get_supercap_request(void)
{
#if (BOARD_ROLE == BOARD_ROLE_CHASSIS)
    /* 下板：超电常开，但链路断开时请求停机；请求位由 0x300 下行 */
    bd_cmd_t c;

    if (bd_link_get_cmd(&c) == 0U)
    {
        return 0U;
    }

    return ((c.flags & BD_CMD_F_SUPERCAP_REQ) != 0U) ? 1U : 0U;
#elif ENABLE_SUPERCAP_BY_SW2
    return s_supercap_req;
#else
    return 1U;
#endif
}

uint8_t cmd_get_friction_request(void)
{
#if ENABLE_FRICTION_BY_SW1
    return s_friction_req;
#else
    return 1U;
#endif
}

uint8_t cmd_get_gimbal_request(void)
{
#if ENABLE_GIMBAL_BY_SW1
    return s_gimbal_req;
#else
    return 1U;
#endif
}

uint8_t cmd_get_auto_aim_request(void)
{
    return s_auto_aim_req;
}

uint8_t cmd_get_pitch_request(void)
{
#if ENABLE_PITCH_BY_WHEEL
    return s_pitch_req;
#else
    return 0U;
#endif
}

int16_t cmd_get_wheel(void)
{
    return s_rc.wheel;
}

int16_t cmd_get_ch4(void)
{
#if ENABLE_AUX_LAYER
    if (s_aux_layer != 0U)
    {
        return 0;       /* 对接层内 ch4 归丝杆，拨弹停用 */
    }
#endif

    return s_rc.ch4;
}

uint8_t cmd_get_aux_layer(void)
{
#if ENABLE_AUX_LAYER
    return s_aux_layer;
#else
    return 0U;
#endif
}

uint8_t cmd_is_fine_docking(void)
{
#if ENABLE_AUX_LAYER
    return ((s_mode == CMD_MODE_RC) && (s_aux_layer != 0U) &&
            (s_rc.sw1 == RC_MI) && (s_rc.sw2 == RC_DN)) ? 1U : 0U;
#else
    return 0U;
#endif
}

int16_t cmd_get_rod_cmd(void)
{
#if ENABLE_AUX_LAYER
    int16_t ch4 = s_rc.ch4;

    if (s_aux_layer == 0U)
    {
        s_rod_armed = 0U;
        return 0;
    }
    if (s_lock_gesture_hold != 0U)
    {
        s_rod_armed = 0U;
        return 0;
    }
    if ((ch4 <= CMD_AUX_ROD_DEADBAND) && (ch4 >= -CMD_AUX_ROD_DEADBAND))
    {
        s_rod_armed = 1U;
        return 0;
    }
    if (s_rod_armed == 0U)
    {
        return 0;
    }

    return ch4;
#else
    return 0;
#endif
}

float cmd_get_yaw_manual_dps(void)
{
#if ENABLE_AUX_LAYER
    int16_t ch3 = s_rc.ch3;

    if ((s_aux_layer == 0U) || (s_lock_gesture_hold != 0U) ||
        (s_yaw_locked != 0U))
    {
        return 0.0f;
    }
    if ((s_rc.sw1 == RC_MI) && (s_rc.sw2 == RC_DN) &&
        (s_yaw_manual_confirmed == 0U))
    {
        return 0.0f;
    }
    if ((ch3 <= CMD_AUX_YAW_DEADBAND) && (ch3 >= -CMD_AUX_YAW_DEADBAND))
    {
        return 0.0f;
    }

    return (float)ch3 * CMD_RC_SIGN_VW / RC_MAX_VALUE * CMD_AUX_YAW_MAX_DPS;
#else
    return 0.0f;
#endif
}

uint8_t cmd_rc_online(void)
{
    return s_rc_online && ((uint32_t)(HAL_GetTick() - s_rc_tick) < CMD_RC_TIMEOUT_MS);
}

void cmd_get_chassis(cmd_chassis_t *out)
{
    if (out == 0)
    {
        return;
    }

#if (BOARD_ROLE == BOARD_ROLE_CHASSIS)
    /* 下板：指令来自 0x300 快照。链路失效时 online=0，
     * chassis_task 会进入 CHASSIS_MODE_STOP（电刹），不是自由滑动。
     * BD_CHASSIS_STOP 也映射到 online=0，两条失效路径统一到同一安全态。 */
    bd_cmd_t c;

    memset(out, 0, sizeof(*out));

    if (bd_link_get_cmd(&c) == 0U)
    {
        return;
    }
    if (c.chassis_mode == BD_CHASSIS_RELAX)
    {
        out->mode   = CMD_MODE_RELAX;
        out->online = 1U;
        return;
    }
    if (c.chassis_mode != BD_CHASSIS_NORMAL)
    {
        return;                 /* STOP 或未知模式一律按失效处理 */
    }

    /* 接收侧再做一次限幅，不信任对端的钳位 */
    out->vx     = float_constrain((float)c.vx_mmps, -CHS_MAX_VX, CHS_MAX_VX);
    out->vy     = float_constrain((float)c.vy_mmps, -CHS_MAX_VY, CHS_MAX_VY);
    out->vw     = float_constrain((float)c.vw_mrps * BD_SCALE_MRPS, -CHS_MAX_VW, CHS_MAX_VW);
    out->mode   = ((c.flags & BD_CMD_F_SPIN) != 0U) ? CMD_MODE_SPIN : CMD_MODE_RC;
    out->online = 1U;
    out->aux_layer = c.aux_layer;
#else
    /* CmdTask 逐字段写 g_cmd_chassis，跨任务读取需临界区，否则可能读到
     * 新的 vx 配旧的 vw，并被原样固化成一帧跨板指令 */
    taskENTER_CRITICAL();
    memcpy(out, (const void *)&g_cmd_chassis, sizeof(cmd_chassis_t));
    taskEXIT_CRITICAL();
#endif
}

/* ------------------------------- 线程入口 -------------------------------- */

void StartCmdTask(void const *argument)
{
#if ENABLE_DIAG_CMD
    uint32_t last_print = 0U;
#endif
    uint8_t  last_online = 0U;
    uint8_t  rc_seen = 0U;

    (void)argument;

    memset(&s_rc, 0, sizeof(s_rc));
    memset((void *)&g_cmd_chassis, 0, sizeof(g_cmd_chassis));
    memset((void *)&g_cmd_diag, 0, sizeof(g_cmd_diag));
    task_stat_init(&s_stat, CMD_PERIOD_MS);

    s_rc.sw1 = RC_UP;
    s_rc.sw2 = RC_UP;
    s_rc_tick = 0U;
    s_last_heartbeat = 0U;
    s_mode = CMD_MODE_RELAX;
    s_vx = s_vy = s_vw = 0.0f;

    log_printf("[CMD] up: sw2 UP=RELAX, sw1 DN=AUTO_AIM\r\n");

    for (;;)
    {
        uint32_t now = HAL_GetTick();
        uint32_t heartbeat;
        uint8_t  rc_online;
        cmd_mode_e new_mode;

        task_stat_begin(&s_stat, now);

        /* 有新帧时复制一份，临界区避免读到半帧 */
        heartbeat = dbus_heartbeat;
        if (heartbeat != s_last_heartbeat)
        {
            taskENTER_CRITICAL();
            s_rc = dbus_data_fdb;
            taskEXIT_CRITICAL();

            s_last_heartbeat = heartbeat;
            s_rc_tick = now;
            rc_seen = 1U;

            g_cmd_diag.rc_frames = heartbeat;
            g_cmd_diag.sw1 = s_rc.sw1;
            g_cmd_diag.sw2 = s_rc.sw2;
        }

        /* 遥控在线判定 */
        rc_online = rc_seen && ((uint32_t)(now - s_rc_tick) < CMD_RC_TIMEOUT_MS);
        s_rc_online = rc_online;

        if ((rc_online == 0U) && (last_online != 0U))
        {
            g_cmd_diag.rc_lost++;
        }
        last_online = rc_online;

        /* 档位状态机 */
        new_mode = cmd_mode_from_sw(rc_online);
        if (new_mode != s_mode)
        {
            s_mode = new_mode;
            g_cmd_diag.mode_change_cnt++;
            log_printf("[CMD] mode -> %d\r\n", (int)s_mode);
        }

        /* 生成指令 */
#if ENABLE_AUX_LAYER
        cmd_aux_apply(rc_online);
        cmd_yaw_lock_gesture_apply(rc_online);
        cmd_yaw_manual_confirm_apply(rc_online);
#endif
        cmd_rc_apply();
        cmd_yaw_recenter_apply();
    #if ENABLE_SUPERCAP_BY_SW2
    cmd_supercap_apply(rc_online);
#endif
    #if ENABLE_FRICTION_BY_SW1
    cmd_friction_apply(rc_online);
#endif
    #if ENABLE_GIMBAL_BY_SW1
    cmd_gimbal_apply(rc_online);
#endif
    #if ENABLE_PITCH_BY_WHEEL
    cmd_pitch_apply(rc_online);
#endif
    cmd_auto_aim_apply(rc_online);

        /* 诊断 */
        g_cmd_diag.loop_cnt = s_stat.loop_cnt;
        g_cmd_diag.mode     = s_mode;

#if ENABLE_DIAG_CMD
        if ((now - last_print) >= 1000U)
        {
            last_print = now;
            log_printf("[CMD] md=%d on=%u vx=%.0f vy=%.0f vw=%.2f sw=%u/%u rc=%lu\r\n",
                       (int)s_mode, (unsigned)rc_online,
                       (double)g_cmd_chassis.vx, (double)g_cmd_chassis.vy,
                       (double)g_cmd_chassis.vw,
                       (unsigned)g_cmd_diag.sw1, (unsigned)g_cmd_diag.sw2,
                       g_cmd_diag.rc_frames);
        }
#endif

        (void)s_key; (void)s_mx; (void)s_my; (void)s_mz;

        task_stat_end(&s_stat, HAL_GetTick());
        osDelay(1);
    }
}
