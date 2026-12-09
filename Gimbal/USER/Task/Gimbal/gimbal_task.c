/**
  ******************************************************************************
  * @file    gimbal_task.c
  * @brief   云台线程：yaw 角度环、pitch 速度环，1 kHz
  *
  *   流程：状态机生成目标角或目标角速度，控制量在 MotorTask 回调中计算。
  *   注意：yaw 锁头时输出 0，靠机械摩擦保持绝对方位；中档锁定相对编码器角。
  *   GIM_USE_IMU_FEEDBACK=0 时角度取自编码器；ENABLE_PITCH_OPENLOOP=1 时 pitch 不使用闭环。
  ******************************************************************************
  */

#include "gimbal_task.h"
#include "dj_motor.h"
#include "pid.h"
#include "log_uart.h"
#include "cmd_task.h"
#include "robot.h"
#include "robot_config.h"
#include "user_lib.h"
#include "ins_task.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/* --------------------------------- 常量/宏 --------------------------------- */

#define AXIS_YAW                0U
#define AXIS_PITCH              1U
#define AXIS_COUNT              2U

#define GIM_RAD2DEG             57.2957795f

/* --------------------------------- 内部状态 -------------------------------- */

typedef struct
{
    dj_motor_object_t *motor;
    pid_obj_t         *pid_angle;
    pid_obj_t         *pid_speed;
    uint16_t           center_ecd;
    float              center_ins_deg;  /**< 回中时刻的陀螺角度（°） */
    bool               center_ready;
    bool               ins_locked;      /**< 已切到陀螺反馈 */
    volatile float     target_deg;      /**< 任务层写，1kHz 回调读 */
    volatile float     target_dps;
    volatile int16_t   out_volt;
    float              sign;            /**< 输出方向修正 */
    uint8_t            index;           /**< AXIS_YAW / AXIS_PITCH */
} gim_axis_t;

typedef struct
{
    uint8_t          bus;
    uint8_t          id;
    dj_motor_type_e  type;          /**< GM6020 电压驱动 / 3508 电流驱动 */
    float            gear;          /**< 转子到输出轴减速比，直驱填 1.0 */
    float            sign;
    float            angle_kp;
    float            angle_max;
    float            speed_kp;
    float            speed_ki;
    float            speed_ilim;
    float            max_out;       /**< 3508 为电流、GM6020 为电压 */
} gim_axis_cfg_t;

static const gim_axis_cfg_t s_axis_cfg[AXIS_COUNT] =
{
    {GIM_YAW_BUS,   GIM_YAW_ID,   DJ_MOTOR_GM6020, 1.0f,                 GIM_YAW_SIGN,
     YAW_ANGLE_KP,   YAW_ANGLE_MAX,   YAW_SPEED_KP,   YAW_SPEED_KI,   YAW_SPEED_ILIM,   YAW_MAX_VOLT},
    {GIM_PITCH_BUS, GIM_PITCH_ID, DJ_MOTOR_M3508,  GIM_PITCH_GEAR_RATIO, GIM_PITCH_SIGN,
     PITCH_ANGLE_KP, PITCH_ANGLE_MAX, PITCH_SPEED_KP, PITCH_SPEED_KI, PITCH_SPEED_ILIM, PITCH_MAX_OUT},
};

static gim_axis_t           s_axis[AXIS_COUNT];
static volatile gimbal_mode_e s_mode = GIMBAL_MODE_RELAX;
static volatile bool        s_homed = false;
static volatile uint8_t     s_yaw_lock = 1U;   /* 1 = 锁头：yaw 输出 0，保持绝对方位 */
static volatile float       s_yaw_manual_dps = 0.0f;  /* 对接层 yaw 手动角速度 */
static gimbal_fdb_t         s_fdb;

/* yaw 角度外环输出，仅上板使用；速度内环在下板 yaw_drive 中闭合 */
static volatile float   s_yaw_ref_dps   = 0.0f;
static volatile uint8_t s_yaw_ref_valid = 0U;

/* yaw 绝对方位基准的取点状态 */
static uint32_t s_yaw_still_ms     = 0U;    /* 连续静止的起始时刻，0 = 未在计时 */
static float    s_yaw_last_raw_deg = 0.0f;  /* 上一帧 IMU 原始 yaw，用于跳变检测 */
static uint8_t  s_yaw_last_valid   = 0U;    /* 上一帧是否已有有效原始值 */
static uint8_t  s_yaw_manual_was   = 0U;    /* 1 = 上一帧处于对接层手动控速 */

/* ------------------------------- 内部函数声明 ------------------------------ */

static void  axis_pid_init(gim_axis_t *ax);
static float ecd_to_rel_deg(uint16_t ecd, uint16_t center);
static int16_t axis_control(gim_axis_t *ax, const dj_motor_measure_t *m);
static int16_t axis_ctrl_cb(const dj_motor_measure_t *m, void *ctx);
static void  gimbal_motor_register(void);
static void  gimbal_yaw_outer_step(void);
static bool  axis_active(uint8_t axis);

/* ---------------------------------- 接口 ---------------------------------- */

void gimbal_set_mode(gimbal_mode_e mode)
{
    s_mode = mode;
}

void gimbal_set_target(float yaw_deg, float pitch_deg)
{
    if (yaw_deg > GIM_YAW_TARGET_LIMIT)
    {
        yaw_deg = GIM_YAW_TARGET_LIMIT;
    }
    else if (yaw_deg < -GIM_YAW_TARGET_LIMIT)
    {
        yaw_deg = -GIM_YAW_TARGET_LIMIT;
    }

    if (pitch_deg > GIM_PITCH_MAX_DEG)
    {
        pitch_deg = GIM_PITCH_MAX_DEG;
    }
    else if (pitch_deg < GIM_PITCH_MIN_DEG)
    {
        pitch_deg = GIM_PITCH_MIN_DEG;
    }

    s_axis[AXIS_YAW].target_deg   = yaw_deg;
    s_axis[AXIS_PITCH].target_deg = pitch_deg;
}

void gimbal_set_speed(float yaw_dps, float pitch_dps)
{
    s_axis[AXIS_YAW].target_dps   = yaw_dps;
    s_axis[AXIS_PITCH].target_dps = pitch_dps;
}

gimbal_mode_e gimbal_get_mode(void)
{
    return s_mode;
}

void gimbal_get_fdb(gimbal_fdb_t *out)
{
    if (out != NULL)
    {
        /* 逐字段拷一份，避免上层读到半新半旧的组合 */
        s_fdb.mode            = s_mode;
        s_fdb.homed           = s_homed;
        s_fdb.yaw_target      = s_axis[AXIS_YAW].target_deg;
        s_fdb.pitch_target    = s_axis[AXIS_PITCH].target_deg;
        s_fdb.yaw_out         = s_axis[AXIS_YAW].out_volt;
        s_fdb.pitch_out       = s_axis[AXIS_PITCH].out_volt;
        s_fdb.online[0]       = (s_axis[AXIS_YAW].motor != NULL)
                                && s_axis[AXIS_YAW].motor->measure.online;
        s_fdb.online[1]       = (s_axis[AXIS_PITCH].motor != NULL)
                                && s_axis[AXIS_PITCH].motor->measure.online;
        *out = s_fdb;
    }
}

/* --------------------------------- 任务入口 -------------------------------- */

void StartGimbalTask(void const *argument)
{
    gimbal_mode_e last_mode = GIMBAL_MODE_RELAX;
    uint32_t      last_print = 0;
    uint32_t      sweep_t0 = 0;
    uint32_t      home_t0 = 0;
    uint8_t       i;

    (void)argument;

    for (i = 0; i < AXIS_COUNT; i++)
    {
        memset(&s_axis[i], 0, sizeof(s_axis[i]));
        s_axis[i].sign  = s_axis_cfg[i].sign;
        s_axis[i].index = i;
    }

    axis_pid_init(&s_axis[AXIS_YAW]);
    axis_pid_init(&s_axis[AXIS_PITCH]);
    gimbal_motor_register();

    if (s_axis[AXIS_PITCH].motor == NULL)
    {
        log_printf("[GIM] pitch register FAILED\r\n");
    }
    else
    {
        log_printf("[GIM] ready pit=can%u/id%u yaw_outer=IMU dbg_axis=%d\r\n",
                   GIM_PITCH_BUS, GIM_PITCH_ID, (int)GIMBAL_DEBUG_AXIS);
    }

#if ENABLE_GIMBAL_BY_SW1
    /* 由 sw1 决定是否出力，上电保持松开 */
    s_mode  = GIMBAL_MODE_RELAX;
    s_homed = true;
#else
    /* 上电先回中，目标从当前角度开始 */
    s_mode = GIMBAL_MODE_HOME;
#endif

    for (;;)
    {
        uint32_t now = HAL_GetTick();

        /* yaw 外环独立于 dj_motor 回调，必须在本线程按 1 kHz 推进 */
        gimbal_yaw_outer_step();

#if ENABLE_GIMBAL_BY_SW1
        /* sw1 上/下为锁头：yaw 输出 0，靠机械摩擦保持绝对方位。
         * 中档取消锁头：锁定当前编码器角，云台随底盘转动。
         * 由锁头切回中档时以当前角为新目标，避免回跳。 */
        {
            uint8_t lock = (cmd_get_gimbal_request() != 0U) ? 1U : 0U;

            if ((s_yaw_lock != 0U) && (lock == 0U))
            {
                s_axis[AXIS_YAW].target_deg = s_fdb.yaw_deg;
                pid_clear(s_axis[AXIS_YAW].pid_angle);
                pid_clear(s_axis[AXIS_YAW].pid_speed);
            }

            s_yaw_lock = lock;
        }
#endif

#if ENABLE_AUX_LAYER
        s_yaw_manual_dps = cmd_get_yaw_manual_dps();
#endif

#if ENABLE_PITCH_BY_WHEEL
        /* sw2 非上档允许 pitch 出力，同时作为整车使能：上档时两轴一起松开 */
        if (cmd_get_pitch_request() == 0U)
        {
            s_mode = GIMBAL_MODE_RELAX;
        }
        else if (s_mode == GIMBAL_MODE_RELAX)
        {
            s_mode = GIMBAL_MODE_ANGLE;
            s_axis[AXIS_YAW].target_deg   = s_fdb.yaw_deg;
            s_axis[AXIS_PITCH].target_deg = s_fdb.pitch_deg;
        }
#elif ENABLE_GIMBAL_BY_SW1
        if (cmd_get_gimbal_request() != 0U)
        {
            if (s_mode == GIMBAL_MODE_RELAX)
            {
                s_mode = GIMBAL_MODE_ANGLE;
                s_axis[AXIS_YAW].target_deg   = s_fdb.yaw_deg;
                s_axis[AXIS_PITCH].target_deg = s_fdb.pitch_deg;
            }
        }
        else if (s_mode != GIMBAL_MODE_RELAX)
        {
            s_mode = GIMBAL_MODE_RELAX;
        }
#endif

        /* 模式切换时清 PID，避免和 1kHz 回调竞争 */
        if (s_mode != last_mode)
        {
            for (i = 0; i < AXIS_COUNT; i++)
            {
                pid_clear(s_axis[i].pid_angle);
                pid_clear(s_axis[i].pid_speed);
            }

            if (s_mode == GIMBAL_MODE_HOME)
            {
                /* 以当前角度为起点斜坡转向 0° */
                s_homed = false;
                home_t0 = now;
                s_axis[AXIS_YAW].target_deg   = s_fdb.yaw_deg;
                s_axis[AXIS_PITCH].target_deg = s_fdb.pitch_deg;
            }
            last_mode = s_mode;
        }

        /* 目标生成 */
        switch (s_mode)
        {
            case GIMBAL_MODE_RELAX:
                dj_motor_relax(s_axis[AXIS_YAW].motor);
                dj_motor_relax(s_axis[AXIS_PITCH].motor);
                break;

            case GIMBAL_MODE_HOME:
            {
                float step = GIM_HOME_RATE_DPS * 0.001f;      /* 每 ms 最大变化 */
                float ty = s_axis[AXIS_YAW].target_deg;
                float tp = s_axis[AXIS_PITCH].target_deg;

                ty += (ty > step) ? -step : ((ty < -step) ? step : -ty);
                tp += (tp > step) ? -step : ((tp < -step) ? step : -tp);

                s_axis[AXIS_YAW].target_deg   = ty;
                s_axis[AXIS_PITCH].target_deg = tp;

                /* 两轴到位且有反馈才算回中完成，无反馈时靠超时退出 */
                if ((fabsf(ty) < GIM_HOME_TOL_DEG) && (fabsf(tp) < GIM_HOME_TOL_DEG))
                {
                    bool both_online = s_fdb.online[0] && s_fdb.online[1];
                    bool timeout     = (uint32_t)(now - home_t0) > (3U * GIM_HOME_TIME_MS);

                    if (both_online || timeout)
                    {
                        s_homed  = true;
                        s_mode   = GIMBAL_MODE_ANGLE;
                        sweep_t0 = now;
                        log_printf("[GIM] home done%s\r\n",
                                   both_online ? "" : " (no feedback, timeout)");
                    }
                }
                break;
            }

            case GIMBAL_MODE_ANGLE:
#if ENABLE_GIMBAL_BENCH
                if (s_homed)
                {
                    /* 0.1Hz / 0.07Hz 正弦摆动，幅度 ±20° / ±10° */
                    float t = (float)(now - sweep_t0) * 0.001f;

#if GIMBAL_DEBUG_AXIS == 1
                    gimbal_set_target(20.0f * sinf(6.2831853f * 0.10f * t), 0.0f);
#elif GIMBAL_DEBUG_AXIS == 2
                    gimbal_set_target(0.0f, 10.0f * sinf(6.2831853f * 0.07f * t));
#else
                    gimbal_set_target(20.0f * sinf(6.2831853f * 0.10f * t),
                                      10.0f * sinf(6.2831853f * 0.07f * t));
#endif
                }
#endif
#if ENABLE_PITCH_BY_WHEEL
                /* 拨轮直接给 pitch 目标角速度，回中即停 */
                if (cmd_get_pitch_request() != 0U)
                {
                    int16_t wheel = cmd_get_wheel();
                    float   dps   = 0.0f;

                    if ((wheel > PITCH_WHEEL_DEADBAND) || (wheel < -PITCH_WHEEL_DEADBAND))
                    {
                        dps = ((float)wheel / PITCH_WHEEL_RAW_MAX) * PITCH_WHEEL_MAX_DPS;
                    }

                    s_axis[AXIS_PITCH].target_dps = dps;
                }
                else
                {
                    s_axis[AXIS_PITCH].target_dps = 0.0f;
                }
#endif
                break;

            case GIMBAL_MODE_SPEED:
                break;

            default:
                break;
        }

        /* 使能/失能 */
        if (s_mode != GIMBAL_MODE_RELAX)
        {
            if (axis_active(AXIS_YAW))
            {
                dj_motor_enable(s_axis[AXIS_YAW].motor);
            }
            else
            {
                dj_motor_relax(s_axis[AXIS_YAW].motor);
            }

            if (axis_active(AXIS_PITCH))
            {
                dj_motor_enable(s_axis[AXIS_PITCH].motor);
            }
            else
            {
                dj_motor_relax(s_axis[AXIS_PITCH].motor);
            }
        }

        /* 反馈快照 */
        s_fdb.mode         = s_mode;
        s_fdb.homed        = s_homed;
        s_fdb.yaw_target   = s_axis[AXIS_YAW].target_deg;
        s_fdb.pitch_target = s_axis[AXIS_PITCH].target_deg;
        s_fdb.yaw_out      = s_axis[AXIS_YAW].out_volt;
        s_fdb.pitch_out    = s_axis[AXIS_PITCH].out_volt;
        s_fdb.online[0]    = (s_axis[AXIS_YAW].motor != NULL)
                             && s_axis[AXIS_YAW].motor->measure.online;
        s_fdb.online[1]    = (s_axis[AXIS_PITCH].motor != NULL)
                             && s_axis[AXIS_PITCH].motor->measure.online;

#if ENABLE_DIAG_GIMBAL
        if ((uint32_t)(now - last_print) >= 500U)
        {
            last_print = now;
            log_printf("[GIM] md=%d home=%d y=%.1f/%.1f p=%.1f/%.1f v=%d/%d on=%d%d\r\n",
                       (int)s_mode, (int)s_homed,
                       s_fdb.yaw_deg, s_fdb.yaw_target,
                       s_fdb.pitch_deg, s_fdb.pitch_target,
                       s_fdb.yaw_out, s_fdb.pitch_out,
                       (int)s_fdb.online[0], (int)s_fdb.online[1]);
        }
#endif

        osDelay(1);
    }
}

/* ------------------------------- 初始化与底层 ------------------------------ */

static void axis_pid_init(gim_axis_t *ax)
{
    const gim_axis_cfg_t *cfg = &s_axis_cfg[ax->index];
    pid_config_t angle_cfg;
    pid_config_t speed_cfg;

    angle_cfg = (pid_config_t)INIT_PID_CONFIG(cfg->angle_kp, 0.0f, 0.0f,
                                             cfg->angle_max, cfg->angle_max,
                                             PID_Derivative_On_Measurement);
    speed_cfg = (pid_config_t)INIT_PID_CONFIG(cfg->speed_kp, cfg->speed_ki, 0.0f,
                                             cfg->speed_ilim, cfg->max_out,
                                             PID_Integral_Limit
                                             | PID_Derivative_On_Measurement);

    ax->pid_angle = pid_register(&angle_cfg);
    ax->pid_speed = pid_register(&speed_cfg);
}

static void gimbal_motor_register(void)
{
    dj_motor_config_t cfg;

    for (uint8_t i = 0; i < AXIS_COUNT; i++)
    {
        /* yaw 电机装在下板，由 yaw_drive 驱动；上板只注册 pitch */
        if (i == AXIS_YAW)
        {
            s_axis[i].motor = NULL;
            continue;
        }

        memset(&cfg, 0, sizeof(cfg));
        cfg.type    = s_axis_cfg[i].type;
        cfg.bus     = s_axis_cfg[i].bus;
        cfg.id      = s_axis_cfg[i].id;
        cfg.control       = axis_ctrl_cb;
        cfg.ctx           = &s_axis[i];
        cfg.overspeed_rpm = (i == AXIS_YAW) ? YAW_OVERSPEED_RPM
                                            : PITCH_OVERSPEED_RPM;
        s_axis[i].motor = dj_motor_register(&cfg);
    }
}

/**
 * @brief yaw 角度外环，输出目标角速度供下板速度内环跟踪
 * @note  上板每 1 ms 调用一次。yaw 编码器在电机侧即下板，
 *        因此上板只能用本板 IMU；IMU 无效时输出 0 并置无效。
 */
static void gimbal_yaw_outer_step(void)
{
    gim_axis_t    *ax = &s_axis[AXIS_YAW];
    ins_attitude_t att;
    float          raw_deg;
    float          ang;
    float          ref_dps;
    uint32_t       now = HAL_GetTick();

    ins_get_attitude(&att);

    /* 拨杆手势：撤销基准，走一次静止判定后重新取点 */
    if (cmd_take_yaw_recenter() != 0U)
    {
        ax->center_ready   = false;
        s_yaw_still_ms     = 0U;
        s_yaw_last_raw_deg = 0.0f;
        s_yaw_last_valid   = 0U;
        pid_clear(ax->pid_angle);
        log_printf("[GIM] yaw recenter requested\r\n");
    }

    if ((att.valid == 0U) || (ax->pid_angle == NULL))
    {
        s_yaw_still_ms         = 0U;
        s_yaw_last_valid       = 0U;
        pid_clear(ax->pid_angle);
        s_yaw_ref_dps          = 0.0f;
        s_yaw_ref_valid        = 0U;
        s_fdb.online[AXIS_YAW] = false;
        return;
    }

    raw_deg = att.yaw_total * GIM_RAD2DEG;

    /* EKF 复位会把 yaw_total 打回 ±π 附近，单帧跳变超过门限即重取基准，
     * 否则这个跳变会被角度环当成巨大误差，云台会猛甩一下 */
    if ((s_yaw_last_valid != 0U) &&
        (fabsf(raw_deg - s_yaw_last_raw_deg) > YAW_CENTER_JUMP_DEG))
    {
        ax->center_ready = false;
        s_yaw_still_ms   = 0U;
        log_printf("[GIM] yaw jump %.1f deg, recenter\r\n",
                   (double)(raw_deg - s_yaw_last_raw_deg));
    }

    s_yaw_last_raw_deg = raw_deg;
    s_yaw_last_valid   = 1U;

    /* 取基准：必须连续静止 YAW_CENTER_SETTLE_MS，期间 yaw 不出力 */
    if (!ax->center_ready)
    {
        if (fabsf(att.gyro[2] * GIM_RAD2DEG) < YAW_CENTER_GYRO_MAX_DPS)
        {
            if (s_yaw_still_ms == 0U)
            {
                s_yaw_still_ms = now;
            }
            else if ((uint32_t)(now - s_yaw_still_ms) >= YAW_CENTER_SETTLE_MS)
            {
                ax->center_ins_deg = raw_deg;
                ax->target_deg     = 0.0f;
                ax->center_ready   = true;
                pid_clear(ax->pid_angle);
                log_printf("[GIM] yaw center set %.1f deg\r\n", (double)raw_deg);
            }
        }
        else
        {
            s_yaw_still_ms = 0U;
        }

        s_yaw_ref_dps          = 0.0f;
        s_yaw_ref_valid        = 0U;
        s_fdb.online[AXIS_YAW] = false;
        return;
    }

    /* 方位误差必须按实际转向取符号，见 GIM_YAW_HEADING_SIGN 的说明。
     * 用 ax->sign（即 GIM_YAW_SIGN）会与下板速度环共用同一符号，
     * 反向时外环正确、内环却失稳，因此这里用独立常量。 */
    ang = (raw_deg - ax->center_ins_deg) * ax->sign * GIM_YAW_HEADING_SIGN;

    s_fdb.yaw_deg          = ang;
    s_fdb.yaw_speed_dps    = att.gyro[2] * GIM_RAD2DEG;
    s_fdb.online[AXIS_YAW] = true;

    if (s_mode == GIMBAL_MODE_RELAX)
    {
        pid_clear(ax->pid_angle);
        s_yaw_ref_dps   = 0.0f;
        s_yaw_ref_valid = 0U;
        return;
    }

#if ENABLE_AUX_LAYER
    /* 对接层：手动角速度优先，直接给下板速度内环，不走角度环。
     * 手动模式不要求锁头，层内 sw1 可以停在中档 */
    if (s_yaw_manual_dps != 0.0f)
    {
        s_yaw_manual_was = 1U;
        pid_clear(ax->pid_angle);
        s_yaw_ref_dps   = s_yaw_manual_dps;
        s_yaw_ref_valid = 1U;
        return;
    }

    /* 刚松杆：以当前角度为新目标再锁住。
     * 若不改目标，角度环会把手动转出去的角度拉回上电零点，
     * 拨杆控制就没有意义了。 */
    if (s_yaw_manual_was != 0U)
    {
        s_yaw_manual_was = 0U;
        ax->target_deg   = ang;
        pid_clear(ax->pid_angle);
    }
#endif

    /* 锁头档（sw1 上/下）：下板 yaw 不给参考，由速度环松开、靠机械摩擦保持方位。
     * 这与原单板 axis_control() 里 s_yaw_lock 的处理等价：
     * 单板时锁头在控制回调内 return 0，拆板后必须改在这里掐掉参考值，
     * 否则下板仍会按角度环出力，和"锁头不出力"的设计相反。 */
    if (s_yaw_lock != 0U)
    {
        pid_clear(ax->pid_angle);
        s_yaw_ref_dps   = 0.0f;
        s_yaw_ref_valid = 0U;
        return;
    }

    if (s_mode == GIMBAL_MODE_SPEED)
    {
        ref_dps = ax->target_dps;
    }
    else
    {
        ref_dps = pid_calculate(ax->pid_angle, ang, ax->target_deg);
    }

    s_yaw_ref_dps   = ref_dps;
    s_yaw_ref_valid = 1U;
}

uint8_t gimbal_get_yaw_ref(float *dps)
{
    if (dps == NULL)
    {
        return 0U;
    }

    *dps = s_yaw_ref_dps;

    return s_yaw_ref_valid;
}

/**
 * @brief 编码器原始值转相对中位角度（°），折叠到 ±180
 */
static float ecd_to_rel_deg(uint16_t ecd, uint16_t center)
{
    int32_t d = (int32_t)ecd - (int32_t)center;

    if (d > 4096)
    {
        d -= 8192;
    }
    else if (d < -4096)
    {
        d += 8192;
    }
    return (float)d / GIM_ECD_PER_DEG;
}

/**
 * @brief 单轴串级控制
 * @note  角度环输出目标角速度，速度环输出 ±30000 电压。
 */
/**
 * @brief yaw 输出限幅
 * @param out 控制量，GM6020 为电压
 * @return 按当前状态限幅后的输出
 */
static int16_t yaw_limit(int16_t out)
{
    float lim = (s_yaw_manual_dps != 0.0f) ? GIM_YAW_MANUAL_MAX_OUT : GIM_YAW_HOLD_MAX_OUT;

    if ((float)out > lim)
    {
        return (int16_t)lim;
    }
    if ((float)out < -lim)
    {
        return (int16_t)-lim;
    }

    return out;
}

static int16_t axis_control(gim_axis_t *ax, const dj_motor_measure_t *m)
{
    uint8_t axis;
    float ang;
    float rpm;
    float ref_rpm;
    float out;
    int16_t send;

    if ((ax == NULL) || (m == NULL) || (ax->pid_angle == NULL) || (ax->pid_speed == NULL))
    {
        return 0;
    }

    axis = ax->index;

    /* 电机掉线：清状态并停止出力 */
    if (!m->online)
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        ax->out_volt = 0;
        return 0;
    }

    /* 第一帧有效反馈用于确定中位 */
    if (!ax->center_ready)
    {
#if GIM_USE_FIXED_CENTER
        ax->center_ecd = (axis == AXIS_YAW) ? GIM_YAW_CENTER_ECD : GIM_PITCH_CENTER_ECD;
#else
        ax->center_ecd = m->ecd;
#endif
#if GIM_USE_IMU_FEEDBACK
        {
            ins_attitude_t att;

            ins_get_attitude(&att);
            ax->center_ins_deg = ((axis == AXIS_YAW) ? att.yaw_total : att.pitch)
                               * GIM_RAD2DEG;
        }
#endif

        ax->center_ready = true;
        /* 中位确定前不输出 */
        ax->target_deg = 0.0f;
        return 0;
    }

    /* 单轴调试时另一轴不出力 */
    if (!axis_active(axis))
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        ax->out_volt = 0;
        return 0;
    }

#if GIM_USE_IMU_FEEDBACK
    {
        ins_attitude_t att;

        ins_get_attitude(&att);

        if (att.valid != 0U)
        {
            float cur_deg = ((axis == AXIS_YAW) ? att.yaw_total : att.pitch) * GIM_RAD2DEG;

            if (!ax->ins_locked)
            {
                /* 首次收敛：以当前位置为基准，避免角度跳变 */
                ax->center_ins_deg = cur_deg;
                ax->ins_locked     = true;
                ax->target_deg     = 0.0f;
                pid_clear(ax->pid_angle);
                pid_clear(ax->pid_speed);
            }

            ang = cur_deg - ax->center_ins_deg;
            rpm = ((axis == AXIS_YAW) ? att.gyro[2] : att.gyro[1])
                * GIM_RAD2DEG / RPM_2_ANGLE_PER_SEC;
        }
        else
        {
            /* IMU 未就绪时退回编码器，保证云台仍可回中 */
            ang = ecd_to_rel_deg(m->ecd, ax->center_ecd);
            rpm = m->speed_rpm_f;
        }
    }
#else
    ang = ecd_to_rel_deg(m->ecd, ax->center_ecd);
    rpm = m->speed_rpm_f;
#endif

    /* 统一到逻辑方向：sign 同时作用于反馈和输出，与底盘一致。
     * 只反输出会造成速度环正反馈，pitch 的 sign 为 -1 时必然发散。 */
    ang *= ax->sign;
    rpm *= ax->sign;

    if (axis == AXIS_YAW)
    {
        s_fdb.yaw_deg       = ang;
        s_fdb.yaw_speed_dps = rpm * RPM_2_ANGLE_PER_SEC;
    }
    else
    {
        s_fdb.pitch_deg       = ang;
        s_fdb.pitch_speed_dps = rpm * RPM_2_ANGLE_PER_SEC;
    }

    if (s_mode == GIMBAL_MODE_RELAX)
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        ax->out_volt = 0;
        return 0;
    }

#if ENABLE_AUX_LAYER
    /* 对接层 yaw 手动优先于锁头：直接走速度环，回中后恢复锁头 */
    if ((axis == AXIS_YAW) && (s_yaw_manual_dps != 0.0f))
    {
        ref_rpm = s_yaw_manual_dps / RPM_2_ANGLE_PER_SEC * s_axis_cfg[axis].gear;
        pid_clear(ax->pid_angle);
        out  = pid_calculate(ax->pid_speed, rpm, ref_rpm);
        send = yaw_limit((int16_t)(out * ax->sign));
        ax->out_volt = send;
        return send;
    }
#endif

#if ENABLE_GIMBAL_BY_SW1
    /* 锁头：yaw 不出力，避免与底盘抢向；使能保持，靠机械摩擦稳住绝对方位。
     * 放在反馈更新之后，保证锁头期间 s_fdb 仍刷新，切回中档时能以当前角为目标 */
    if ((axis == AXIS_YAW) && (s_yaw_lock != 0U))
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        ax->out_volt = 0;
        return 0;
    }
#endif

#if ENABLE_PITCH_OPENLOOP
    if (axis == AXIS_PITCH)
    {
        /* 拨轮回中：按转速反向出力做阻尼刹车，增益低不会自激；
         * 拨轮偏离中位：开环给恒定电流，转向由拨轮方向决定。 */
        if (fabsf(ax->target_dps) < 0.5f)
        {
            if (fabsf(rpm) > PITCH_BRAKE_RPM_MIN)
            {
                out = -rpm * PITCH_BRAKE_KP;

                if (out > PITCH_BRAKE_MAX)
                {
                    out = PITCH_BRAKE_MAX;
                }
                else if (out < -PITCH_BRAKE_MAX)
                {
                    out = -PITCH_BRAKE_MAX;
                }
            }
            else
            {
                out = 0.0f;
            }
        }
        else
        {
            float abs_rpm;

            /* 拨轮偏离中位即按恒定电流输出，只有方向由拨轮决定，
             * 不再按拨杆量做比例调速。 */
            out = (ax->target_dps > 0.0f) ? PITCH_OPENLOOP_CURRENT
                                          : -PITCH_OPENLOOP_CURRENT;

            /* 接近转速上限时线性降流：达到阈值的 DERATE 比例后按比例减小，
             * 到阈值时降到 0。相比硬断流不会在阈值附近反复启停。 */
            abs_rpm = fabsf(rpm);

            if (abs_rpm > (PITCH_OPENLOOP_MAX_RPM * PITCH_OPENLOOP_DERATE))
            {
                float ratio = (PITCH_OPENLOOP_MAX_RPM - abs_rpm)
                            / (PITCH_OPENLOOP_MAX_RPM * (1.0f - PITCH_OPENLOOP_DERATE));

                if (ratio < 0.0f)
                {
                    ratio = 0.0f;
                }

                out *= ratio;
            }
        }

        send = (int16_t)(out * ax->sign);
        ax->out_volt = send;

        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);

        return send;
    }
#endif

    if ((s_mode == GIMBAL_MODE_SPEED) || (axis == AXIS_PITCH))
    {
        /* 回中静止时清积分，避免噪声累积成突加力矩 */
        if ((fabsf(ax->target_dps) < 0.5f) && (fabsf(rpm) < 2.0f))
        {
            pid_clear(ax->pid_speed);
            ax->out_volt = 0;
            return 0;
        }

        /* pitch 走纯速度控制：拨轮直接给输出轴角速度，不依赖角度反馈。
         * 目标换算到转子 rpm，减速比由轴配置决定，直驱为 1。 */
        ref_rpm = ax->target_dps / RPM_2_ANGLE_PER_SEC * s_axis_cfg[axis].gear;
        pid_clear(ax->pid_angle);
    }
    else
    {
        /* HOME / ANGLE：角度外环输出目标角速度 */
        float ref_dps = pid_calculate(ax->pid_angle, ang, ax->target_deg);

        ref_rpm = ref_dps / RPM_2_ANGLE_PER_SEC * s_axis_cfg[axis].gear;
    }

    out = pid_calculate(ax->pid_speed, rpm, ref_rpm);

    if (axis == AXIS_PITCH)
    {
        out += PITCH_GRAVITY_FF;
    }

    send = (int16_t)(out * ax->sign);

    if (axis == AXIS_YAW)
    {
        send = yaw_limit(send);
    }

    ax->out_volt = send;

    return send;
}

static int16_t axis_ctrl_cb(const dj_motor_measure_t *m, void *ctx)
{
    return axis_control((gim_axis_t *)ctx, m);
}

/**
 * @brief 该轴是否允许出力
 */
static bool axis_active(uint8_t axis)
{
#if GIMBAL_DEBUG_AXIS == 1
    if (axis != AXIS_YAW) return false;
#elif GIMBAL_DEBUG_AXIS == 2
    if (axis != AXIS_PITCH) return false;
#endif

#if ENABLE_GIMBAL_BY_SW1
    if (axis == AXIS_YAW)
    {
        return true;    /* yaw 一直使能，锁头时由控制回调输出 0 */
    }
#endif

#if ENABLE_PITCH_BY_WHEEL
    if (axis == AXIS_PITCH)
    {
        return (cmd_get_pitch_request() != 0U);
    }
#endif

    (void)axis;
    return true;
}
