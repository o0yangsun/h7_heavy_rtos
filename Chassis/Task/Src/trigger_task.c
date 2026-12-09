/**
  ******************************************************************************
  * @file    trigger_task.c
  * @brief   拨弹实现，详见 trigger_task.h
  ******************************************************************************
  */

#include "trigger_task.h"
#include "task_common.h"
#include "board_link.h"
#include "log_uart.h"
#include "dj_motor.h"
#include "pid.h"
#include "robot.h"
#include "robot_config.h"
#include "cmsis_os.h"
#include "main.h"

#include <string.h>
#include <math.h>

typedef struct
{
    dj_motor_object_t       *motor;
    pid_obj_t               *pid_angle;
    pid_obj_t               *pid_speed;
    volatile float           target_angle;   /**< 电机轴累计角度目标 */
    volatile int16_t         out;
    volatile trigger_mode_e  mode;
    uint8_t                  synced;         /**< 首次收到反馈后以当前角度为基准 */
} trigger_motor_t;

volatile trigger_diag_t g_trigger_diag;

#if ENABLE_TRIGGER
static trigger_motor_t s_trigger;
#endif

static task_stat_t s_stat;

#if ENABLE_TRIGGER
static void    trigger_init(void);
static int16_t trigger_ctrl_cb(const dj_motor_measure_t *m, void *ctx);
static void    trigger_update_diag(void);
#endif

/* ---------------------------------- 接口 ---------------------------------- */

void trigger_set_mode(trigger_mode_e mode)
{
#if ENABLE_TRIGGER
    if ((mode == TRIGGER_MODE_STOP) && (s_trigger.mode != TRIGGER_MODE_STOP))
    {
        /* 回到停止时以当前角度为目标，避免停在半路后回弹 */
        if (s_trigger.motor != NULL)
        {
            s_trigger.target_angle = s_trigger.motor->measure.total_angle
                                     * TRIGGER_FORWARD_SIGN;
        }

        if (s_trigger.pid_angle != NULL)
        {
            pid_clear(s_trigger.pid_angle);
        }

        if (s_trigger.pid_speed != NULL)
        {
            pid_clear(s_trigger.pid_speed);
        }
    }

    s_trigger.mode = mode;
#else
    (void)mode;
#endif
}

trigger_mode_e trigger_get_mode(void)
{
#if ENABLE_TRIGGER
    return s_trigger.mode;
#else
    return TRIGGER_MODE_STOP;
#endif
}

void trigger_once(void)
{
#if ENABLE_TRIGGER
    float delta;
    float cur_angle;
    float new_target;

    if ((s_trigger.motor == NULL) || (s_trigger.synced == 0U))
    {
        return;
    }

    /* 连发与反转期间不接受单发请求 */
    if ((s_trigger.mode == TRIGGER_MODE_AUTO) || (s_trigger.mode == TRIGGER_MODE_REVERSE))
    {
        return;
    }

    delta      = TRIGGER_SHOT_DEG * TRIGGER_GEAR_RATIO;
    cur_angle  = s_trigger.motor->measure.total_angle * TRIGGER_FORWARD_SIGN;
    new_target = s_trigger.target_angle + delta;

    /* 目标最多领先实际角度两发。误触发或信号抖动时不再继续累加，
     * 避免目标跑远后角度环长时间饱和追击。 */
    if (fabsf(new_target - cur_angle) > (TRIGGER_TARGET_LEAD_SHOTS * delta))
    {
        return;
    }

    s_trigger.target_angle = new_target;
    s_trigger.mode         = TRIGGER_MODE_SINGLE;
#endif
}

#if ENABLE_TRIGGER

/* --------------------------------- 内部实现 -------------------------------- */

/**
 * @brief 注册拨弹电机与角度、速度双环
 */
static void trigger_init(void)
{
    pid_config_t      angle_cfg;
    pid_config_t      speed_cfg;
    dj_motor_config_t mcfg;

    memset(&angle_cfg, 0, sizeof(angle_cfg));
    angle_cfg.Kp            = TRIGGER_ANGLE_KP;
    angle_cfg.MaxOut        = TRIGGER_ANGLE_MAX;
    angle_cfg.Improve       = PID_Integral_Limit;
    angle_cfg.IntegralLimit = 0.0f;

    memset(&speed_cfg, 0, sizeof(speed_cfg));
    speed_cfg.Kp            = TRIGGER_SPEED_KP;
    speed_cfg.Ki            = TRIGGER_SPEED_KI;
    speed_cfg.MaxOut        = TRIGGER_SPEED_MAX;
    speed_cfg.Improve       = PID_Integral_Limit | PID_Derivative_On_Measurement;
    speed_cfg.IntegralLimit = TRIGGER_SPEED_ILIM;

    s_trigger.pid_angle = pid_register(&angle_cfg);
    s_trigger.pid_speed = pid_register(&speed_cfg);
    s_trigger.mode      = TRIGGER_MODE_STOP;
    s_trigger.synced    = 0U;

    memset(&mcfg, 0, sizeof(mcfg));
    mcfg.type    = DJ_MOTOR_M3508;
    mcfg.bus     = TRIGGER_BUS;
    mcfg.id      = TRIGGER_ID;
    mcfg.control = trigger_ctrl_cb;
    mcfg.ctx     = &s_trigger;

    s_trigger.motor = dj_motor_register(&mcfg);

    /* 注册后默认是松开状态，必须显式使能才会下发控制量 */
    if (s_trigger.motor != NULL)
    {
        dj_motor_enable(s_trigger.motor);
    }
}

/**
 * @brief 拨弹控制，在 MotorTask 的 1kHz 上下文里跑
 * @note  单发与停止走角度环定位，连发和反转直接给速度环
 */
static int16_t trigger_ctrl_cb(const dj_motor_measure_t *m, void *ctx)
{
    trigger_motor_t *t = (trigger_motor_t *)ctx;
    float            ang_meas;
    float            rpm_meas;
    float            ref_rpm;
    float            out;

    if ((t == NULL) || (m == NULL) || (t->pid_angle == NULL) || (t->pid_speed == NULL))
    {
        return 0;
    }

    if (!m->online)
    {
        pid_clear(t->pid_angle);
        pid_clear(t->pid_speed);
        t->out = 0;
        return 0;
    }

    /* 反馈转到逻辑方向。sign 若只作用于输出，负值时环路会变成正反馈，
     * 表现为目标越追越远、电机持续加速。 */
    ang_meas = m->total_angle * TRIGGER_FORWARD_SIGN;
    rpm_meas = m->speed_rpm_f * TRIGGER_FORWARD_SIGN;

    /* 首帧以当前角度为基准，避免目标从 0 起算造成猛转 */
    if (t->synced == 0U)
    {
        t->target_angle = ang_meas;
        t->synced       = 1U;
    }

    /* 目标与反馈偏离过远说明状态异常，重置目标止损 */
    if (fabsf(t->target_angle - ang_meas) > TRIGGER_TARGET_LIMIT_DEG)
    {
        t->target_angle = ang_meas;
        pid_clear(t->pid_angle);
        pid_clear(t->pid_speed);
    }

    switch (t->mode)
    {
        case TRIGGER_MODE_AUTO:
            ref_rpm = TRIGGER_AUTO_RPM;
            pid_clear(t->pid_angle);
            break;

        case TRIGGER_MODE_REVERSE:
            ref_rpm = -TRIGGER_AUTO_RPM;
            pid_clear(t->pid_angle);
            break;

        case TRIGGER_MODE_SINGLE:
        case TRIGGER_MODE_STOP:
        default:
            ref_rpm = pid_calculate(t->pid_angle, ang_meas, t->target_angle);
            break;
    }

    out = pid_calculate(t->pid_speed, rpm_meas, ref_rpm);

    t->out = (int16_t)(out * TRIGGER_FORWARD_SIGN);

    return t->out;
}

/** 刷新拨弹诊断 */
static void trigger_update_diag(void)
{
    g_trigger_diag.angle   = (s_trigger.motor != NULL)
                             ? s_trigger.motor->measure.total_angle : 0.0f;
    /* 目标角换算回物理域，便于与实测角度直接对照 */
    g_trigger_diag.target  = s_trigger.target_angle * TRIGGER_FORWARD_SIGN;
    g_trigger_diag.speed_rpm = (s_trigger.motor != NULL)
                               ? s_trigger.motor->measure.speed_rpm_f : 0.0f;
    g_trigger_diag.out     = s_trigger.out;
    g_trigger_diag.mode    = (uint8_t)s_trigger.mode;
    g_trigger_diag.online  = ((s_trigger.motor != NULL)
                              && s_trigger.motor->measure.online) ? 1U : 0U;
}

/**
 * @brief 把 0x1A2 的指令翻译成拨弹动作
 * @note  SINGLE 用序号去重：上板重发同一序号只执行一次，执行后把序号回显在 0x1B4 里
 */
static void trigger_apply_link_cmd(void)
{
    static uint8_t s_last_seq = 0U;
    static uint8_t s_last_cmd = LINK_TRIGGER_IDLE;
    link_shoot_cmd_t cmd;
    uint8_t cmd_now;

    if (link_get_shoot_cmd(&cmd) == 0U)
    {
        /* 链路失效：停转并托住当前位置 */
        if (trigger_get_mode() != TRIGGER_MODE_STOP)
        {
            trigger_set_mode(TRIGGER_MODE_STOP);
        }

        return;
    }

    cmd_now = cmd.trigger_cmd;

    switch (cmd_now)
    {
        case LINK_TRIGGER_SINGLE:
            /* 序号为 0 表示上板未启用序号机制，退回"按通信边沿触发"以兼容旧固件 */
            if (cmd.cmd_seq != 0U)
            {
                if (cmd.cmd_seq != s_last_seq)
                {
                    s_last_seq = cmd.cmd_seq;
                    trigger_once();
                    link_set_ack_seq(s_last_seq);
                }
            }
            else if (s_last_cmd != LINK_TRIGGER_SINGLE)
            {
                trigger_once();
            }
            break;

        case LINK_TRIGGER_AUTO:
            if (trigger_get_mode() != TRIGGER_MODE_AUTO)
            {
                trigger_set_mode(TRIGGER_MODE_AUTO);
            }
            break;

        case LINK_TRIGGER_REVERSE:
            if (trigger_get_mode() != TRIGGER_MODE_REVERSE)
            {
                trigger_set_mode(TRIGGER_MODE_REVERSE);
            }
            break;

        case LINK_TRIGGER_IDLE:
        default:
            if ((trigger_get_mode() == TRIGGER_MODE_AUTO)
                || (trigger_get_mode() == TRIGGER_MODE_REVERSE))
            {
                trigger_set_mode(TRIGGER_MODE_STOP);
            }
            break;
    }

    s_last_cmd = cmd_now;
}

#endif /* ENABLE_TRIGGER */

/* ---------------------------------- 线程 ---------------------------------- */

void StartTriggerTask(void const *argument)
{
    (void)argument;

    memset((void *)&g_trigger_diag, 0, sizeof(g_trigger_diag));
    task_stat_init(&s_stat, TRIGGER_PERIOD_MS);

#if ENABLE_TRIGGER
    trigger_init();

    log_printf("[TRG] ready can%u id%u\r\n", TRIGGER_BUS, TRIGGER_ID);
#else
    log_printf("[TRG] disabled\r\n");
#endif

    for (;;)
    {
        task_stat_begin(&s_stat, HAL_GetTick());

#if ENABLE_TRIGGER
        trigger_apply_link_cmd();
        trigger_update_diag();

        /* 上行：目标角、实测角、转速与模式，上板用于 0x24 上报 */
        link_set_trigger_fb(g_trigger_diag.target, g_trigger_diag.angle,
                            g_trigger_diag.speed_rpm, g_trigger_diag.mode);
#endif

        g_trigger_diag.loop_cnt = s_stat.loop_cnt;

        task_stat_end(&s_stat, HAL_GetTick());
        osDelay(TRIGGER_PERIOD_MS);
    }
}
