/**
  ******************************************************************************
  * @file    trigger_drive.c
  * @brief   下板拨弹驱动实现，详见 trigger_drive.h
  ******************************************************************************
  */

#include "trigger_drive.h"
#include "dj_motor.h"
#include "pid.h"
#include "board_link.h"
#include "board_proto.h"
#include "board_role.h"
#include "robot.h"
#include "robot_config.h"
#include "shoot_task.h"

#include "log_uart.h"

#include <math.h>
#include <string.h>

#if (BOARD_ROLE == BOARD_ROLE_CHASSIS) && ENABLE_BOARD_LINK

#define TRIG_STEP_DEG           (TRIGGER_SHOT_DEG * TRIGGER_GEAR_RATIO)
#define TRIG_PENDING_MAX        2U

#define TRIG_RETRACT_NONE       0U
#define TRIG_RETRACT_REVERSING  1U
#define TRIG_RETRACT_SETTLING   2U

typedef struct
{
    dj_motor_object_t *motor;
    pid_obj_t         *pid_angle;
    pid_obj_t         *pid_speed;
    volatile float     target_angle;    /**< 逻辑域电机轴累计角 */
    volatile int16_t   out;
    volatile uint8_t   mode;            /**< shoot_trigger_mode_e */
    uint8_t            pending;         /**< 尚未执行的发数 */
    uint8_t            seen_seq;
    uint8_t            synced;
    uint8_t            link_lost;       /**< 1 = 上次取指令失败，恢复时需重对齐序号 */
    uint32_t           last_shot_ms;

    volatile uint8_t   fault;           /**< BD_TRIG_F_* */
    volatile int8_t    temp;            /**< 电机温度 ℃ */
    volatile uint8_t   ready;           /**< 1 = 到位可击发 */
    uint32_t           stall_ms;        /**< 堵转起始时刻，0 = 未在堵转 */
    uint32_t           retract_until_ms;/**< 退弹截止时刻 */
    uint32_t           fault_ms;        /**< 故障置位时刻，用于自动恢复 */
    float              target_prev;     /**< 上一周期目标，用于识别目标变化 */
    uint32_t           move_t0;         /**< 目标变化时刻，堵转屏蔽窗口起点 */
    uint32_t           retract_t0;      /**< 自动退弹反转起始时刻 */
    uint32_t           settle_t0;       /**< 退弹到位稳定起始时刻 */
    uint32_t           retry_window_t0; /**< 重试计数窗口起点 */
    uint8_t            retract_state;   /**< 0 = 无，1 = 反转中，2 = 到位稳定中 */
    uint8_t            retract_req;     /**< 堵转回调请求启动自动退弹 */
    uint8_t            retry_count;     /**< 当前窗口内已自动退弹次数 */
    uint8_t            retry_latched;   /**< 超限锁存故障 */
} trig_drive_t;

static trig_drive_t s_trig;

/**
 * @brief 拨弹控制，在 MotorTask 的 1 kHz 上下文里跑
 * @note  单发与停止走角度环定位，连发和反转直接给速度环
 */
static int16_t trig_ctrl_cb(const dj_motor_measure_t *m, void *ctx)
{
    trig_drive_t *t = (trig_drive_t *)ctx;
    float         ang_meas;
    float         rpm_meas;
    float         ref_rpm;
    float         out;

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

    /* sign 同时作用于反馈与输出，只反输出会形成正反馈 */
    ang_meas = m->total_angle * TRIGGER_FORWARD_SIGN;
    rpm_meas = m->speed_rpm_f * TRIGGER_FORWARD_SIGN;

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

    /* 目标变化视为新动作段：重置堵转计时，并打开屏蔽窗口，
     * 避免起步瞬间转速未建立就被计入堵转 */
    if (t->target_angle != t->target_prev)
    {
        t->target_prev = t->target_angle;
        t->stall_ms    = 0U;
        t->move_t0     = HAL_GetTick();
    }

#if ENABLE_TRIGGER_JAM_RETRY
    /* 退弹由 trigger_drive_update 中的位置闭环状态机接管，这里不直接驱动 */
#endif

    switch (t->mode)
    {
        case (uint8_t)TRIGGER_MODE_AUTO:
            ref_rpm = TRIGGER_AUTO_RPM;
            pid_clear(t->pid_angle);
            break;

        case (uint8_t)TRIGGER_MODE_REVERSE:
            /* 旧写法：连续反转，已停用
             * ref_rpm = -(float)TRIGGER_REVERSE_RPM;
             * pid_clear(t->pid_angle);
             * break;
             */
            ref_rpm = pid_calculate(t->pid_angle, ang_meas, t->target_angle);

            /* 退弹限速取连发的一半，单步退到位即停 */
            if (ref_rpm > (float)TRIGGER_REVERSE_RPM)
            {
                ref_rpm = (float)TRIGGER_REVERSE_RPM;
            }
            else if (ref_rpm < -(float)TRIGGER_REVERSE_RPM)
            {
                ref_rpm = -(float)TRIGGER_REVERSE_RPM;
            }
            break;

        default:
            ref_rpm = pid_calculate(t->pid_angle, ang_meas, t->target_angle);
            break;
    }

    out = pid_calculate(t->pid_speed, rpm_meas, ref_rpm);

    /* 退弹限速后速度误差小，速度环出力不足，静止段补一个电流下限。
     * 只在接近静止时生效，转起来后交回速度环，避免超速 */
    if ((t->mode == (uint8_t)TRIGGER_MODE_REVERSE) &&
        (rpm_meas > -(float)TRIGGER_REVERSE_MIN_RPM))
    {
        if ((out < 0.0f) && (out > -(float)TRIGGER_REVERSE_MIN_OUT))
        {
            out = -(float)TRIGGER_REVERSE_MIN_OUT;
        }
    }

    /* 温度保护：到切断温度直接断流，降到恢复温度才解除 */
    t->temp = (int8_t)m->temperature;

    if ((t->fault & BD_TRIG_F_OVERHEAT) != 0U)
    {
        if (m->temperature > SHOOT_TEMP_RECOVER_C)
        {
            pid_clear(t->pid_angle);
            pid_clear(t->pid_speed);
            t->out = 0;
            return 0;
        }

        t->fault &= (uint8_t)~BD_TRIG_F_OVERHEAT;
    }

    if (m->temperature >= SHOOT_TEMP_CUTOFF_C)
    {
        t->fault |= BD_TRIG_F_OVERHEAT;
        t->fault_ms = HAL_GetTick();
        pid_clear(t->pid_angle);
        pid_clear(t->pid_speed);
        t->out = 0;
        return 0;
    }

    if (m->temperature >= SHOOT_TEMP_DERATE_C)
    {
        float span = (float)(SHOOT_TEMP_CUTOFF_C - SHOOT_TEMP_DERATE_C);
        float k    = 1.0f - (((float)m->temperature - (float)SHOOT_TEMP_DERATE_C) / span)
                            * (1.0f - SHOOT_TEMP_DERATE_MIN);

        if (k < SHOOT_TEMP_DERATE_MIN)
        {
            k = SHOOT_TEMP_DERATE_MIN;
        }

        out *= k;
    }

    /* 堵转：未到位且电流大而转速低，持续 TRIGGER_STALL_MS 判卡弹。
     * 到位后的保持电流同样可能超过门限，因此必须同时看位置误差，
     * 否则静止保持会被判成堵转。 */
    if (((t->mode == (uint8_t)TRIGGER_MODE_STOP) ||
         (t->mode == (uint8_t)TRIGGER_MODE_SINGLE)) &&
        ((uint32_t)(HAL_GetTick() - t->move_t0) >= SHOOT_STALL_BLANK_MS) &&
        (fabsf(t->target_angle - ang_meas) > TRIGGER_POS_TOL_DEG) &&
        (fabsf(m->real_current) > (float)TRIGGER_STALL_CURRENT) &&
        (fabsf(rpm_meas) < (float)TRIGGER_STALL_RPM))
    {
        if (t->stall_ms == 0U)
        {
            t->stall_ms = HAL_GetTick();
        }
        else if ((uint32_t)(HAL_GetTick() - t->stall_ms) >= TRIGGER_STALL_MS)
        {
            t->fault    |= BD_TRIG_F_TRIGGER_STALL;
            t->fault_ms  = HAL_GetTick();
            t->stall_ms  = 0U;

#if ENABLE_TRIGGER_JAM_RETRY
            t->retract_req = 1U;
#endif

            pid_clear(t->pid_angle);
            pid_clear(t->pid_speed);
        }
    }
    else
    {
        t->stall_ms = 0U;
    }

    /* 堵转判定成立即断流。只置故障位不切断输出会让电机在卡死状态下
     * 持续满力顶着，电流把温度推高，机械也一直受载。
     * 反转模式不在此列：退弹需要靠它带出被卡住的弹丸。 */
    if (((t->fault & BD_TRIG_F_TRIGGER_STALL) != 0U) &&
        ((t->mode == (uint8_t)TRIGGER_MODE_STOP) ||
         (t->mode == (uint8_t)TRIGGER_MODE_SINGLE)))
    {
        pid_clear(t->pid_angle);
        pid_clear(t->pid_speed);
        t->out = 0;
        return 0;
    }

    t->out = (int16_t)(out * TRIGGER_FORWARD_SIGN);

    return t->out;
}

/**
 * @brief 切换拨弹模式，并在进入角度保持模式时重新对齐目标
 * @note  反转/连发走速度环且清空了角度环。若退出时仍沿用进入前的
 *        target_angle，角度环会把盘拉回原位。
 *        因此从速度模式切回角度模式的瞬间，以当前角度作为新目标。
 */
static void trig_set_mode(uint8_t mode)
{
    uint8_t prev      = s_trig.mode;
    uint8_t prev_hold;
    uint8_t now_hold;

    if (mode == prev)
    {
        return;
    }

    prev_hold = ((prev == (uint8_t)TRIGGER_MODE_STOP) ||
                 (prev == (uint8_t)TRIGGER_MODE_SINGLE)) ? 1U : 0U;
    now_hold  = ((mode == (uint8_t)TRIGGER_MODE_STOP) ||
                 (mode == (uint8_t)TRIGGER_MODE_SINGLE)) ? 1U : 0U;

    /* 只有"之前不保持角度、之后要保持角度"才重对齐；
     * STOP -> SINGLE 保留原目标，单发才能在保持位上继续累加 */
    if ((prev_hold == 0U) && (now_hold != 0U) && (s_trig.motor != NULL))
    {
        s_trig.target_angle = s_trig.motor->measure.total_angle * TRIGGER_FORWARD_SIGN;

        pid_clear(s_trig.pid_angle);
        pid_clear(s_trig.pid_speed);
    }

    /* 反转改为与单发相同的按步定位：每次进入反转退一步，不连续转 */
    if ((mode == (uint8_t)TRIGGER_MODE_REVERSE) &&
        (prev != (uint8_t)TRIGGER_MODE_REVERSE) &&
        (s_trig.motor != NULL) && (s_trig.synced != 0U))
    {
        s_trig.target_angle = s_trig.motor->measure.total_angle * TRIGGER_FORWARD_SIGN
                              - TRIG_STEP_DEG;

        pid_clear(s_trig.pid_angle);
        pid_clear(s_trig.pid_speed);
    }

    s_trig.mode = mode;
}

void trigger_drive_init(void)
{
    dj_motor_config_t mcfg;
    pid_config_t      acfg;
    pid_config_t      scfg;

    memset(&s_trig, 0, sizeof(s_trig));

    acfg = (pid_config_t)INIT_PID_CONFIG(TRIGGER_ANGLE_KP, 0.0f, 0.0f,
                                         TRIGGER_ANGLE_MAX, TRIGGER_ANGLE_MAX,
                                         PID_Derivative_On_Measurement);
    scfg = (pid_config_t)INIT_PID_CONFIG(TRIGGER_SPEED_KP, TRIGGER_SPEED_KI, 0.0f,
                                         TRIGGER_SPEED_ILIM, TRIGGER_SPEED_MAX,
                                         PID_Integral_Limit
                                         | PID_Derivative_On_Measurement);
    s_trig.pid_angle = pid_register(&acfg);
    s_trig.pid_speed = pid_register(&scfg);
    s_trig.mode      = (uint8_t)TRIGGER_MODE_STOP;
    /* 上电首帧先对齐序号：上板的 shot_seq 可能已非 0，
     * 若本板从 0 开始算增量，会把历史发数当成待补发一次打出 */
    s_trig.link_lost = 1U;

    memset(&mcfg, 0, sizeof(mcfg));
    mcfg.type    = DJ_MOTOR_M3508;
    mcfg.bus     = TRIGGER_BUS;
    mcfg.id      = TRIGGER_ID;
    mcfg.control       = trig_ctrl_cb;
    mcfg.ctx           = &s_trig;
    mcfg.overspeed_rpm = TRIGGER_OVERSPEED_RPM;

    s_trig.motor = dj_motor_register(&mcfg);

    if (s_trig.motor != NULL)
    {
        dj_motor_enable(s_trig.motor);
    }

    log_printf("[TRG] drive can%u id%u %s\r\n", TRIGGER_BUS, TRIGGER_ID,
               (s_trig.motor != NULL) ? "ok" : "register FAILED");
}

#if ENABLE_TRIGGER_JAM_RETRY
static void trig_retract_latch(trig_drive_t *t, uint32_t now_ms)
{
    t->retract_state = TRIG_RETRACT_NONE;
    t->retract_req   = 0U;
    t->retry_latched = 1U;
    t->fault        |= BD_TRIG_F_TRIGGER_STALL;
    t->fault_ms      = now_ms;
    t->pending       = 0U;
    trig_set_mode((uint8_t)TRIGGER_MODE_STOP);
    pid_clear(t->pid_angle);
    pid_clear(t->pid_speed);
}
#endif

void trigger_drive_update(void)
{
    bd_cmd_t c;
    uint32_t now_ms = HAL_GetTick();
    float    cur_angle = 0.0f;
    float    new_target;
    uint8_t  synced_now = 0U;
    uint8_t  have_cmd;

    if ((s_trig.motor != NULL) && (s_trig.synced != 0U))
    {
        cur_angle = s_trig.motor->measure.total_angle * TRIGGER_FORWARD_SIGN;
        synced_now = 1U;
    }

    /* 到位指示只在无故障且未处于自动退弹/锁存期间有效 */
    if ((synced_now != 0U) && (s_trig.fault == 0U) &&
        (s_trig.retract_state == TRIG_RETRACT_NONE) &&
        (s_trig.retract_req == 0U) && (s_trig.retry_latched == 0U) &&
        (fabsf(s_trig.target_angle - cur_angle) <= (float)TRIGGER_READY_DEG))
    {
        s_trig.ready = 1U;
    }
    else
    {
        s_trig.ready = 0U;
    }

    have_cmd = (bd_link_get_cmd(&c) != 0U) ? 1U : 0U;
    if (have_cmd == 0U)
    {
        /* 链路失效：停转并丢弃未执行的发数 */
        trig_set_mode((uint8_t)TRIGGER_MODE_STOP);
        s_trig.pending = 0U;
#if ENABLE_TRIGGER_JAM_RETRY
        s_trig.retract_req   = 0U;
        s_trig.retract_state = TRIG_RETRACT_NONE;
        s_trig.retry_latched = 0U;
#endif
        s_trig.link_lost = 1U;
        return;
    }

    /* 链路恢复时对端可能刚重启，shot_seq 已从 0 重新计数。
     * 若沿用旧的 seen_seq，增量会算成负数，前若干次击发被静默吞掉。 */
    if (s_trig.link_lost != 0U)
    {
        s_trig.link_lost = 0U;
        s_trig.seen_seq  = c.shot_seq;
    }

#if ENABLE_TRIGGER_JAM_RETRY
    /* 退弹期间忽略上板的模式/使能覆盖，避免反转被 STOP 打断 */
    if (s_trig.retry_latched != 0U)
    {
        s_trig.pending = 0U;
        trig_set_mode((uint8_t)TRIGGER_MODE_STOP);
        if ((uint32_t)(now_ms - s_trig.fault_ms) >= TRIGGER_RETRY_LOCK_MS)
        {
            s_trig.retry_latched   = 0U;
            s_trig.retry_count     = 0U;
            s_trig.retry_window_t0 = 0U;
            s_trig.fault &= (uint8_t)~BD_TRIG_F_TRIGGER_STALL;
            if (synced_now != 0U)
            {
                s_trig.target_angle = cur_angle;
            }
            s_trig.seen_seq = c.shot_seq;
            pid_clear(s_trig.pid_angle);
            pid_clear(s_trig.pid_speed);
        }
        return;
    }

    if ((s_trig.retract_req != 0U) && (s_trig.retract_state == TRIG_RETRACT_NONE))
    {
        s_trig.retract_req = 0U;
        s_trig.pending     = 0U;
        s_trig.seen_seq    = c.shot_seq;

        if ((s_trig.retry_count == 0U) ||
            ((uint32_t)(now_ms - s_trig.retry_window_t0) >= TRIGGER_RETRY_WINDOW_MS))
        {
            s_trig.retry_count     = 0U;
            s_trig.retry_window_t0 = now_ms;
        }

        if ((s_trig.retry_count >= TRIGGER_RETRY_MAX) || (synced_now == 0U))
        {
            trig_retract_latch(&s_trig, now_ms);
            return;
        }

        s_trig.retry_count++;
        s_trig.retract_state = TRIG_RETRACT_REVERSING;
        s_trig.retract_t0    = now_ms;
        s_trig.settle_t0     = 0U;
        trig_set_mode((uint8_t)TRIGGER_MODE_REVERSE);
        s_trig.target_angle  = cur_angle - TRIG_STEP_DEG;
        s_trig.target_prev   = s_trig.target_angle;
        s_trig.stall_ms      = 0U;
        s_trig.move_t0       = now_ms;
        pid_clear(s_trig.pid_angle);
        pid_clear(s_trig.pid_speed);
        return;
    }

    if (s_trig.retract_state == TRIG_RETRACT_REVERSING)
    {
        s_trig.pending = 0U;
        if (synced_now == 0U)
        {
            trig_retract_latch(&s_trig, now_ms);
            return;
        }
        if (fabsf(s_trig.target_angle - cur_angle) <= (float)TRIGGER_READY_DEG)
        {
            /* 已退回一个蛋位：回保持模式，等稳定后清故障 */
            trig_set_mode((uint8_t)TRIGGER_MODE_STOP);
            s_trig.target_angle  = cur_angle;
            s_trig.target_prev   = cur_angle;
            s_trig.retract_state = TRIG_RETRACT_SETTLING;
            s_trig.settle_t0     = now_ms;
            pid_clear(s_trig.pid_angle);
            pid_clear(s_trig.pid_speed);
        }
        else if ((uint32_t)(now_ms - s_trig.retract_t0) >= TRIGGER_RETRACT_TIMEOUT_MS)
        {
            trig_retract_latch(&s_trig, now_ms);
        }
        return;
    }

    if (s_trig.retract_state == TRIG_RETRACT_SETTLING)
    {
        s_trig.pending = 0U;
        if ((uint32_t)(now_ms - s_trig.settle_t0) >= TRIGGER_RETRACT_SETTLE_MS)
        {
            s_trig.retract_state = TRIG_RETRACT_NONE;
            s_trig.fault &= (uint8_t)~BD_TRIG_F_TRIGGER_STALL;
            if (synced_now != 0U)
            {
                s_trig.target_angle = cur_angle;
            }
            s_trig.seen_seq = c.shot_seq;
            pid_clear(s_trig.pid_angle);
            pid_clear(s_trig.pid_speed);
        }
        return;
    }
#else
    if (((s_trig.fault & BD_TRIG_F_TRIGGER_STALL) != 0U) &&
        ((uint32_t)(now_ms - s_trig.fault_ms) >= SHOOT_FAULT_RECOVER_MS))
    {
        s_trig.fault &= (uint8_t)~BD_TRIG_F_TRIGGER_STALL;
        if (synced_now != 0U)
        {
            s_trig.target_angle = cur_angle;
            pid_clear(s_trig.pid_angle);
            pid_clear(s_trig.pid_speed);
        }
    }
#endif

    if ((c.flags & BD_CMD_F_TRIGGER_EN) == 0U)
    {
        trig_set_mode((uint8_t)TRIGGER_MODE_STOP);
        s_trig.pending = 0U;
        return;
    }

    trig_set_mode((c.trigger_mode <= (uint8_t)TRIGGER_MODE_REVERSE)
                  ? c.trigger_mode
                  : (uint8_t)TRIGGER_MODE_STOP);

    /* 发数按序号增量补执行：seq 单调递增，丢弃一帧也能在下帧补上。
     * 增量超过上限时截断是有意为之——宁可少发，不可因丢帧恢复而连发。 */
    {
        int8_t d = (int8_t)(c.shot_seq - s_trig.seen_seq);

        if (d > 0)
        {
            s_trig.seen_seq = c.shot_seq;
            s_trig.pending  = (uint8_t)(s_trig.pending + (uint8_t)d);
            if (s_trig.pending > TRIG_PENDING_MAX)
            {
                s_trig.pending = TRIG_PENDING_MAX;
            }
        }
    }

    /* 连发与反转期间不执行单发，避免两种目标互相打架 */
    if ((s_trig.mode == (uint8_t)TRIGGER_MODE_AUTO) ||
        (s_trig.mode == (uint8_t)TRIGGER_MODE_REVERSE))
    {
        s_trig.pending = 0U;
        return;
    }

    if ((s_trig.pending == 0U) || (synced_now == 0U))
    {
        return;
    }

    if ((now_ms - s_trig.last_shot_ms) < TRIGGER_MIN_INTERVAL_MS)
    {
        return;
    }

    new_target = s_trig.target_angle + TRIG_STEP_DEG;

    /* 目标最多领先两发，避免误触发后长时间饱和追击 */
    if (fabsf(new_target - cur_angle) > (TRIGGER_TARGET_LEAD_SHOTS * TRIG_STEP_DEG))
    {
        return;
    }

    s_trig.target_angle = new_target;
    s_trig.pending--;
    s_trig.last_shot_ms = now_ms;
}

uint8_t trigger_drive_get_mode(void)
{
    return s_trig.mode;
}

float trigger_drive_get_target(void)
{
    return s_trig.target_angle * TRIGGER_FORWARD_SIGN;
}

float trigger_drive_get_angle(void)
{
    if (s_trig.motor == NULL)
    {
        return 0.0f;
    }

    return s_trig.motor->measure.total_angle;
}

uint8_t trigger_drive_get_fault(void)
{
    return s_trig.fault;
}

int8_t trigger_drive_get_temp(void)
{
    return s_trig.temp;
}

uint8_t trigger_drive_get_ready(void)
{
    return s_trig.ready;
}

#else /* 非下板或链路关闭 */

void trigger_drive_init(void) {}
void trigger_drive_update(void) {}
uint8_t trigger_drive_get_mode(void) { return 0U; }
float trigger_drive_get_target(void) { return 0.0f; }
float trigger_drive_get_angle(void) { return 0.0f; }
uint8_t trigger_drive_get_fault(void) { return 0U; }
int8_t trigger_drive_get_temp(void) { return 0; }
uint8_t trigger_drive_get_ready(void) { return 0U; }

#endif
