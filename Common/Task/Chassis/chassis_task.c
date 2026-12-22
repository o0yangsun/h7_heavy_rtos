/**
  ******************************************************************************
  * @file    chassis_task.c
  * @brief   底盘任务实现，详见 chassis_task.h
  ******************************************************************************
  */

#include "chassis_task.h"
#include "dj_motor.h"
#include "pid.h"
#include "log_uart.h"
#include "cmd_task.h"
#include "power_task.h"
#include "board_role.h"
#include "board_proto.h"
#include "yaw_drive.h"
#include "trigger_drive.h"
#include "ins_task.h"
#include "robot.h"
#include "robot_config.h"
#include "user_lib.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

/* --------------------------------- 内部状态 -------------------------------- */

typedef struct
{
    dj_motor_object_t *motor;
    pid_obj_t         *pid_speed;
    volatile float     ref_rpm;
    volatile float     act_rpm;
    volatile int16_t   out;
    float              sign;
    float              ref_prev;      /**< 上周期目标绝对值，用于检测从 0 起步 */
    uint32_t           launch_tick;   /**< 起步时刻 ms */
    uint8_t            launching;     /**< 1 = 软启动进行中 */
    bool               dock_integrating; /**< 上周期是否允许精细对接轮速积分 */
    float              out_last;      /**< 上周期输出，用于斜率限制 */
    float              dock_ff;       /**< 精细对接当前转矩前馈，轮速坐标系 */
} chs_wheel_t;

static chs_wheel_t            s_wheel[CHS_WHEEL_NUM];
static volatile chassis_mode_e s_mode = CHASSIS_MODE_NORMAL;
static volatile float         s_cmd_vx = 0.0f;
static volatile float         s_cmd_vy = 0.0f;
static volatile float         s_cmd_vw = 0.0f;
static chassis_fdb_t          s_fdb;
static volatile uint8_t       s_bench_stage = 0U;
static volatile uint8_t       s_aux_layer = 0U;
static volatile uint8_t       s_dock_active = 0U;  /* 与四轮目标一起交给 MotorTask */
static volatile bool          s_dock_centered;      /* 平移回中，独立于航向修正 */
static volatile float         s_dock_x_share;       /* 横移占比，0 前后，1 左右 */
static volatile float         s_dock_slowest;       /* 横移最慢轮实际/目标转速 */
static bool                   s_dock_yaw_blocked;
static float                  s_yaw_hold_i = 0.0f;
static uint8_t                s_aux_prev = 0U;
static float                  s_head_ref = 0.0f;
static uint8_t                s_head_ref_valid = 0U;
static float                  s_heading = 0.0f;   /* 轮速里程计航向，rad */
static uint32_t               s_head_settle_t0 = 0U;
static float                  s_head_i = 0.0f;

/* 四轮 ID、安装方向、运动学系数，顺序 ID1~ID4 */
static const chs_wheel_cfg_t  s_wheel_cfg[CHS_WHEEL_NUM] = CHS_WHEEL_CFG;

/* ------------------------------- 内部函数声明 ------------------------------ */

static void  chassis_motor_init(void);
static void  chassis_kin_selfcheck(void);
static void  chassis_update_fdb(void);
static void  mecanum_calc(float vx, float vy, float vw, float *out_rpm);
static void  mecanum_odom(const float *rpm, float *vx, float *vy, float *vw);
static int16_t wheel_ctrl_cb(const dj_motor_measure_t *m, void *ctx);

/* ---------------------------------- 接口 ---------------------------------- */

void chassis_set_cmd(float vx, float vy, float vw)
{
    s_cmd_vx = float_constrain(vx, -CHS_MAX_VX, CHS_MAX_VX);
    s_cmd_vy = float_constrain(vy, -CHS_MAX_VY, CHS_MAX_VY);
    s_cmd_vw = float_constrain(vw, -CHS_MAX_VW, CHS_MAX_VW);
}

void chassis_set_mode(chassis_mode_e mode)
{
    s_mode = mode;
}

static void chassis_update_fdb(void)
{
    uint8_t i;

    s_fdb.mode   = s_mode;
    s_fdb.vx_cmd = s_cmd_vx;
    s_fdb.vy_cmd = s_cmd_vy;
    s_fdb.vw_cmd = s_cmd_vw;

    for (i = 0; i < CHS_WHEEL_NUM; i++)
    {
        s_fdb.rpm_ref[i] = s_wheel[i].ref_rpm;
        s_fdb.rpm_act[i] = s_wheel[i].act_rpm;
        s_fdb.out[i]     = s_wheel[i].out;
    }
}

/**
 * @brief 用四个底盘电机的输出与转速估算总功率
 * @return 估算功率 W，模型 P = Kt·I·ω + k1·ω² + k2·I² + C
 * @note  参数集中在 robot.h 的 CHS_PWR_*，取自 3508 经验值，可用超电实测对照标定
 */
float chassis_power_estimate(void)
{
    float   p = 0.0f;
    uint8_t i;

    for (i = 0U; i < CHS_WHEEL_NUM; i++)
    {
        dj_motor_object_t *m = s_wheel[i].motor;

        if ((m == NULL) || (m->measure.online == 0U))
        {
            continue;
        }

        {
            float w  = fabsf((float)m->measure.speed_rpm_f);
            float il = fabsf((float)s_wheel[i].out);

            p += CHS_PWR_KT_RAW * il * w
               + CHS_PWR_K1 * w * w
               + CHS_PWR_K2 * il * il
               + CHS_PWR_C;
        }
    }

    return p;
}

/**
 * @brief 读反馈快照
 * @note  只做拷贝，不重建快照。s_fdb 由 ChassisTask 每 1 ms 更新一次；
 *        外部模块（链路线程等）再触发重建会造成同一毫秒内双写。
 */
void chassis_get_fdb(chassis_fdb_t *out)
{
    if (out == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    *out = s_fdb;
    taskEXIT_CRITICAL();
}

#if ENABLE_CHS_YAW_HOLD
/* 精细对接只在平移期间保持本次起步的 IMU 航向。不累积轮速里程计误差。 */
static float dock_yaw_correction(float vx, float vy, const ins_attitude_t *att)
{
    if (vx == 0.0f && vy == 0.0f)
    {
        s_dock_yaw_blocked = false;
        s_head_ref_valid = 0U;
        return 0.0f;
    }
    if (!att->valid || s_dock_yaw_blocked)
    {
        s_head_ref_valid = 0U;
        return 0.0f;
    }
    if (!s_head_ref_valid)
    {
        s_head_ref = att->yaw;
        s_head_ref_valid = 1U;
    }

    float angle = att->yaw - s_head_ref;
    if (angle > PI)  { angle -= 2.0f * PI; }
    if (angle < -PI) { angle += 2.0f * PI; }
    if (fabsf(vx) > fabsf(vy) && fabsf(angle) >= CHS_DOCK_YAW_STOP)
    {
        s_dock_yaw_blocked = true;
        return 0.0f;
    }
    float rate = att->gyro[2];
    angle -= float_constrain(angle, -CHS_DOCK_HEADING_DEAD, CHS_DOCK_HEADING_DEAD);
    rate -= float_constrain(rate, -CHS_YAW_HOLD_DEADZONE, CHS_YAW_HOLD_DEADZONE);

    /* 与底盘实测 gyro_z 符号一致。按逆解力臂将速度预算转成角速度。 */
    float limit = CHS_DOCK_YAW_RATIO * sqrtf(vx * vx + vy * vy)
                  / (CHS_LENGTH_A + CHS_LENGTH_B);
    limit = float_constrain(limit, 0.0f, CHS_DOCK_YAW_MAX);
    float correction = -CHS_YAW_HOLD_SIGN * (CHS_DOCK_HEADING_KP * angle
                                            + CHS_DOCK_RATE_KP * rate);
    return float_constrain(correction, -limit, limit);
}
#endif

/* 只在横移为主且各轮都有明确目标时比较进度。按各轮自己的目标归一化，
 * 使航向修正或斜向指令造成的正常轮速差不被当成打滑。 */
static float dock_slowest_ratio(float vx, float vy, const float *rpm, const float *act)
{
    float slowest = 1.0f;
    if (fabsf(vx) <= 2.0f * fabsf(vy))
    {
        return slowest;
    }
    for (uint8_t i = 0; i < CHS_WHEEL_NUM; ++i)
    {
        if (fabsf(rpm[i]) <= 0.5f)
        {
            return 1.0f;
        }
        slowest = float_constrain(act[i] / rpm[i], 0.0f, slowest);
    }
    return slowest;
}

/* --------------------------------- 任务入口 -------------------------------- */

/**
 * @brief ChassisTask 入口（覆盖 CubeMX 生成的 weak 版本）
 * @note  1kHz。速度环在 MotorTask 的 1kHz 回调里算，这里只做解算、模式、打印。
 */
void StartChassisTask(void const *argument)
{
#if ENABLE_DIAG_CHASSIS
    uint32_t last_print = 0;
#endif
    uint8_t  i;
#if ENABLE_CHASSIS_BENCH
    uint32_t bench_t0 = 0;
#endif

    (void)argument;

    for (i = 0; i < CHS_WHEEL_NUM; i++)
    {
        memset(&s_wheel[i], 0, sizeof(s_wheel[i]));
        s_wheel[i].sign = s_wheel_cfg[i].sign;
    }

    chassis_motor_init();
    chassis_kin_selfcheck();

    {
        uint8_t ok = 1U;

        for (i = 0; i < CHS_WHEEL_NUM; i++)
        {
            if (s_wheel[i].motor == NULL)
            {
                ok = 0U;
            }
        }
        log_printf("[CHS] %s, can%u id1~4, bench=%d cmd_src=%s\r\n",
                   ok ? "motors ready" : "register FAILED",
                   CAN_CHASSIS, (int)ENABLE_CHASSIS_BENCH,
                   CHASSIS_CMD_FROM_CMD_TASK ? "CmdTask" : "manual");
    }

#if ENABLE_CHASSIS_BENCH
    bench_t0 = HAL_GetTick();
#endif

#if (BOARD_ROLE == BOARD_ROLE_CHASSIS)
    /* 本板所有执行器统一在此注册，MotorTask 通过 dj_motor 回调驱动 */
    yaw_drive_init();
    trigger_drive_init();
#endif

    for (;;)
    {
#if ENABLE_CHASSIS_BENCH || ENABLE_DIAG_CHASSIS
        uint32_t now = HAL_GetTick();
#endif
        float vx = 0.0f;
        float vy = 0.0f;
        float vw = 0.0f;
        uint8_t bench_stage = 0U;
        bool  direct = false;

        s_bench_stage = 0U;

#if (BOARD_ROLE == BOARD_ROLE_CHASSIS)
        /* 先刷新链路参考，控制回调本周期即可用到最新值 */
        yaw_drive_update();
        trigger_drive_update();
#endif

        /* 从 CmdTask 取指令；遥控掉线时锁死，主动失能时放开 */
#if CHASSIS_CMD_FROM_CMD_TASK
        {
            cmd_chassis_t c;

            cmd_get_chassis(&c);
            s_aux_layer = c.aux_layer;
            if (s_aux_layer != BD_AUX_DOCK)
            {
                s_dock_yaw_blocked = false;
            }

            if ((s_aux_prev != s_aux_layer) && (s_aux_layer != 0U))
            {
                /* 两个对接挡位的航向基准来源不同，互切时也需重新捕获。 */
                s_yaw_hold_i    = 0.0f;
                s_head_i        = 0.0f;
                s_heading       = 0.0f;
                s_head_ref_valid = 0U;
                s_head_settle_t0 = HAL_GetTick();
            }
            s_aux_prev = s_aux_layer;

            if (c.online == 0U)
            {
                /* 上电未接管：速度环目标 0 但保持出力，外力转不动轮子 */
                s_mode   = CHASSIS_MODE_STOP;
                s_cmd_vx = 0.0f;
                s_cmd_vy = 0.0f;
                s_cmd_vw = 0.0f;
            }
            else if (c.mode == CMD_MODE_RELAX)
            {
                /* 操作手主动失能：清零积分，轮子可以自由转动 */
                s_mode   = CHASSIS_MODE_RELAX;
                s_cmd_vx = 0.0f;
                s_cmd_vy = 0.0f;
                s_cmd_vw = 0.0f;
            }
            else
            {
                /* 功率限幅移到电流层（见 wheel_ctrl_cb），这里保留原始指令，
                 * 避免"目标速度被调低"带来的响应迟滞 */
                s_mode   = CHASSIS_MODE_NORMAL;
                s_cmd_vx = c.vx;
                s_cmd_vy = c.vy;
                s_cmd_vw = c.vw;
            }
        }
#endif

        /* 按模式生成速度指令 */
        switch (s_mode)
        {
            case CHASSIS_MODE_RELAX:
                s_dock_active = 0U;
                for (i = 0; i < CHS_WHEEL_NUM; i++)
                {
                    s_wheel[i].ref_rpm = 0.0f;
                    dj_motor_relax(s_wheel[i].motor);
                    /* 失能后 MotorTask 不再调用该轮回调。 */
                    s_wheel[i].dock_ff = 0.0f;
                    s_wheel[i].dock_integrating = false;
                }
                break;

            case CHASSIS_MODE_STOP:
                s_dock_active = 0U;
                for (i = 0; i < CHS_WHEEL_NUM; i++)
                {
                    s_wheel[i].ref_rpm = 0.0f;
                    dj_motor_enable(s_wheel[i].motor);
                }
                break;

            case CHASSIS_MODE_NORMAL:
            default:
                vx = s_cmd_vx;
                vy = s_cmd_vy;
                vw = s_cmd_vw;

#if ENABLE_CHASSIS_BENCH
                /* 台架序列：等待电调就绪后按 1~7 阶段循环 */
                {
                    uint32_t elapsed = now - bench_t0;

                    if (elapsed < CHS_BENCH_START_DELAY_MS)
                    {
                        bench_stage = 0U;       /* 0 = 全停，等上电稳定 */
                    }
                    else
                    {
                        bench_stage = (uint8_t)(((elapsed - CHS_BENCH_START_DELAY_MS)
                                                 / CHS_BENCH_STAGE_MS) % 7U + 1U);
                    }
                }

                if ((bench_stage >= 1U) && (bench_stage <= 4U))
                {
                    /* 单轮阶跃，其余轮锁 0 */
                    direct = true;
                    for (i = 0; i < CHS_WHEEL_NUM; i++)
                    {
                        s_wheel[i].ref_rpm = (i == (bench_stage - 1U))
                                             ? CHS_BENCH_WHEEL_RPM : 0.0f;
                    }
                }
                else if (bench_stage == 5U)
                {
                    vx = 600.0f;  vy = 0.0f;    vw = 0.0f;
                }
                else if (bench_stage == 6U)
                {
                    vx = 0.0f;    vy = 600.0f;  vw = 0.0f;
                }
                else if (bench_stage == 7U)
                {
                    vx = 0.0f;    vy = 0.0f;    vw = 1.5f;
                }
                else
                {
                    vx = 0.0f;    vy = 0.0f;    vw = 0.0f;
                }
#endif

                for (i = 0; i < CHS_WHEEL_NUM; i++)
                {
                    dj_motor_enable(s_wheel[i].motor);
                }

                if (!direct)
                {
                    float rpm[CHS_WHEEL_NUM];
                    bool docking = !ENABLE_CHASSIS_BENCH && s_aux_layer == BD_AUX_DOCK;

#if ENABLE_CHS_YAW_HOLD
                    if (s_aux_layer != 0U)
                    {
                        ins_attitude_t att;

                        ins_get_attitude(&att);
                        if (docking)
                        {
                            vw += dock_yaw_correction(vx, vy, &att);
                            if (s_dock_yaw_blocked)
                            {
                                vx = vy = vw = 0.0f;
                            }
                        }
                        else if (att.valid != 0U)
                        {
                            float w   = att.gyro[2] * CHS_YAW_HOLD_SIGN;
                            float err = 0.0f - w;
                            float vw_hold;

                            if (fabsf(att.gyro[2]) < CHS_YAW_HOLD_DEADZONE)
                            {
                                /* 速率死区内不纠正并泄积分，避免静摩擦极限环 */
                                s_yaw_hold_i *= 0.995f;
                                vw_hold = 0.0f;
                            }
                            else
                            {
                                s_yaw_hold_i += CHS_YAW_HOLD_KI * err * 0.001f;
                                s_yaw_hold_i = float_constrain(s_yaw_hold_i,
                                                               -CHS_YAW_HOLD_IMAX,
                                                               CHS_YAW_HOLD_IMAX);
                                vw_hold = CHS_YAW_HOLD_KP * err + s_yaw_hold_i;
                            }

                            /* 航向基准保持：进层静置后抓一次基准，之后把偏角拉回 */
                            if (s_head_ref_valid == 0U)
                            {
                                if (((uint32_t)(HAL_GetTick() - s_head_settle_t0)
                                     >= CHS_HEAD_HOLD_SETTLE_MS) &&
                                    (fabsf(att.gyro[2]) < CHS_HEAD_HOLD_STILL_RAD_S))
                                {
                                    s_head_ref       = s_heading;
                                    s_head_ref_valid = 1U;
                                }
                            }
                            else
                            {
                                float derr = s_heading - s_head_ref;

                                while (derr > 3.14159265f)
                                {
                                    derr -= 6.2831853f;
                                }
                                while (derr < -3.14159265f)
                                {
                                    derr += 6.2831853f;
                                }

                                if (fabsf(derr) < CHS_HEAD_HOLD_DEADZONE)
                                {
                                    /* 死区内不纠正并泄积分，避免静摩擦极限环 */
                                    s_head_i *= 0.995f;
                                }
                                else
                                {
                                    s_head_i += CHS_HEAD_HOLD_KI * derr * 0.001f;
                                    s_head_i = float_constrain(s_head_i,
                                                               -CHS_HEAD_HOLD_IMAX,
                                                               CHS_HEAD_HOLD_IMAX);

                                    /* 轮速里程计 vw 与 gyro 反号，航向项取负 */
                                    vw_hold -= float_constrain(CHS_HEAD_HOLD_KP * derr + s_head_i,
                                                               -CHS_HEAD_HOLD_MAX,
                                                               CHS_HEAD_HOLD_MAX);
                                }
                            }

                            vw += float_constrain(vw_hold,
                                                  -CHS_YAW_HOLD_VW_MAX,
                                                  CHS_YAW_HOLD_VW_MAX);
                        }
                    }
                    else
                    {
                        s_yaw_hold_i     = 0.0f;
                        s_head_i         = 0.0f;
                        s_head_ref_valid = 0U;
                    }
#endif

                    mecanum_calc(vx, vy, vw, rpm);
                    float x_share = 0.0f;
                    float slowest = 1.0f;
                    if (docking && (vx != 0.0f || vy != 0.0f))
                    {
                        x_share = vx * vx / (vx * vx + vy * vy);
                        slowest = dock_slowest_ratio(vx, vy, rpm, s_fdb.rpm_act);
                    }
                    taskENTER_CRITICAL();
                    s_dock_active = docking;
                    s_dock_centered = (vx == 0.0f) && (vy == 0.0f);
                    s_dock_x_share = x_share;
                    s_dock_slowest = slowest;
                    for (i = 0; i < CHS_WHEEL_NUM; i++)
                    {
                        s_wheel[i].ref_rpm = rpm[i];
                    }
                    taskEXIT_CRITICAL();
                    s_fdb.vx_cmd = vx;
                    s_fdb.vy_cmd = vy;
                    s_fdb.vw_cmd = vw;
                }
                break;
        }

        s_bench_stage = bench_stage;

        /* 由轮速反算实际速度，并刷新在线掩码 */
        {
            float act[CHS_WHEEL_NUM];
            uint8_t mask = 0U;

            for (i = 0; i < CHS_WHEEL_NUM; i++)
            {
                act[i] = s_wheel[i].act_rpm;
                if ((s_wheel[i].motor != NULL) && s_wheel[i].motor->measure.online)
                {
                    mask |= (uint8_t)(1U << i);
                }
            }

            mecanum_odom(act, &s_fdb.vx_act, &s_fdb.vy_act, &s_fdb.vw_act);
            s_fdb.online_mask = mask;

            /* 轮速里程计航向积分（替代 IMU yaw_total，避免零偏吸收导致慢漂） */
            s_heading += s_fdb.vw_act * 0.001f;
            if (s_heading > 3.14159265f)  { s_heading -= 6.2831853f; }
            if (s_heading < -3.14159265f) { s_heading += 6.2831853f; }
        }

        chassis_update_fdb();

#if ENABLE_DIAG_CHASSIS
        if ((uint32_t)(now - last_print) >= 500U)
        {
            last_print = now;
            log_printf("[CHS] st=%u md=%d on=%uX vx=%d vy=%d vw=%.2f "
                       "ref=%d/%d/%d/%d act=%d/%d/%d/%d\r\n",
                       bench_stage, (int)s_mode, s_fdb.online_mask,
                       (int)s_fdb.vx_cmd, (int)s_fdb.vy_cmd, s_fdb.vw_cmd,
                       (int)s_wheel[0].ref_rpm, (int)s_wheel[1].ref_rpm,
                       (int)s_wheel[2].ref_rpm, (int)s_wheel[3].ref_rpm,
                       (int)s_wheel[0].act_rpm, (int)s_wheel[1].act_rpm,
                       (int)s_wheel[2].act_rpm, (int)s_wheel[3].act_rpm);
        }
#endif

        osDelay(1);
    }
}

/* ------------------------------- 初始化与解算 ------------------------------ */

static void chassis_motor_init(void)
{
    uint8_t i;

    for (i = 0; i < CHS_WHEEL_NUM; i++)
    {
        /* 每个轮子独立一个 PID 实例 */
        pid_config_t cfg = (pid_config_t)INIT_PID_CONFIG(
            CHS_SPEED_KP, CHS_SPEED_KI, CHS_SPEED_KD,
            CHS_SPEED_MAX, CHS_SPEED_MAX,
            PID_Trapezoid_Intergral | PID_Integral_Limit
            | PID_Derivative_On_Measurement | PID_DerivativeFilter);

        cfg.Derivative_LPF_RC = CHS_SPEED_D_LPF_RC;

        dj_motor_config_t mcfg;

        s_wheel[i].pid_speed = pid_register(&cfg);

        memset(&mcfg, 0, sizeof(mcfg));
        mcfg.type    = DJ_MOTOR_M3508;
        mcfg.load    = DJ_LOAD_WHEEL;
        mcfg.bus     = CAN_CHASSIS;
        mcfg.id      = s_wheel_cfg[i].id;
        mcfg.control       = wheel_ctrl_cb;
        mcfg.ctx           = &s_wheel[i];
        mcfg.overspeed_rpm = WHEEL_OVERSPEED_RPM;
        s_wheel[i].motor = dj_motor_register(&mcfg);
    }
}

/**
 * @brief 底盘逆解
 * @param vx mm/s  vy mm/s  vw rad/s
 * @param out_rpm 4 个电机目标转速（rpm）
 *
 * 轮序：0 左前，1 右前，2 右后，3 左后
 * S = LENGTH_A + LENGTH_B，乘 60*19/周长 换算为 rpm。
 * 任一目标转速超过 CHS_MAX_WHEEL_RPM 时四轮等比缩放，保持合成方向不变。
 */
static void mecanum_calc(float vx, float vy, float vw, float *out_rpm)
{
    const float s = CHS_LENGTH_A + CHS_LENGTH_B;
    const float k = 60.0f / (CHS_WHEEL_PERIMETER * CHS_GEAR_RATIO);
    float peak = 0.0f;
    uint8_t i;

    for (i = 0; i < CHS_WHEEL_NUM; i++)
    {
        float rpm = (vx * s_wheel_cfg[i].kx
                   + vy * s_wheel_cfg[i].ky
                   + vw * s * s_wheel_cfg[i].kw) * k;
        float mag = (rpm < 0.0f) ? -rpm : rpm;

        out_rpm[i] = rpm;

        if (mag > peak)
        {
            peak = mag;
        }
    }

    if (peak > CHS_MAX_WHEEL_RPM)
    {
        const float gain = CHS_MAX_WHEEL_RPM / peak;

        for (i = 0; i < CHS_WHEEL_NUM; i++)
        {
            out_rpm[i] *= gain;
        }
    }
}

/**
 * @brief 底盘正解（轮速 -> 底盘速度）
 */
static void mecanum_odom(const float *rpm, float *vx, float *vy, float *vw)
{
    const float s = CHS_LENGTH_A + CHS_LENGTH_B;
    const float k = (CHS_WHEEL_PERIMETER * CHS_GEAR_RATIO) / 60.0f;
    float sx = 0.0f;
    float sy = 0.0f;
    float sw = 0.0f;
    uint8_t i;

    for (i = 0; i < CHS_WHEEL_NUM; i++)
    {
        sx += rpm[i] * s_wheel_cfg[i].kx;
        sy += rpm[i] * s_wheel_cfg[i].ky;
        sw += rpm[i] * s_wheel_cfg[i].kw;
    }

    *vx = sx * 0.25f * k;
    *vy = sy * 0.25f * k;
    *vw = sw * 0.25f * k / s;
}

/**
 * @brief 解算自检，上电时执行一次
 * @note  逆解->正解应还原输入；满杆输入必须被缩放到 CHS_MAX_WHEEL_RPM
 */
static void chassis_kin_selfcheck(void)
{
    const float vx = 500.0f;
    const float vy = 200.0f;
    const float vw = 0.5f;
    const float tol_v = 1.0f;
    const float tol_w = 0.01f;
    float rpm[CHS_WHEEL_NUM];
    float rpm_lim[CHS_WHEEL_NUM];
    float rx = 0.0f;
    float ry = 0.0f;
    float rw = 0.0f;
    float peak = 0.0f;
    float ex;
    float ey;
    float ew;
    uint8_t i;

    mecanum_calc(vx, vy, vw, rpm);
    mecanum_odom(rpm, &rx, &ry, &rw);

    ex = (rx > vx) ? (rx - vx) : (vx - rx);
    ey = (ry > vy) ? (ry - vy) : (vy - ry);
    ew = (rw > vw) ? (rw - vw) : (vw - rw);

    if ((ex > tol_v) || (ey > tol_v) || (ew > tol_w))
    {
        log_printf("[CHS] kin FAIL vx=%.1f/%.1f vy=%.1f/%.1f vw=%.3f/%.3f\r\n",
                   (double)rx, (double)vx, (double)ry, (double)vy,
                   (double)rw, (double)vw);
        return;
    }

    mecanum_calc(CHS_MAX_VX, 0.0f, CHS_MAX_VW, rpm_lim);

    for (i = 0; i < CHS_WHEEL_NUM; i++)
    {
        float mag = (rpm_lim[i] < 0.0f) ? -rpm_lim[i] : rpm_lim[i];

        if (mag > peak)
        {
            peak = mag;
        }
    }

    if ((peak > (CHS_MAX_WHEEL_RPM + 1.0f)) || (peak < (CHS_MAX_WHEEL_RPM - 1.0f)))
    {
        log_printf("[CHS] limit FAIL peak=%.0f max=%.0f\r\n",
                   (double)peak, (double)CHS_MAX_WHEEL_RPM);
    }
    else
    {
        log_printf("[CHS] kin ok, limit=%.0f rpm\r\n", (double)CHS_MAX_WHEEL_RPM);
    }
}

/* 只处理精细对接的轮速积分。保留测量微分历史和输出斜率，避免反打时电流突变。 */
static float dock_speed_pid(chs_wheel_t *w)
{
    pid_obj_t *pid = w->pid_speed;
    const float ref = w->ref_rpm;
    const float normal_limit = pid->IntegralLimit;
    const bool integrate = !s_dock_centered && (fabsf(ref) > 0.5f);

    /* 回中、刚进挡、单轮过零或反向时，梯形积分不能带入上周期误差。 */
    if (!integrate || !w->dock_integrating || (ref * pid->Ref < 0.0f))
    {
        pid->Iout = 0.0f;
        pid->Last_Err = 0.0f;
    }
    w->dock_integrating = integrate;

    /* 轮速 PID 开启 PID_Integral_Limit，零限幅阻止滑行刹车时重新积累。 */
    pid->IntegralLimit = integrate ? CHS_DOCK_SPEED_I_MAX : 0.0f;
    float out = pid_calculate(pid, w->act_rpm, ref);
    pid->IntegralLimit = normal_limit;
    return out;
}

/* 横移、前后滚阻不同。转矩前馈与速度反馈相加，匀速时仍提供滚阻电流。
 * 不复用旧的电流下限。电机安装方向只在最终输出处变换一次。 */
static float dock_torque_cmd(chs_wheel_t *w, float feedback)
{
    const float ref = w->ref_rpm;
    const float target = fabsf(ref);
    const float dir = (ref < 0.0f) ? -1.0f : 1.0f;
    const float speed = w->act_rpm * dir;

    if (s_dock_centered || target <= 0.5f || speed < -CHS_LOCK_IDLE_RPM)
    {
        w->dock_ff = 0.0f;
        return feedback;
    }
    if (speed >= target + CHS_DOCK_FULL_REF_RPM)
    {
        w->dock_ff = 0.0f;
        return (feedback * dir < 0.0f) ? feedback : 0.0f;
    }

    const float x = s_dock_x_share;
    float rolling = CHS_DOCK_FF_Y + x * (CHS_DOCK_FF_X - CHS_DOCK_FF_Y);
    float start = CHS_DOCK_FF_START_Y + x * (CHS_DOCK_FF_START_X - CHS_DOCK_FF_START_Y);
    float fade = (target < CHS_DOCK_FADE_RPM) ? target : CHS_DOCK_FADE_RPM;
    float weight = float_constrain(target / CHS_DOCK_FULL_REF_RPM, 0.0f, 1.0f);
    float demand = weight * (rolling + start * float_constrain(1.0f - speed / fade, 0.0f, 1.0f));
    /* 超速时逐渐撤掉前馈，反打时不继承旧方向的电流。 */
    demand *= float_constrain(1.0f - (speed - target) / CHS_DOCK_FULL_REF_RPM, 0.0f, 1.0f);
    float prev = w->dock_ff * dir;
    float next = ((prev > 0.0f) ? prev : 0.0f) + CHS_DOCK_FF_STEP;
    float ff = (next < demand) ? next : demand;
    w->dock_ff = dir * ff;

    float drive = feedback * dir + ff;
    /* 只削减领先轮同向驱动力，不额外抬升慢轮，也不产生反向电流。 */
    float lead = speed - target * s_dock_slowest - CHS_DOCK_SYNC_DEAD_RPM;
    float trim = (lead > 0.0f && s_dock_slowest < 1.0f) ? CHS_DOCK_SYNC_KP * lead : 0.0f;
    if ((drive > CHS_DOCK_DRIVE_MAX || trim > 0.0f) && w->pid_speed->ITerm * dir > 0.0f)
    {
        /* 限制出力期间不让积分继续抵消限幅。 */
        w->pid_speed->Iout -= w->pid_speed->ITerm;
    }
    if (drive <= 0.0f)
    {
        return drive * dir;
    }
    return dir * float_constrain(drive - trim, 0.0f, CHS_DOCK_DRIVE_MAX);
}

/**
 * @brief 单轮速度环，在 MotorTask 的 1kHz 上下文里跑
 */
static int16_t wheel_ctrl_cb(const dj_motor_measure_t *m, void *ctx)
{
    chs_wheel_t *w = (chs_wheel_t *)ctx;
    float out;

    if ((w == NULL) || (m == NULL) || (w->pid_speed == NULL))
    {
        return 0;
    }

    bool docking = (s_mode == CHASSIS_MODE_NORMAL) && s_dock_active;
    if (!docking || !m->online)
    {
        w->dock_ff = 0.0f;
        w->dock_integrating = false;
    }

    if (!m->online)
    {
        pid_clear(w->pid_speed);
        w->out_last = w->ref_prev = 0.0f;
        w->launching = 0U;
        w->act_rpm = 0.0f;
        w->out     = 0;
        return 0;
    }

    /* sign 同时修正反馈和输出，避免只反输出导致速度环正反馈 */
    w->act_rpm = m->speed_rpm_f * w->sign;

    if (s_mode == CHASSIS_MODE_RELAX)
    {
        pid_clear(w->pid_speed);
        w->out = 0;
        return 0;
    }

    if (s_mode == CHASSIS_MODE_STOP)
    {
        /* 电刹：静止时清积分避免噪声累积出力，被外力推动时才抵抗 */
        if (fabsf(w->act_rpm) < CHS_LOCK_IDLE_RPM)
        {
            pid_clear(w->pid_speed);
            w->out = 0;
            return 0;
        }
    }

    /* 起步检测：目标从 0 变为非 0 时打开软启动窗口 */
    if ((fabsf(w->ref_rpm) > 1.0f) && (w->ref_prev <= 1.0f))
    {
        w->launch_tick = HAL_GetTick();
        w->launching   = 1U;
    }

    w->ref_prev = fabsf(w->ref_rpm);

    out = docking ? dock_speed_pid(w)
                  : pid_calculate(w->pid_speed, w->act_rpm, w->ref_rpm);

    /* 精细挡用转矩前馈，其余模式保留原静摩擦补偿。 */
    if (docking)
    {
        out = dock_torque_cmd(w, out);
    }
    else if (w->ref_rpm > 0.5f)
    {
        if ((out >= 0.0f) && (out < CHS_SPEED_MIN_OUT)
            && (w->act_rpm < CHS_SPEED_STATIC_RPM))
        {
            out = CHS_SPEED_MIN_OUT;
        }
    }
    else if (w->ref_rpm < -0.5f)
    {
        if ((out <= 0.0f) && (out > -CHS_SPEED_MIN_OUT)
            && (w->act_rpm > -CHS_SPEED_STATIC_RPM))
        {
            out = -CHS_SPEED_MIN_OUT;
        }
    }

    /* 起步软启动：只压启动窗口内的输出上限，指令本身零延时 */
    if (w->launching != 0U)
    {
        uint32_t el = HAL_GetTick() - w->launch_tick;

        if (el < CHS_LAUNCH_MS)
        {
            float lim = CHS_SPEED_MAX * (CHS_LAUNCH_RATIO
                      + (1.0f - CHS_LAUNCH_RATIO) * (float)el / (float)CHS_LAUNCH_MS);

            if (out > lim)
            {
                out = lim;
            }
            else if (out < -lim)
            {
                out = -lim;
            }
        }
        else
        {
            w->launching = 0U;
        }
    }

    /* 功率限幅：直接压低电流指令，比缩速度指令响应更快、也更平滑。
     * 放在斜率限制之前，让限幅引起的变化同样被斜率摊平 */
    out *= power_get_scale();

    /* 输出斜率限制：把电流阶跃摊成斜坡，压平起步冲击而不拖慢目标响应 */
    {
        float delta = out - w->out_last;

        if (delta > CHS_OUT_SLEW)
        {
            out = w->out_last + CHS_OUT_SLEW;
        }
        else if (delta < -CHS_OUT_SLEW)
        {
            out = w->out_last - CHS_OUT_SLEW;
        }

        w->out_last = out;
    }

    w->out = (int16_t)(out * w->sign);

    return w->out;
}
