/**
  ******************************************************************************
  * @file    gimbal_task.c
  * @brief   云台线程：yaw 角度外环、pitch 目标角与 IMU 角度闭环，1 kHz
  *
  *   yaw 角度外环在上板闭合，目标角速度经 0x300 下发下板速度内环；
  *   pitch 目标角由拨轮积分或视觉帧生成，本板用 IMU 角度外环加编码器速度内环。
  ******************************************************************************
  */

#include "gimbal_task.h"
#include "dj_motor.h"
#include "pid.h"
#include "log_uart.h"
#include "cmd_task.h"
#include "transmission_task.h"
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
    volatile float     target_deg;      /**< 任务层写，1kHz 回调读，° */
    volatile float     target_dps;
    float              target_ref_deg;  /**< 目标轨迹缓冲后的参考角，° */
    float              target_ref_vel_dps; /**< 目标轨迹缓冲当前速度，°/s */
    float              ref_slew_dps;    /**< 俯仰速度参考限加速度后的当前值，°/s */
    volatile int16_t   out_volt;
    float              rpm_lpf;         /**< pitch 编码器转速一阶低通反馈，rpm */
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
static volatile uint8_t     s_yaw_lock = 1U;   /* 1 = sw1 锁头档，仅用于档位切换时捕获目标 */
static volatile float       s_yaw_manual_dps = 0.0f;  /* 对接层 yaw 手动角速度 */
static volatile float       s_yaw_target_rate_dps = 0.0f; /* 手动积分时目标角实际变化速率，供外环前馈 */
static volatile float       s_pitch_target_rate_dps = 0.0f; /* 拨轮积分时 pitch 目标角实际变化速率，供外环前馈 */
static uint8_t             s_pitch_dock_prev = 0U;
static float               s_pitch_dock_trim_deg = 0.0f;

/* 目标角待捕获标志：使能、模式切换或 IMU 恢复后以当前姿态初始化目标，
 * 失败时保留到 IMU 与基准就绪后再捕获，避免使用失效前的旧目标 */
static uint8_t          s_pitch_capture_pending = 1U;
static uint8_t          s_yaw_capture_pending   = 1U;
static uint8_t          s_imu_invalid_latched   = 0U;
static uint32_t         s_imu_invalid_ms        = 0U;
static gimbal_fdb_t     s_fdb;

/* yaw 角度外环输出，仅上板使用；速度内环在下板 yaw_drive 中闭合 */
static volatile float   s_yaw_ref_dps   = 0.0f;
static volatile uint8_t s_yaw_ref_valid = 0U;

/* yaw 绝对方位基准的取点状态 */
static uint32_t s_yaw_still_ms     = 0U;    /* 连续静止的起始时刻，0 = 未在计时 */
static float    s_yaw_last_raw_deg = 0.0f;  /* 上一帧 IMU 原始 yaw，用于跳变检测 */
static uint8_t  s_yaw_last_valid   = 0U;    /* 上一帧是否已有有效原始值 */

/* 视觉自瞄状态 */
static volatile uint8_t s_auto_aim_armed    = 0U;   /* 1 = sw1 下档进入自瞄 */
static volatile uint8_t s_vision_pitch_active = 0U; /* 1 = pitch 走视觉角度闭环 */
static float            s_vision_yaw_ff_dps = 0.0f; /* yaw 外环角速度前馈 */
static uint8_t          s_auto_aim_was      = 0U;
static uint8_t          s_vision_tracking   = 0U;   /* 1 = 当前跟踪有效目标 */
static uint32_t         s_vision_seq        = 0U;
static uint8_t          s_vision_spin       = 0U;   /* 1 = 当前目标为旋转靶(小陀螺) */
static float            s_vision_yaw_target_last = 0.0f;
static uint8_t          s_vision_has_target  = 0U;
static uint32_t         s_vision_tick_last   = 0U;
static volatile uint32_t s_vision_yaw_reject = 0U;  /* 目标跳变保护拒绝计数 */
static volatile uint8_t s_vision_fire_req    = 0U;  /* 1 = 视觉请求开火(mode=2 且目标已接受) */

/* ------------------------------- 内部函数声明 ------------------------------ */

static void  axis_pid_init(gim_axis_t *ax);
static float ecd_to_rel_deg(uint16_t ecd, uint16_t center);
static int16_t axis_control(gim_axis_t *ax, const dj_motor_measure_t *m);
static int16_t axis_ctrl_cb(const dj_motor_measure_t *m, void *ctx);
static void  gimbal_motor_register(void);
static void  gimbal_yaw_outer_step(void);
static void  gimbal_vision_update(const trans_vision_cmd_t *vision, uint8_t auto_aim);
static void  gimbal_vision_reset(void);
static uint8_t gimbal_pitch_imu_deg(float *deg);
static uint8_t gimbal_yaw_imu_deg(float *deg);
static uint8_t gimbal_capture_pitch_target(void);
static uint8_t gimbal_capture_yaw_target(void);
static void  gimbal_request_pitch_capture(void);
static void  gimbal_request_yaw_capture(void);
static void  gimbal_pitch_profile_sync(void);
static void  gimbal_pitch_profile_step(void);
static void  gimbal_pitch_target_step(uint8_t auto_aim);
static void  gimbal_yaw_target_step(uint8_t auto_aim);
static bool  axis_active(uint8_t axis);

/* ---------------------------------- 接口 ---------------------------------- */

void gimbal_set_mode(gimbal_mode_e mode)
{
    s_mode = mode;
}

void gimbal_set_target(float yaw_deg, float pitch_deg)
{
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

uint8_t gimbal_get_auto_aim_armed(void)
{
    return (s_auto_aim_armed != 0U) ? 1U : 0U;
}

uint8_t gimbal_vision_fire_request(void)
{
    return (s_vision_fire_req != 0U) ? 1U : 0U;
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
        s_fdb.online[1]       = (s_axis[AXIS_PITCH].motor != NULL)
                                && s_axis[AXIS_PITCH].motor->measure.online;
        *out = s_fdb;
    }
}

/* ---------------------------- 目标捕获与生成 ------------------------------- */

/**
 * @brief 取当前 IMU pitch 逻辑角
 * @param deg 输出，°；与 axis_control 角度反馈同坐标系
 * @return 1 = IMU 有效
 */
static uint8_t gimbal_pitch_imu_deg(float *deg)
{
    ins_attitude_t att;

    if (deg == NULL)
    {
        return 0U;
    }

    ins_get_attitude(&att);

    if (att.valid == 0U)
    {
        return 0U;
    }

    *deg = (att.pitch * GIM_RAD2DEG - GIM_PITCH_IMU_ZERO_DEG) * s_axis[AXIS_PITCH].sign;
    return 1U;
}

/**
 * @brief 取当前 IMU yaw 逻辑角
 * @param deg 输出，°；需要已取到 yaw 基准
 * @return 1 = IMU 有效且基准就绪
 */
static uint8_t gimbal_yaw_imu_deg(float *deg)
{
    ins_attitude_t att;

    if ((deg == NULL) || (s_axis[AXIS_YAW].center_ready == false))
    {
        return 0U;
    }

    ins_get_attitude(&att);

    if (att.valid == 0U)
    {
        return 0U;
    }

    *deg = (att.yaw_total * GIM_RAD2DEG - s_axis[AXIS_YAW].center_ins_deg)
         * s_axis[AXIS_YAW].sign * GIM_YAW_HEADING_SIGN;
    return 1U;
}

static uint8_t gimbal_capture_pitch_target(void)
{
    float deg;

    if (gimbal_pitch_imu_deg(&deg) == 0U)
    {
        return 0U;
    }

    s_axis[AXIS_PITCH].target_deg = float_constrain(deg, GIM_PITCH_MIN_DEG, GIM_PITCH_MAX_DEG);
    gimbal_pitch_profile_sync();
    pid_clear(s_axis[AXIS_PITCH].pid_angle);
    pid_clear(s_axis[AXIS_PITCH].pid_speed);
    s_pitch_capture_pending = 0U;
    return 1U;
}

static uint8_t gimbal_capture_yaw_target(void)
{
    float deg;

    if (gimbal_yaw_imu_deg(&deg) == 0U)
    {
        return 0U;
    }

    s_axis[AXIS_YAW].target_deg = deg;
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    pid_clear(s_axis[AXIS_YAW].pid_speed);
    s_yaw_capture_pending = 0U;
    return 1U;
}

static void gimbal_request_pitch_capture(void)
{
    s_pitch_capture_pending = 1U;
    (void)gimbal_capture_pitch_target();
    pid_clear(s_axis[AXIS_PITCH].pid_angle);
    pid_clear(s_axis[AXIS_PITCH].pid_speed);
}

static void gimbal_request_yaw_capture(void)
{
    s_yaw_capture_pending = 1U;
    (void)gimbal_capture_yaw_target();
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    pid_clear(s_axis[AXIS_YAW].pid_speed);
}

static void gimbal_vision_reset(void)
{
    s_vision_tracking   = 0U;
    s_vision_seq        = 0U;
    s_vision_yaw_ff_dps = 0.0f;
    s_vision_fire_req   = 0U;
}

/**
 * @brief 把 pitch 轨迹参考同步到当前目标命令，不走斜坡
 * @note  捕获、失能时调用，避免使能瞬间目标参考从旧位置爬升
 */
static void gimbal_pitch_profile_sync(void)
{
    gim_axis_t *ax = &s_axis[AXIS_PITCH];

    ax->target_ref_deg     = float_constrain(ax->target_deg,
                                             GIM_PITCH_MIN_DEG,
                                             GIM_PITCH_MAX_DEG);
    ax->target_ref_vel_dps = 0.0f;
}

/**
 * @brief pitch 目标轨迹缓冲，1 kHz 调用
 * @note  目标命令限幅到软限位后，按梯形速度规划（限速、限加速度、提前减速）
 *        逼近，视觉 0x22 或调试直接改目标角时外环只看到连续变化的参考。
 */
static void gimbal_pitch_profile_step(void)
{
    gim_axis_t *ax = &s_axis[AXIS_PITCH];
    float       desired;
    float       dist;
    float       max_dv = PITCH_TARGET_ACC_DPS2 * 0.001f;

    desired = float_constrain(ax->target_deg, GIM_PITCH_MIN_DEG, GIM_PITCH_MAX_DEG);

    if ((s_mode == GIMBAL_MODE_RELAX) || (s_mode == GIMBAL_MODE_SPEED))
    {
        ax->target_ref_deg     = desired;
        ax->target_ref_vel_dps = 0.0f;
        return;
    }

    dist = desired - ax->target_ref_deg;
    if (fabsf(dist) < 1e-5f)
    {
        ax->target_ref_deg     = desired;
        ax->target_ref_vel_dps = 0.0f;
        return;
    }

    {
        float dir_v = (dist > 0.0f) ? 1.0f : -1.0f;
        float cmd_v = sqrtf(2.0f * PITCH_TARGET_ACC_DPS2 * fabsf(dist));
        float dv;

        if (cmd_v > PITCH_TARGET_MAX_DPS)
        {
            cmd_v = PITCH_TARGET_MAX_DPS;
        }
        cmd_v *= dir_v;

        dv = cmd_v - ax->target_ref_vel_dps;
        if (dv > max_dv)
        {
            dv = max_dv;
        }
        else if (dv < -max_dv)
        {
            dv = -max_dv;
        }
        ax->target_ref_vel_dps += dv;
    }

    ax->target_ref_deg += ax->target_ref_vel_dps * 0.001f;

    if (((dist > 0.0f) && (ax->target_ref_deg >= desired)) ||
        ((dist < 0.0f) && (ax->target_ref_deg <= desired)))
    {
        ax->target_ref_deg     = desired;
        ax->target_ref_vel_dps = 0.0f;
    }
}

/**
 * @brief 1 ms 生成 pitch 目标角：待捕获时先取当前 IMU 角，随后按拨轮积分
 * @param auto_aim 1 = 自瞄接管，拨轮不修改目标
 */
static void gimbal_pitch_target_step(uint8_t auto_aim)
{
    int16_t wheel;
    float   tgt;
    uint8_t dock;

    s_pitch_target_rate_dps = 0.0f;

    if (s_pitch_capture_pending != 0U)
    {
        if (gimbal_capture_pitch_target() == 0U)
        {
            return;
        }
    }

    dock = cmd_is_fine_docking();
    if (dock != 0U)
    {
        if (s_pitch_dock_prev == 0U)
        {
            s_pitch_dock_prev = 1U;
            s_pitch_dock_trim_deg = 0.0f;
            s_axis[AXIS_PITCH].target_deg = CMD_DOCK_PITCH_BASE_DEG;
        }
        if ((auto_aim != 0U) || (s_mode == GIMBAL_MODE_RELAX) ||
            (cmd_get_pitch_request() == 0U))
        {
            return;
        }

        wheel = cmd_get_wheel();
        if ((wheel > PITCH_WHEEL_DEADBAND) || (wheel < -PITCH_WHEEL_DEADBAND))
        {
            float before = s_axis[AXIS_PITCH].target_deg;
            float delta = ((float)wheel / PITCH_WHEEL_RAW_MAX * PITCH_WHEEL_MAX_DPS) * 0.001f;

            s_pitch_dock_trim_deg = float_constrain(s_pitch_dock_trim_deg + delta,
                                                    -CMD_DOCK_PITCH_TRIM_DEG,
                                                    CMD_DOCK_PITCH_TRIM_DEG);
            tgt = float_constrain(CMD_DOCK_PITCH_BASE_DEG + s_pitch_dock_trim_deg,
                                  GIM_PITCH_MIN_DEG, GIM_PITCH_MAX_DEG);
            s_axis[AXIS_PITCH].target_deg = tgt;
            s_pitch_target_rate_dps = (tgt - before) * 1000.0f;
        }
        return;
    }
    s_pitch_dock_prev = 0U;
    s_pitch_dock_trim_deg = 0.0f;

    if ((auto_aim != 0U) || (s_mode == GIMBAL_MODE_RELAX) ||
        (cmd_get_pitch_request() == 0U))
    {
        return;
    }

    wheel = cmd_get_wheel();
    if ((wheel > PITCH_WHEEL_DEADBAND) || (wheel < -PITCH_WHEEL_DEADBAND))
    {
        float before = s_axis[AXIS_PITCH].target_deg;

        tgt = before + ((float)wheel / PITCH_WHEEL_RAW_MAX * PITCH_WHEEL_MAX_DPS) * 0.001f;
        s_axis[AXIS_PITCH].target_deg = float_constrain(tgt, GIM_PITCH_MIN_DEG, GIM_PITCH_MAX_DEG);
        s_pitch_target_rate_dps = (s_axis[AXIS_PITCH].target_deg - before) * 1000.0f;
    }
}

/**
 * @brief 1 ms 生成 yaw 目标角：待捕获时取当前 IMU 角，对接层摇杆积分目标角
 * @param auto_aim 1 = 自瞄接管，摇杆不修改目标
 */
static void gimbal_yaw_target_step(uint8_t auto_aim)
{
    s_yaw_target_rate_dps = 0.0f;
#if ENABLE_AUX_LAYER
    s_yaw_manual_dps = cmd_get_yaw_manual_dps();
    if (cmd_take_yaw_lock_event() != 0U)
    {
        gimbal_request_yaw_capture();
    }
#else
    (void)auto_aim;
#endif

    if (s_yaw_capture_pending != 0U)
    {
        if (gimbal_capture_yaw_target() == 0U)
        {
            return;
        }
    }

#if ENABLE_AUX_LAYER
    if ((auto_aim == 0U) && (s_mode != GIMBAL_MODE_RELAX) &&
        (s_yaw_manual_dps != 0.0f))
    {
        float before = s_axis[AXIS_YAW].target_deg;
        float tgt = before + s_yaw_manual_dps * 0.001f;

        s_axis[AXIS_YAW].target_deg = tgt;
        s_yaw_target_rate_dps = (s_axis[AXIS_YAW].target_deg - before) * 1000.0f;
    }
#endif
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
    (void)last_print;
    (void)sweep_t0;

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
        trans_vision_cmd_t vision;
        ins_attitude_t att_now;
        uint8_t auto_aim;
        uint8_t imu_valid;

        ins_get_attitude(&att_now);
        imu_valid = att_now.valid;

        auto_aim = (cmd_get_auto_aim_request() != 0U) ? 1U : 0U;
        s_auto_aim_armed = auto_aim;
        trans_set_gimbal_mode((auto_aim != 0U) ? 1U : 0U);
        trans_get_vision(&vision);

        if (auto_aim != s_auto_aim_was)
        {
            gimbal_request_pitch_capture();
            gimbal_request_yaw_capture();
            for (i = 0; i < AXIS_COUNT; i++)
            {
                pid_clear(s_axis[i].pid_angle);
                pid_clear(s_axis[i].pid_speed);
            }
            gimbal_vision_reset();
        }
        s_auto_aim_was = auto_aim;
        s_vision_pitch_active = (auto_aim != 0U) ? 1U : 0U;
        if (auto_aim != 0U)
        {
            s_yaw_manual_dps = 0.0f;
        }

        /* IMU 短暂失效不重取目标；连续失效超过门限才按当前姿态重取 */
        if (imu_valid == 0U)
        {
            if (s_imu_invalid_latched == 0U)
            {
                s_imu_invalid_latched = 1U;
                s_imu_invalid_ms      = now;
            }
        }
        else if (s_imu_invalid_latched != 0U)
        {
            uint32_t gap = (uint32_t)(now - s_imu_invalid_ms);

            s_imu_invalid_latched = 0U;
            if (gap >= GIM_IMU_RECOVER_CAPTURE_MS)
            {
                gimbal_request_pitch_capture();
                gimbal_request_yaw_capture();
                for (i = 0; i < AXIS_COUNT; i++)
                {
                    pid_clear(s_axis[i].pid_angle);
                    pid_clear(s_axis[i].pid_speed);
                }
                gimbal_vision_reset();
            }
        }

#if ENABLE_GIMBAL_BY_SW1
        /* 锁头与中档都由上板 IMU 外环保持方位，切换档位时重取当前角为目标 */
        {
            uint8_t lock = (cmd_get_gimbal_request() != 0U) ? 1U : 0U;

            if (auto_aim != 0U)
            {
                lock = 0U;
            }
            if (lock != s_yaw_lock)
            {
                s_yaw_lock = lock;
                gimbal_request_yaw_capture();
            }
        }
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
        }
#elif ENABLE_GIMBAL_BY_SW1
        if (cmd_get_gimbal_request() != 0U)
        {
            if (s_mode == GIMBAL_MODE_RELAX)
            {
                s_mode = GIMBAL_MODE_ANGLE;
            }
        }
        else if (s_mode != GIMBAL_MODE_RELAX)
        {
            s_mode = GIMBAL_MODE_RELAX;
        }
#endif

        /* 模式切换时清 PID，并标记目标待捕获 */
        if (s_mode != last_mode)
        {
            for (i = 0; i < AXIS_COUNT; i++)
            {
                pid_clear(s_axis[i].pid_angle);
                pid_clear(s_axis[i].pid_speed);
            }

            if (s_mode == GIMBAL_MODE_HOME)
            {
                s_homed = false;
                home_t0 = now;
            }

            if (s_mode != GIMBAL_MODE_RELAX)
            {
                gimbal_request_pitch_capture();
                gimbal_request_yaw_capture();
            }
            last_mode = s_mode;
        }

        /* 1 ms 目标角生成：pitch 拨轮积分/视觉，yaw 对接层摇杆积分 */
        gimbal_pitch_target_step(auto_aim);
        gimbal_yaw_target_step(auto_aim);

        /* yaw 外环独立于 dj_motor 回调，必须在本线程按 1 kHz 推进 */
        gimbal_yaw_outer_step();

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
                break;

            case GIMBAL_MODE_SPEED:
                break;

            default:
                break;
        }

        gimbal_vision_update(&vision, auto_aim);
        gimbal_pitch_profile_step();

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
 *        锁头、中档、对接层与自瞄均走本角度外环。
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

    /* 拨杆手势：撤销基准并复位视觉状态，走一次静止判定后重新取点 */
    if (cmd_take_yaw_recenter() != 0U)
    {
        ax->center_ready   = false;
        s_yaw_still_ms     = 0U;
        s_yaw_last_raw_deg = 0.0f;
        s_yaw_last_valid   = 0U;
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        gimbal_vision_reset();
        log_printf("[GIM] yaw recenter requested\r\n");
    }

    /* IMU 短暂失效只停输出，保留基准与目标，恢复后继续按原目标保持 */
    if ((att.valid == 0U) || (ax->pid_angle == NULL))
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        s_yaw_ref_dps          = 0.0f;
        s_yaw_ref_valid        = 0U;
        s_fdb.online[AXIS_YAW] = false;
        return;
    }

    raw_deg = att.yaw_total * GIM_RAD2DEG;

    /* EKF 复位会把 yaw_total 打回 ±π 附近。单帧跳变超过门限即重取基准，
     * 否则该跳变会被角度环当作误差，产生一次大幅纠偏 */
    if ((s_yaw_last_valid != 0U) &&
        (fabsf(raw_deg - s_yaw_last_raw_deg) > YAW_CENTER_JUMP_DEG))
    {
        ax->center_ready = false;
        s_yaw_still_ms   = 0U;
        gimbal_vision_reset();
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
                ax->center_ins_deg    = raw_deg;
                ax->target_deg        = 0.0f;   /* 新基准下当前方位即 0° */
                ax->center_ready      = true;
                s_yaw_capture_pending = 0U;
                pid_clear(ax->pid_angle);
                pid_clear(ax->pid_speed);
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

    /* 方位误差按实际转向取符号，原因见 GIM_YAW_HEADING_SIGN。
     * 不能复用 ax->sign：该符号同时作用于下板速度环，反向时内环会失稳。 */
    ang = (raw_deg - ax->center_ins_deg) * ax->sign * GIM_YAW_HEADING_SIGN;

    s_fdb.yaw_deg          = ang;
    s_fdb.yaw_speed_dps    = att.gyro[2] * GIM_RAD2DEG * ax->sign * GIM_YAW_HEADING_SIGN;
    s_fdb.online[AXIS_YAW] = true;

    if (s_mode == GIMBAL_MODE_RELAX)
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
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
        float angle_kp = (s_vision_spin != 0U) ? YAW_SPIN_ANGLE_KP : YAW_ANGLE_KP;
        float angle_kd = (s_vision_spin != 0U) ? YAW_SPIN_ANGLE_KD : YAW_ANGLE_KD;

        pid_set_gains(ax->pid_angle, angle_kp, 0.0f, 0.0f);
        ref_dps = pid_calculate(ax->pid_angle, ang, ax->target_deg);
        /* 手动积分目标时叠加目标速率前馈，消除比例外环跟随斜坡的稳态滞后 */
        ref_dps += s_yaw_target_rate_dps;

        /* 角速度阻尼：手动/锁头以手动目标速率为参考，自瞄跟踪以视觉速度前馈为参考 */
        if ((s_auto_aim_armed != 0U) && (s_vision_tracking != 0U))
        {
            ref_dps += angle_kd * (s_vision_yaw_ff_dps - s_fdb.yaw_speed_dps);
        }
        else
        {
            ref_dps += angle_kd * (s_yaw_target_rate_dps - s_fdb.yaw_speed_dps);
        }

        ref_dps = float_constrain(ref_dps, -YAW_ANGLE_MAX, YAW_ANGLE_MAX);
    }

    if ((s_auto_aim_armed != 0U) && (s_vision_tracking != 0U))
    {
        ref_dps += s_vision_yaw_ff_dps;
        ref_dps = float_constrain(ref_dps, -VISION_YAW_MAX_DPS, VISION_YAW_MAX_DPS);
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

uint8_t gimbal_get_yaw_speed(float *dps)
{
    if (dps == NULL)
    {
        return 0U;
    }

    *dps = s_fdb.yaw_speed_dps;

    return (s_fdb.online[AXIS_YAW] != false) ? 1U : 0U;
}

/**
 * @brief 按 0x22 视觉帧更新自瞄目标角与前馈，未开启自瞄时直接返回
 * @note  目标角与 0x23 反馈同坐标系；yaw 为连续多圈角，pitch 限幅到机械行程。
 */
static void gimbal_vision_update(const trans_vision_cmd_t *vision, uint8_t auto_aim)
{
    uint8_t has_target;

    if ((auto_aim == 0U) || (vision == NULL))
    {
        s_vision_fire_req = 0U;
        return;
    }

    has_target = ((vision->valid != 0U) &&
                  ((vision->mode == 1U) || (vision->mode == 2U))) ? 1U : 0U;

    if (has_target == 0U)
    {
        if (s_vision_tracking != 0U)
        {
            gimbal_request_pitch_capture();
            gimbal_request_yaw_capture();
            s_vision_tracking = 0U;
        }
        s_vision_yaw_ff_dps  = 0.0f;
        s_vision_has_target  = 0U;
        s_vision_spin        = 0U;
        s_vision_fire_req    = 0U;
    }
    else if (vision->seq != s_vision_seq)
    {
        float yaw_target   = (float)vision->yaw_mdeg * 0.001f;
        float pitch_target = (float)vision->pitch_mdeg * 0.001f;
        float yaw_vel      = (float)vision->yaw_vel_mdeg_s * 0.001f;
        float yaw_acc      = (float)vision->yaw_acc_mdeg_s2 * 0.001f;
        float dt_s         = 0.0f;
        float est_rate     = 0.0f;
        float jump         = 0.0f;
        uint8_t ff_ok      = 1U;

        s_vision_seq = vision->seq;

        if (s_vision_has_target != 0U)
        {
            uint32_t dt_ms = (uint32_t)(vision->tick_ms - s_vision_tick_last);

            jump = fabsf(yaw_target - s_vision_yaw_target_last);
            if (dt_ms != 0U)
            {
                dt_s = (float)dt_ms * 0.001f;
                est_rate = (yaw_target - s_vision_yaw_target_last) / dt_s;
            }

            /* 单帧目标跳变视为装甲板切换，或前馈与目标变化率不符时丢弃前馈 */
            if (jump > VISION_YAW_FF_JUMP_DEG)
            {
                ff_ok = 0U;
            }
            else if (fabsf(yaw_vel - est_rate) > VISION_YAW_FF_VEL_ERR_DPS)
            {
                ff_ok = 0U;
            }
        }

        s_vision_yaw_target_last = yaw_target;
        s_vision_has_target      = 1U;
        s_vision_tick_last       = vision->tick_ms;

        if ((s_fdb.online[AXIS_YAW] != false) &&
            (fabsf(yaw_target - s_fdb.yaw_deg) <= VISION_YAW_TARGET_JUMP_DEG))
        {
            if (s_vision_tracking == 0U)
            {
                pid_clear(s_axis[AXIS_YAW].pid_angle);
                pid_clear(s_axis[AXIS_PITCH].pid_angle);
            }
            s_axis[AXIS_YAW].target_deg   = yaw_target;
            s_axis[AXIS_PITCH].target_deg = float_constrain(pitch_target,
                                                            GIM_PITCH_MIN_DEG,
                                                            GIM_PITCH_MAX_DEG);
            s_vision_yaw_ff_dps = (ff_ok != 0U)
                                ? (VISION_YAW_VEL_FF_GAIN * yaw_vel
                                   + VISION_YAW_ACC_FF_GAIN_S * yaw_acc)
                                : 0.0f;
            s_vision_yaw_ff_dps = float_constrain(s_vision_yaw_ff_dps,
                                                  -VISION_YAW_MAX_DPS,
                                                  VISION_YAW_MAX_DPS);
            s_vision_tracking = 1U;
            s_vision_spin     = vision->spin;
            s_vision_fire_req = (vision->mode == 2U) ? 1U : 0U;
        }
        else
        {
            s_vision_yaw_reject++;
            if (s_vision_tracking != 0U)
            {
                gimbal_request_pitch_capture();
                gimbal_request_yaw_capture();
            }
            s_vision_tracking   = 0U;
            s_vision_yaw_ff_dps = 0.0f;
            s_vision_has_target = 0U;
            s_vision_spin       = 0U;
            s_vision_fire_req   = 0U;
        }
    }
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
    uint8_t imu_valid = 0U;
    float ang = 0.0f;
    float rpm = 0.0f;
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
        ax->rpm_lpf      = 0.0f;
        ax->ref_slew_dps = 0.0f;
        ax->out_volt     = 0;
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
            ax->center_ins_deg = (axis == AXIS_YAW)
                               ? (att.yaw_total * GIM_RAD2DEG)
                               : GIM_PITCH_IMU_ZERO_DEG;
        }
#endif

        ax->center_ready = true;
        ax->rpm_lpf      = 0.0f;
        ax->ref_slew_dps = 0.0f;
        /* 中位确定前不输出；pitch 目标角由任务层按当前 IMU 角捕获，这里不清零 */
        if (axis != AXIS_PITCH)
        {
            ax->target_deg = 0.0f;
        }
        return 0;
    }

    /* 单轴调试时另一轴不出力 */
    if (!axis_active(axis))
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        ax->rpm_lpf      = 0.0f;
        ax->ref_slew_dps = 0.0f;
        ax->out_volt     = 0;
        return 0;
    }

    if (axis == AXIS_PITCH)
    {
        ins_attitude_t att;
        float          enc_rpm;

        ins_get_attitude(&att);
        imu_valid = (att.valid != 0U) ? 1U : 0U;

        /* 角度反馈：上板 IMU 的 pitch 逻辑角，沿用固定零点与 sign=-1 约定 */
        if (imu_valid != 0U)
        {
            ang = (att.pitch * GIM_RAD2DEG - ax->center_ins_deg) * ax->sign;
            s_fdb.pitch_deg = ang;

            if (!ax->ins_locked)
            {
                /* 首次或 IMU 恢复后的第一帧只建立锁定，等任务层按当前角捕获目标 */
                ax->ins_locked = true;
                ax->rpm_lpf      = 0.0f;
                ax->ref_slew_dps = 0.0f;
                ax->out_volt     = 0;
                pid_clear(ax->pid_angle);
                pid_clear(ax->pid_speed);
                s_fdb.pitch_speed_dps = 0.0f;
                return 0;
            }
        }

        /* 速度反馈：编码器转速乘 sign 后一阶低通，单位 rpm */
        enc_rpm = m->speed_rpm_f * ax->sign;
        ax->rpm_lpf += PITCH_SPEED_LPF_ALPHA * (enc_rpm - ax->rpm_lpf);
        rpm = ax->rpm_lpf;

        s_fdb.pitch_speed_dps = rpm * RPM_2_ANGLE_PER_SEC / s_axis_cfg[axis].gear;  /* °/s */
    }
    else
    {
#if GIM_USE_IMU_FEEDBACK
        ins_attitude_t att;

        ins_get_attitude(&att);

        if (att.valid != 0U)
        {
            float cur_deg = att.yaw_total * GIM_RAD2DEG;

            imu_valid = 1U;

            if (!ax->ins_locked)
            {
                ax->center_ins_deg = cur_deg;
                ax->target_deg     = 0.0f;
                ax->ins_locked     = true;
                pid_clear(ax->pid_angle);
                pid_clear(ax->pid_speed);
            }

            ang = (cur_deg - ax->center_ins_deg) * ax->sign;
            rpm = att.gyro[2] * GIM_RAD2DEG / RPM_2_ANGLE_PER_SEC * ax->sign;
        }
        else
        {
            ang = ecd_to_rel_deg(m->ecd, ax->center_ecd) * ax->sign;
            rpm = m->speed_rpm_f * ax->sign;
        }
#else
        ang = ecd_to_rel_deg(m->ecd, ax->center_ecd) * ax->sign;
        rpm = m->speed_rpm_f * ax->sign;
#endif
        s_fdb.yaw_deg       = ang;
        s_fdb.yaw_speed_dps = rpm * RPM_2_ANGLE_PER_SEC;
    }

    if (s_mode == GIMBAL_MODE_RELAX)
    {
        pid_clear(ax->pid_angle);
        pid_clear(ax->pid_speed);
        ax->rpm_lpf      = 0.0f;
        ax->ref_slew_dps = 0.0f;
        ax->out_volt     = 0;
        return 0;
    }

    if (axis == AXIS_PITCH)
    {
        /* ANGLE / HOME / 自瞄：pitch 统一走 IMU 角度外环 + 编码器速度内环 */
        if ((s_mode == GIMBAL_MODE_ANGLE) || (s_mode == GIMBAL_MODE_HOME) ||
            (s_vision_pitch_active != 0U))
        {
            if (imu_valid == 0U)
            {
                pid_clear(ax->pid_angle);
                pid_clear(ax->pid_speed);
                ax->rpm_lpf      = 0.0f;
                ax->ref_slew_dps = 0.0f;
                ax->out_volt     = 0;
                return 0;
            }

            {
                float ref_cmd = pid_calculate(ax->pid_angle, ang, ax->target_ref_deg);
                float step    = PITCH_REF_ACC_DPS2 * 0.001f;

                ref_cmd += ax->target_ref_vel_dps;
                ref_cmd = float_constrain(ref_cmd, -PITCH_ANGLE_MAX, PITCH_ANGLE_MAX);

                /* 速度参考按加速度限幅爬升/回落，软起停避免目标跳变时猛转 */
                if (ref_cmd > (ax->ref_slew_dps + step))
                {
                    ax->ref_slew_dps += step;
                }
                else if (ref_cmd < (ax->ref_slew_dps - step))
                {
                    ax->ref_slew_dps -= step;
                }
                else
                {
                    ax->ref_slew_dps = ref_cmd;
                }

                ref_rpm = ax->ref_slew_dps / RPM_2_ANGLE_PER_SEC * s_axis_cfg[axis].gear;
                out = pid_calculate(ax->pid_speed, rpm, ref_rpm);
                out += PITCH_GRAVITY_FF;
                send = (int16_t)(out * ax->sign);
                ax->out_volt = send;
                return send;
            }
        }
    }

#if ENABLE_PITCH_OPENLOOP
    if ((axis == AXIS_PITCH) && (s_mode == GIMBAL_MODE_SPEED))
    {
        /* 台架/故障回退：开环电流，不参与角度与视觉模式 */
        float enc_rpm = m->speed_rpm_f * ax->sign;

        /* 拨轮回中：按转速反向出力做阻尼刹车，增益低不会自激；
         * 拨轮偏离中位：开环给恒定电流，转向由拨轮方向决定。 */
        if (fabsf(ax->target_dps) < 0.5f)
        {
            if (fabsf(enc_rpm) > PITCH_BRAKE_RPM_MIN)
            {
                out = -enc_rpm * PITCH_BRAKE_KP;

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
            abs_rpm = fabsf(enc_rpm);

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
        ax->rpm_lpf = 0.0f;

        return send;
    }
#endif

    if (s_mode == GIMBAL_MODE_SPEED)
    {
        /* 回中静止时清积分，避免噪声累积成突加力矩 */
        if ((fabsf(ax->target_dps) < 0.5f) && (fabsf(rpm) < 2.0f))
        {
            pid_clear(ax->pid_speed);
            ax->out_volt = 0;
            return 0;
        }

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
        return true;    /* yaw 一直使能，锁头与中档由上板外环保持方位 */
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
