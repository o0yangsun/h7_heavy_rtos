/**
  ******************************************************************************
  * @file    special_task.c
  * @brief   特殊机构线程：两个 M2006 同步驱动丝杆前后，20 ms 周期
  *
  *   主机速度环输出电流，从机按比例跟随，两机电流差由机械约束摊平。
  *   命令来自对接层的 cmd_get_rod_cmd()，层外恒为 0。
  *   注意：丝杆行程靠累计角度软限位，首次使用前需标定 ROD_LIMIT_DEG。
  ******************************************************************************
  */

#include "special_task.h"
#include "cmd_task.h"
#include "task_common.h"
#include "log_uart.h"
#include "dj_motor.h"
#include "pid.h"
#include "user_lib.h"
#include "robot.h"
#include "robot_config.h"
#include "cmsis_os.h"
#include "main.h"

#include <math.h>
#include <string.h>

#define ROD_MASTER      0U
#define ROD_SLAVE       1U
#define ROD_COUNT       2U

typedef struct
{
    dj_motor_object_t *motor;
    pid_obj_t         *pid_speed;
    float              sign;
    volatile float     total_deg;   /**< 电机轴累计角度，已按 sign 统一方向 */
    volatile float     act_rpm;     /**< 转子转速，已按 sign 统一方向 */
    volatile int16_t   out;
} rod_motor_t;

volatile special_diag_t g_special_diag;

static rod_motor_t s_rod[ROD_COUNT];
static task_stat_t s_stat;

static volatile float   s_target_out_rpm = 0.0f;
static volatile float   s_logic_out = 0.0f;
static volatile uint8_t s_fault = 0U;
static uint8_t          s_diff_based = 0U;
static float            s_diff_base = 0.0f;
static uint32_t         s_stall_t0 = 0U;

/* ------------------------------- 内部函数 -------------------------------- */

static float rod_ramp(float cur, float target, float step)
{
    float d = target - cur;

    if (d > step)
    {
        return cur + step;
    }
    if (d < -step)
    {
        return cur - step;
    }

    return target;
}

/**
 * @brief 丝杆电机控制回调，在 MotorTask 的 1kHz 上下文里跑
 * @note  主机跑速度环，从机跟随主机电流；sign 把两机统一到丝杆正方向
 */
static int16_t rod_ctrl_cb(const dj_motor_measure_t *m, void *ctx)
{
    rod_motor_t *r = (rod_motor_t *)ctx;
    float        out;

    if ((r == NULL) || (m == NULL))
    {
        return 0;
    }

    if (!m->online)
    {
        if (r->pid_speed != NULL)
        {
            pid_clear(r->pid_speed);
        }

        r->act_rpm = 0.0f;
        r->out     = 0;

        /* 从机电流取自 s_logic_out，只有主机回调会刷新它。
         * 主机一旦掉线，若不在这里清零，从机会一直沿用掉线前的电流指令
         * 持续出力，表现为"单个电机疯转"。 */
        if (r == &s_rod[ROD_MASTER])
        {
            s_logic_out = 0.0f;
        }

        return 0;
    }

#if ROD_OPENLOOP_TEST
    /* 开环方波：正负各保持 2 s，用于确认正电流对应的转速方向 */
    {
        uint32_t t = HAL_GetTick() / 2000U;

        r->act_rpm = m->speed_rpm_f;
        r->out     = ((t & 1U) != 0U) ? -(int16_t)ROD_TEST_CURRENT
                                      : (int16_t)ROD_TEST_CURRENT;
        return r->out;
    }
#endif

    if (s_fault != 0U)
    {
        if (r->pid_speed != NULL)
        {
            pid_clear(r->pid_speed);
        }

        r->act_rpm = 0.0f;
        r->out     = 0;

        if (r == &s_rod[ROD_MASTER])
        {
            s_logic_out = 0.0f;
        }

        return 0;
    }

    /* 角度按 sign 统一到丝杆正方向，供限位与角度差使用；
     * 转速保持原始方向供速度环，sign 只作用于输出 */
    r->total_deg = m->total_angle * r->sign;
    r->act_rpm   = m->speed_rpm_f;

    if (r == &s_rod[ROD_MASTER])
    {
        float ref = s_target_out_rpm * ROD_GEAR_RATIO;

        out = (r->pid_speed != NULL) ? pid_calculate(r->pid_speed, r->act_rpm, ref) : 0.0f;
        s_logic_out = out;
    }
    else
    {
        /* 从机不单独闭环，跟随主机电流；比例略低避免顶死机械 */
        out = s_logic_out * ROD_SLAVE_RATIO;
    }

    out = float_constrain(out, -ROD_CURRENT_MAX, ROD_CURRENT_MAX);

    r->out = (int16_t)(out * r->sign);

    return r->out;
}

static void rod_pid_init(rod_motor_t *r)
{
    pid_config_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.Kp            = ROD_SPEED_KP;
    cfg.Ki            = ROD_SPEED_KI;
    cfg.MaxOut        = ROD_CURRENT_MAX;
    cfg.Improve       = PID_Integral_Limit | PID_Derivative_On_Measurement;
    cfg.IntegralLimit = ROD_SPEED_ILIM;

    r->pid_speed = pid_register(&cfg);
}

/**
 * @brief 注册两个丝杆电机
 * @note  须早于 MotorTask 首次发帧，ID5/ID6 占 0x1FF 槽 0/1
 */
static void rod_motor_init(void)
{
    static const uint8_t s_ids[ROD_COUNT]   = {ROD_ID_MASTER, ROD_ID_SLAVE};
    static const float   s_signs[ROD_COUNT] = {ROD_SIGN_MASTER, ROD_SIGN_SLAVE};

    dj_motor_config_t mcfg;
    uint8_t           i;

    for (i = 0; i < ROD_MOTOR_NUM; i++)
    {
        s_rod[i].sign = s_signs[i];

        /* 只有主机跑速度环，从机跟随电流 */
        if (i == ROD_MASTER)
        {
            rod_pid_init(&s_rod[i]);
        }

        memset(&mcfg, 0, sizeof(mcfg));
        mcfg.type    = DJ_MOTOR_M2006;
        mcfg.bus     = ROD_CAN_BUS;
        mcfg.id      = s_ids[i];
        mcfg.control       = rod_ctrl_cb;
        mcfg.ctx           = &s_rod[i];
        mcfg.overspeed_rpm = ROD_OVERSPEED_RPM;

        s_rod[i].motor = dj_motor_register(&mcfg);

        if (s_rod[i].motor != NULL)
        {
            dj_motor_enable(s_rod[i].motor);
        }
    }
}

/* --------------------------------- 接口 ---------------------------------- */

void special_get_diag(special_diag_t *out)
{
    if (out == NULL)
    {
        return;
    }

    memcpy(out, (const void *)&g_special_diag, sizeof(special_diag_t));
}

/* ------------------------------- 线程入口 -------------------------------- */

void StartSpecialTask(void const *argument)
{
    uint32_t last_print = 0U;
    uint8_t  i;

    (void)argument;

    memset((void *)&g_special_diag, 0, sizeof(g_special_diag));
    memset(s_rod, 0, sizeof(s_rod));
    task_stat_init(&s_stat, SPECIAL_PERIOD_MS);

#if ENABLE_SPECIAL_ROD
    rod_motor_init();

    log_printf("[ROD] up: can%u id%u/%u max=%.0frpm limit=%.0fdeg\r\n",
               ROD_CAN_BUS, ROD_ID_MASTER, ROD_ID_SLAVE,
               (double)ROD_MAX_OUT_RPM, (double)ROD_LIMIT_DEG);
#else
    log_printf("[ROD] disabled by ENABLE_SPECIAL_ROD\r\n");
#endif

    for (;;)
    {
        uint32_t    now = HAL_GetTick();
        rod_state_e state = ROD_STATE_STOP;
        int16_t     cmd;
        float       target = 0.0f;
        float       rod_deg;

        task_stat_begin(&s_stat, now);

        cmd = cmd_get_rod_cmd();

        /* 整车失能时不接受命令 */
        if (cmd_get_pitch_request() == 0U)
        {
            cmd = 0;
        }

        /* 任一电机离线立即收令：掉线期间反馈不可信，
         * 速度环会把"测得 0 转速"当成堵转，持续给满电流 */
        if ((s_rod[ROD_MASTER].motor == NULL) || (s_rod[ROD_SLAVE].motor == NULL)
            || (s_rod[ROD_MASTER].motor->measure.online == 0U)
            || (s_rod[ROD_SLAVE].motor->measure.online == 0U))
        {
            cmd              = 0;
            s_target_out_rpm = 0.0f;
            s_logic_out      = 0.0f;
        }

        if (cmd != 0)
        {
            target = (float)cmd / ROD_CMD_MAX * ROD_MAX_OUT_RPM;
        }

        rod_deg = s_rod[ROD_MASTER].total_deg / ROD_GEAR_RATIO;

        /* 软限位：接近端部按剩余行程减速，到端部禁止继续同向 */
        if (target > 0.0f)
        {
            float room = ROD_LIMIT_DEG - rod_deg;

            if (room <= 0.0f)
            {
                target = 0.0f;
            }
            else if (room < ROD_LIMIT_SLOW_DEG)
            {
                target *= room / ROD_LIMIT_SLOW_DEG;
            }
        }
        else if (target < 0.0f)
        {
            float room = ROD_LIMIT_DEG + rod_deg;

            if (room <= 0.0f)
            {
                target = 0.0f;
            }
            else if (room < ROD_LIMIT_SLOW_DEG)
            {
                target *= room / ROD_LIMIT_SLOW_DEG;
            }
        }

        if (s_fault != 0U)
        {
            target = 0.0f;
        }

        s_target_out_rpm = rod_ramp(s_target_out_rpm, target,
                                    ROD_ACC_RPM_PER_MS * (float)SPECIAL_PERIOD_MS);

        /* 任一电机掉线后重新取角度基准，避免恢复时误判不同步 */
        if ((s_rod[ROD_MASTER].motor == NULL) || (s_rod[ROD_SLAVE].motor == NULL)
            || (s_rod[ROD_MASTER].motor->measure.online == 0U)
            || (s_rod[ROD_SLAVE].motor->measure.online == 0U))
        {
            s_diff_based = 0U;
        }

        /* 两电机角度差：上电先记基准，偏差超限判不同步 */
#if ROD_ANGLE_DIFF_ENABLE
        if ((s_rod[ROD_MASTER].motor != NULL) && (s_rod[ROD_SLAVE].motor != NULL)
            && (s_rod[ROD_MASTER].motor->measure.online != 0U)
            && (s_rod[ROD_SLAVE].motor->measure.online != 0U))
        {
            float diff = s_rod[ROD_MASTER].total_deg - s_rod[ROD_SLAVE].total_deg;

            if (s_diff_based == 0U)
            {
                s_diff_base  = diff;
                s_diff_based = 1U;
            }
            else if (fabsf(diff - s_diff_base) > ROD_ANGLE_DIFF_MAX)
            {
                s_fault |= 0x02U;
            }
        }
#endif

        /* 堵转：电流大且转子转速低并持续 ROD_STALL_MS */
        if ((fabsf(s_logic_out) > ROD_STALL_CURRENT)
            && (fabsf(s_rod[ROD_MASTER].act_rpm) < ROD_STALL_RPM))
        {
            if (s_stall_t0 == 0U)
            {
                s_stall_t0 = now;
            }
            else if ((now - s_stall_t0) >= ROD_STALL_MS)
            {
                s_fault |= 0x01U;
            }
        }
        else
        {
            s_stall_t0 = 0U;
        }

        /* sw2 上档复位故障与角度基准 */
        if (cmd_get_pitch_request() == 0U)
        {
            s_fault      = 0U;
            s_diff_based = 0U;
            s_stall_t0   = 0U;
        }

        if (s_fault != 0U)
        {
            state = ROD_STATE_FAULT;
        }
        else if ((rod_deg >= ROD_LIMIT_DEG) || (rod_deg <= -ROD_LIMIT_DEG))
        {
            state = ROD_STATE_LIMIT;
        }
        else if (s_target_out_rpm > 1.0f)
        {
            state = ROD_STATE_FWD;
        }
        else if (s_target_out_rpm < -1.0f)
        {
            state = ROD_STATE_BACK;
        }

        g_special_diag.loop_cnt    = s_stat.loop_cnt;
        g_special_diag.state       = state;
        g_special_diag.target_rpm  = s_target_out_rpm;
        g_special_diag.act_rpm     = s_rod[ROD_MASTER].act_rpm / ROD_GEAR_RATIO;
        g_special_diag.rod_deg     = rod_deg;
        g_special_diag.out_master  = s_rod[ROD_MASTER].out;
        g_special_diag.out_slave   = s_rod[ROD_SLAVE].out;
        g_special_diag.fault       = s_fault;
        g_special_diag.online_mask = 0U;

        for (i = 0; i < ROD_MOTOR_NUM; i++)
        {
            if ((s_rod[i].motor != NULL) && (s_rod[i].motor->measure.online))
            {
                g_special_diag.online_mask |= (uint8_t)(1U << i);
            }
        }

#if ENABLE_DIAG_SPECIAL
        if ((now - last_print) >= 1000U)
        {
            last_print = now;
            log_printf("[ROD] st=%u tgt=%.0f act=%.0f deg=%.0f out=%d/%d on=%u flt=%u\r\n",
                       (unsigned)state, (double)s_target_out_rpm,
                       (double)g_special_diag.act_rpm, (double)rod_deg,
                       (int)g_special_diag.out_master, (int)g_special_diag.out_slave,
                       (unsigned)g_special_diag.online_mask, (unsigned)s_fault);
        }
#endif

        task_stat_end(&s_stat, HAL_GetTick());
        osDelay(SPECIAL_PERIOD_MS);
    }
}
