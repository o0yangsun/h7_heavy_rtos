/**
  ******************************************************************************
  * @file    yaw_drive.c
  * @brief   下板 yaw 速度内环实现，详见 yaw_drive.h
  ******************************************************************************
  */

#include "yaw_drive.h"
#include "dj_motor.h"
#include "pid.h"
#include "board_link.h"
#include "board_proto.h"
#include "board_role.h"
#include "robot.h"
#include "robot_config.h"
#include "user_lib.h"
#include "log_uart.h"
#include "main.h"

#include <math.h>
#include <string.h>

#if (BOARD_ROLE == BOARD_ROLE_CHASSIS) && ENABLE_BOARD_LINK

typedef struct
{
    dj_motor_object_t *motor;
    pid_obj_t         *pid_speed;
    volatile float     ref_dps;     /**< 链路下发的目标角速度 */
    volatile float     fb_dps;      /**< 上板 IMU 实测角速度，链路下发 */
    volatile float     act_dps;     /**< 低通后的实测角速度 */
    volatile int16_t   out;
    volatile uint8_t   enabled;
    volatile int16_t   limit;       /**< 当前输出上限，锁头与对接层不同 */
    float              rpm_lpf;     /**< 低通后的转速反馈，rpm */
    int8_t             ref_sign;    /**< 目标角速度方向，用于换向积分复位 */
} yaw_drive_t;

static yaw_drive_t s_yaw;

/**
 * @brief yaw 速度环，在 MotorTask 的 1 kHz 上下文里跑
 * @note  GM6020 直驱，减速比 1，反馈即输出轴转速
 */
static int16_t yaw_ctrl_cb(const dj_motor_measure_t *m, void *ctx)
{
    yaw_drive_t *y = (yaw_drive_t *)ctx;
    float        rpm_meas;
    float        rpm_ref;
    float        err;
    float        out;

    if ((y == NULL) || (m == NULL) || (y->pid_speed == NULL))
    {
        return 0;
    }

    if ((!m->online) || (y->enabled == 0U))
    {
        pid_clear(y->pid_speed);
        y->out      = 0;
        y->rpm_lpf  = 0.0f;
        y->act_dps  = 0.0f;
        y->ref_sign = 0;
        return 0;
    }

    /* GM6020 自带转速分辨率 1 rpm（6 °/s），静止与亚 rpm 段恒为 0，
     * 积分会在死区内持续累积再突然破静摩擦过冲；改用上板 IMU 角速度。 */
    rpm_meas = y->fb_dps / RPM_2_ANGLE_PER_SEC;
    rpm_ref  = y->ref_dps / RPM_2_ANGLE_PER_SEC;

    /* 编码器 1 ms 窗口的量化噪声约 ±1 rpm，KP 放大后成为高频嗡声 */
    y->rpm_lpf += YAW_SPEED_LPF_ALPHA * (rpm_meas - y->rpm_lpf);
    y->act_dps  = y->rpm_lpf * RPM_2_ANGLE_PER_SEC;

    /* 目标角速度换向时清积分，避免反向时积分饱和拖慢换向 */
    {
        int8_t s = 0;

        if (y->ref_dps > YAW_SPEED_REV_RESET_DPS)
        {
            s = 1;
        }
        else if (y->ref_dps < -YAW_SPEED_REV_RESET_DPS)
        {
            s = -1;
        }

        if ((s != 0) && (y->ref_sign != 0) && (s != y->ref_sign))
        {
            pid_clear(y->pid_speed);
        }

        y->ref_sign = s;
    }

    err = rpm_ref - y->rpm_lpf;
    out = pid_calculate(y->pid_speed, y->rpm_lpf, rpm_ref);

    /* 出力被限幅且误差仍指向限幅方向时撤销本周期积分，避免退饱和时过冲振荡 */
    if (out > (float)y->limit)
    {
        if (err > 0.0f)
        {
            y->pid_speed->Iout -= y->pid_speed->ITerm;
            out -= y->pid_speed->ITerm;
        }
        if (out > (float)y->limit)
        {
            out = (float)y->limit;
        }
    }
    else if (out < -(float)y->limit)
    {
        if (err < 0.0f)
        {
            y->pid_speed->Iout -= y->pid_speed->ITerm;
            out -= y->pid_speed->ITerm;
        }
        if (out < -(float)y->limit)
        {
            out = -(float)y->limit;
        }
    }

    y->out = (int16_t)(out * GIM_YAW_SIGN);

    return y->out;
}

void yaw_drive_init(void)
{
    dj_motor_config_t mcfg;
    pid_config_t      pcfg;

    memset(&s_yaw, 0, sizeof(s_yaw));

    pcfg = (pid_config_t)INIT_PID_CONFIG(YAW_SPEED_KP, YAW_SPEED_KI, 0.0f,
                                         YAW_SPEED_ILIM, YAW_MAX_VOLT,
                                         PID_Integral_Limit
                                         | PID_Derivative_On_Measurement);
    s_yaw.pid_speed = pid_register(&pcfg);
    s_yaw.limit     = (int16_t)GIM_YAW_HOLD_MAX_OUT;   /* 默认锁头上限 */

    memset(&mcfg, 0, sizeof(mcfg));
    mcfg.type    = DJ_MOTOR_GM6020;
    mcfg.bus     = CAN_YAW;
    mcfg.id      = GIM_YAW_ID;
    mcfg.control       = yaw_ctrl_cb;
    mcfg.ctx           = &s_yaw;
    mcfg.overspeed_rpm = YAW_OVERSPEED_RPM;

    s_yaw.motor = dj_motor_register(&mcfg);

    if (s_yaw.motor != NULL)
    {
        dj_motor_enable(s_yaw.motor);
    }

    log_printf("[YAW] drive can%u id%u %s\r\n", CAN_YAW, GIM_YAW_ID,
               (s_yaw.motor != NULL) ? "ok" : "register FAILED");
}

void yaw_drive_update(void)
{
    bd_cmd_t c;

    if (bd_link_get_cmd(&c) == 0U)
    {
        /* 链路失效：目标清零并停止出力，由底盘速度环保持电刹 */
        s_yaw.enabled = 0U;
        s_yaw.ref_dps = 0.0f;
        s_yaw.fb_dps  = 0.0f;
        return;
    }

    if (bd_link_peer_ok() == 0U)
    {
        /* 握手、协议版本或对端角色不匹配时不执行 yaw 参考 */
        s_yaw.enabled = 0U;
        s_yaw.ref_dps = 0.0f;
        s_yaw.fb_dps  = 0.0f;
        return;
    }

    if ((c.flags & BD_CMD_F_REF_ANGLE) != 0U)
    {
        /* 角度参考模式尚未实现。角度值当角速度用会被放大 10 倍，
         * 直接拒绝出力比误动作安全。 */
        s_yaw.enabled = 0U;
        s_yaw.ref_dps = 0.0f;
        s_yaw.fb_dps  = 0.0f;
        return;
    }

    s_yaw.ref_dps = (float)c.yaw_ref * BD_SCALE_DPS10;
    s_yaw.fb_dps  = (float)c.yaw_speed_d10 * BD_SCALE_DPS10;
    s_yaw.enabled = ((c.flags & BD_CMD_F_YAW_EN) != 0U) ? 1U : 0U;

    /* 对接层需要更大的手动力矩，锁头保持小上限避免抖动 */
    s_yaw.limit = (c.aux_layer != 0U) ? (int16_t)GIM_YAW_MANUAL_MAX_OUT
                                      : (int16_t)GIM_YAW_HOLD_MAX_OUT;
}

float yaw_drive_get_ref(void)
{
    return s_yaw.ref_dps;
}

float yaw_drive_get_actual(void)
{
    return s_yaw.act_dps;
}

uint8_t yaw_drive_is_enabled(void)
{
    return s_yaw.enabled;
}

uint16_t yaw_drive_get_ecd(void)
{
    return (s_yaw.motor != NULL) ? s_yaw.motor->measure.ecd : 0U;
}

int16_t yaw_drive_get_rpm(void)
{
    return (s_yaw.motor != NULL) ? s_yaw.motor->measure.speed_rpm : 0;
}

int16_t yaw_drive_get_current(void)
{
    return (s_yaw.motor != NULL) ? s_yaw.motor->measure.real_current : 0;
}

#else /* 非下板或链路关闭 */

void yaw_drive_init(void) {}
void yaw_drive_update(void) {}
float yaw_drive_get_ref(void) { return 0.0f; }
float yaw_drive_get_actual(void) { return 0.0f; }
uint8_t yaw_drive_is_enabled(void) { return 0U; }
uint16_t yaw_drive_get_ecd(void) { return 0U; }
int16_t yaw_drive_get_rpm(void) { return 0; }
int16_t yaw_drive_get_current(void) { return 0; }

#endif
