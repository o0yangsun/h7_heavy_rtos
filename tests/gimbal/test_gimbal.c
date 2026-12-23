/* Native simulation for GimbalTask target generation, IMU angle loops and vision handling. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../../Common/Task/Gimbal/gimbal_task.c"

#define DEG2RAD 0.017453292519943295f

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint32_t tick;
static ins_attitude_t g_test_att;
static trans_vision_cmd_t g_test_vision;
static uint8_t g_test_gimbal_mode = 0xFFU;
static uint8_t g_auto_aim_req = 0U;
static uint8_t g_gimbal_req = 0U;
static uint8_t g_pitch_req = 1U;
static uint8_t g_yaw_recenter = 0U;
static int16_t g_test_wheel = 0;
static float   g_test_yaw_manual_dps = 0.0f;
static dj_motor_object_t g_pitch_motor;

uint32_t HAL_GetTick(void) { return tick; }
void log_printf(const char *fmt, ...) { (void)fmt; }

void ins_get_attitude(ins_attitude_t *out)
{
    *out = g_test_att;
}

uint8_t cmd_get_auto_aim_request(void) { return g_auto_aim_req; }
uint8_t cmd_get_gimbal_request(void) { return g_gimbal_req; }
uint8_t cmd_get_pitch_request(void) { return g_pitch_req; }
int16_t cmd_get_wheel(void) { return g_test_wheel; }
float cmd_get_yaw_manual_dps(void) { return g_test_yaw_manual_dps; }

uint8_t cmd_take_yaw_recenter(void)
{
    uint8_t v = g_yaw_recenter;

    g_yaw_recenter = 0U;
    return v;
}

uint8_t cmd_take_yaw_lock_event(void)
{
    return 0U;
}

uint8_t cmd_is_fine_docking(void)
{
    return 0U;
}

void trans_get_vision(trans_vision_cmd_t *out)
{
    *out = g_test_vision;
}

void trans_set_gimbal_mode(uint8_t mode)
{
    g_test_gimbal_mode = mode;
}

dj_motor_object_t *dj_motor_register(const dj_motor_config_t *cfg)
{
    (void)cfg;
    return &g_pitch_motor;
}

void dj_motor_enable(dj_motor_object_t *motor)
{
    if (motor != NULL)
    {
        motor->stopped = false;
    }
}

void dj_motor_relax(dj_motor_object_t *motor)
{
    if (motor != NULL)
    {
        motor->stopped = true;
    }
}

static void init_gimbal(void)
{
    uint8_t i;

    for (i = 0U; i < AXIS_COUNT; i++)
    {
        memset(&s_axis[i], 0, sizeof(s_axis[i]));
    }

    tick = 200000U;
    g_test_att.valid = 1U;

    for (i = 0U; i < AXIS_COUNT; i++)
    {
        s_axis[i].sign  = s_axis_cfg[i].sign;
        s_axis[i].index = i;
        axis_pid_init(&s_axis[i]);
    }
    s_axis[AXIS_YAW].motor   = NULL;
    s_axis[AXIS_PITCH].motor = &g_pitch_motor;
}

static void reset_state(void)
{
    uint8_t i;

    for (i = 0U; i < AXIS_COUNT; i++)
    {
        s_axis[i].center_ecd     = 0U;
        s_axis[i].center_ins_deg = 0.0f;
        s_axis[i].center_ready   = false;
        s_axis[i].ins_locked     = false;
        s_axis[i].target_deg     = 0.0f;
        s_axis[i].target_ref_deg = 0.0f;
        s_axis[i].target_ref_vel_dps = 0.0f;
        s_axis[i].target_dps     = 0.0f;
        s_axis[i].out_volt       = 0;
        s_axis[i].rpm_lpf        = 0.0f;
        pid_clear(s_axis[i].pid_angle);
        pid_clear(s_axis[i].pid_speed);
    }

    memset(&g_pitch_motor, 0, sizeof(g_pitch_motor));
    g_pitch_motor.measure.online = true;
    memset(&s_fdb, 0, sizeof(s_fdb));

    s_mode                = GIMBAL_MODE_ANGLE;
    s_homed               = true;
    s_yaw_lock            = 0U;
    s_yaw_manual_dps      = 0.0f;
    s_yaw_target_rate_dps = 0.0f;
    s_pitch_target_rate_dps = 0.0f;
    s_yaw_still_ms        = 0U;
    s_yaw_last_raw_deg    = 0.0f;
    s_yaw_last_valid      = 0U;
    s_yaw_ref_dps         = 0.0f;
    s_yaw_ref_valid       = 0U;
    s_auto_aim_armed      = 0U;
    s_auto_aim_was        = 0U;
    s_vision_pitch_active = 0U;
    s_vision_yaw_ff_dps   = 0.0f;
    s_vision_tracking     = 0U;
    s_vision_seq          = 0U;
    s_vision_yaw_reject   = 0U;
    s_vision_yaw_target_last = 0.0f;
    s_vision_has_target      = 0U;
    s_vision_tick_last       = 0U;
    s_vision_spin            = 0U;
    s_pitch_capture_pending = 1U;
    s_yaw_capture_pending   = 1U;
    s_imu_invalid_latched   = 0U;
    s_imu_invalid_ms        = 0U;

    g_auto_aim_req   = 0U;
    g_gimbal_req     = 0U;
    g_pitch_req      = 1U;
    g_yaw_recenter   = 0U;
    g_test_wheel     = 0;
    g_test_yaw_manual_dps = 0.0f;

    memset(&g_test_att, 0, sizeof(g_test_att));
    g_test_att.valid = 1U;
    memset(&g_test_vision, 0, sizeof(g_test_vision));
}

/* pitch：IMU 角度外环 + 编码器低通速度内环，ANGLE 与视觉分支共用 */
static void test_pitch_imu_angle_loop(void)
{
    dj_motor_measure_t m;
    int16_t out;

    reset_state();
    memset(&m, 0, sizeof(m));
    m.online = true;
    s_mode = GIMBAL_MODE_ANGLE;

    g_test_att.valid  = 1U;
    g_test_att.pitch  = (GIM_PITCH_IMU_ZERO_DEG + 10.0f) * DEG2RAD;
    g_test_att.gyro[1] = 5.0f * DEG2RAD;

    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out == 0);
    assert(s_axis[AXIS_PITCH].center_ready);
    assert(fabsf(s_axis[AXIS_PITCH].center_ins_deg - GIM_PITCH_IMU_ZERO_DEG) < 1e-5f);

    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(s_axis[AXIS_PITCH].ins_locked);
    assert(fabsf(s_fdb.pitch_deg - (-10.0f)) < 1e-3f);
    /* 速度反馈只来自编码器，gyro[1] 不参与 */
    assert(fabsf(s_fdb.pitch_speed_dps) < 1e-3f);

    /* 编码器反馈一阶低通：raw 5 rpm 逻辑 -5 rpm，lpf=-0.75 rpm */
    m.speed_rpm_f = 5.0f;
    s_axis[AXIS_PITCH].rpm_lpf = 0.0f;
    (void)axis_control(&s_axis[AXIS_PITCH], &m);
    assert(fabsf(s_fdb.pitch_speed_dps - (-0.75f * RPM_2_ANGLE_PER_SEC / GIM_PITCH_GEAR_RATIO)) < 1e-3f);

    /* 视觉角度环：目标比当前角小 2°，外环输出限幅到 -PITCH_ANGLE_MAX */
    s_vision_pitch_active = 1U;
    s_axis[AXIS_PITCH].target_deg = -12.0f;
    gimbal_pitch_profile_sync();
    s_axis[AXIS_PITCH].rpm_lpf = -5.0f;
    s_axis[AXIS_PITCH].ref_slew_dps = -PITCH_ANGLE_MAX;
    m.speed_rpm_f = 5.0f;
    pid_clear(s_axis[AXIS_PITCH].pid_angle);
    pid_clear(s_axis[AXIS_PITCH].pid_speed);
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out > 0);
    assert((out >= 6286) && (out <= 6288));
    assert(fabsf(s_fdb.pitch_speed_dps - (-5.0f * RPM_2_ANGLE_PER_SEC / GIM_PITCH_GEAR_RATIO)) < 1e-3f);

    /* 非视觉 ANGLE 模式同样走 IMU 角度外环 */
    s_vision_pitch_active = 0U;
    s_axis[AXIS_PITCH].target_deg = -12.0f;
    gimbal_pitch_profile_sync();
    s_axis[AXIS_PITCH].rpm_lpf = -5.0f;
    s_axis[AXIS_PITCH].ref_slew_dps = -PITCH_ANGLE_MAX;
    m.speed_rpm_f = 5.0f;
    pid_clear(s_axis[AXIS_PITCH].pid_angle);
    pid_clear(s_axis[AXIS_PITCH].pid_speed);
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out > 0);
    assert((out >= 6286) && (out <= 6288));

    /* 速度参考按 PITCH_REF_ACC_DPS2 限斜率：首周期只给到一档加速度 */
    s_vision_pitch_active = 0U;
    s_axis[AXIS_PITCH].target_deg = -12.0f;
    gimbal_pitch_profile_sync();
    s_axis[AXIS_PITCH].rpm_lpf = 0.0f;
    s_axis[AXIS_PITCH].ref_slew_dps = 0.0f;
    m.speed_rpm_f = 0.0f;
    pid_clear(s_axis[AXIS_PITCH].pid_angle);
    pid_clear(s_axis[AXIS_PITCH].pid_speed);
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out > 0);
    assert(out < 400);
    assert(fabsf(s_axis[AXIS_PITCH].ref_slew_dps + PITCH_REF_ACC_DPS2 * 0.001f) < 1e-5f);

    /* 目标等于当前角且静止时零输出 */
    s_axis[AXIS_PITCH].target_deg = -10.0f;
    gimbal_pitch_profile_sync();
    s_axis[AXIS_PITCH].rpm_lpf = 0.0f;
    s_axis[AXIS_PITCH].ref_slew_dps = 0.0f;
    m.speed_rpm_f = 0.0f;
    pid_clear(s_axis[AXIS_PITCH].pid_angle);
    pid_clear(s_axis[AXIS_PITCH].pid_speed);
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out == 0);
}

/* pitch：IMU 无效时立即输出 0 并清 PID */
static void test_pitch_imu_invalid(void)
{
    dj_motor_measure_t m;
    int16_t out;

    reset_state();
    memset(&m, 0, sizeof(m));
    m.online = true;
    s_mode = GIMBAL_MODE_ANGLE;
    s_vision_pitch_active = 1U;
    s_axis[AXIS_PITCH].center_ready = true;
    s_axis[AXIS_PITCH].center_ins_deg = GIM_PITCH_IMU_ZERO_DEG;
    s_axis[AXIS_PITCH].target_deg = -12.0f;
    gimbal_pitch_profile_sync();
    g_test_att.valid = 1U;
    g_test_att.pitch = (GIM_PITCH_IMU_ZERO_DEG + 10.0f) * DEG2RAD;

    /* 首次锁定帧只建立 IMU 锁定，不输出 */
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out == 0);
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out != 0);

    g_test_att.valid = 0U;
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out == 0);
    assert(s_axis[AXIS_PITCH].out_volt == 0);
    assert(s_axis[AXIS_PITCH].rpm_lpf == 0.0f);
    assert(s_axis[AXIS_PITCH].ins_locked == true);
    assert(s_axis[AXIS_PITCH].pid_angle->Output == 0.0f);
    assert(s_axis[AXIS_PITCH].pid_angle->Iout == 0.0f);
    assert(s_axis[AXIS_PITCH].pid_speed->Output == 0.0f);
    assert(s_axis[AXIS_PITCH].pid_speed->Iout == 0.0f);

    /* 非视觉 ANGLE 模式同样禁止用无效 IMU 出力 */
    s_vision_pitch_active = 0U;
    s_axis[AXIS_PITCH].target_deg = -12.0f;
    gimbal_pitch_profile_sync();
    s_axis[AXIS_PITCH].pid_angle->Output = 10.0f;
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out == 0);
    assert(s_axis[AXIS_PITCH].out_volt == 0);

    /* IMU 短暂恢复后保持锁定与目标，直接继续出力 */
    g_test_att.valid = 1U;
    out = axis_control(&s_axis[AXIS_PITCH], &m);
    assert(out != 0);
    assert(s_axis[AXIS_PITCH].ins_locked == true);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - (-12.0f)) < 1e-4f);
}

/* pitch：拨轮死区保持、积分、限幅、松手保持与 auto_aim 屏蔽 */
static void test_pitch_wheel_target(void)
{
    uint8_t i;
    float before;

    reset_state();
    s_mode = GIMBAL_MODE_ANGLE;
    g_test_att.valid = 1U;
    g_test_att.pitch = (GIM_PITCH_IMU_ZERO_DEG + 10.0f) * DEG2RAD; /* 逻辑角 -10° */

    /* 首次使能：待捕获目标取当前 IMU pitch */
    gimbal_pitch_target_step(0U);
    assert(s_pitch_capture_pending == 0U);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - (-10.0f)) < 1e-4f);

    /* 死区内目标保持 */
    before = s_axis[AXIS_PITCH].target_deg;
    g_test_wheel = PITCH_WHEEL_DEADBAND;
    gimbal_pitch_target_step(0U);
    assert(s_axis[AXIS_PITCH].target_deg == before);
    g_test_wheel = -PITCH_WHEEL_DEADBAND;
    gimbal_pitch_target_step(0U);
    assert(s_axis[AXIS_PITCH].target_deg == before);
    assert(s_pitch_target_rate_dps == 0.0f);

    /* 拨轮积分：330 约半偏，每 1 ms 按满偏速率比例增加 */
    {
        float step = 330.0f / PITCH_WHEEL_RAW_MAX * PITCH_WHEEL_MAX_DPS * 0.001f;

        g_test_wheel = 330;
        gimbal_pitch_target_step(0U);
        assert(fabsf(s_axis[AXIS_PITCH].target_deg - (before + step)) < 1e-4f);
        assert(fabsf(s_pitch_target_rate_dps - step * 1000.0f) < 1e-3f);
        for (i = 0U; i < 9U; i++)
        {
            gimbal_pitch_target_step(0U);
        }
        assert(fabsf(s_axis[AXIS_PITCH].target_deg - (before + 10.0f * step)) < 1e-4f);
    }

    /* 松手停在当前目标角 */
    before = s_axis[AXIS_PITCH].target_deg;
    g_test_wheel = 0;
    for (i = 0U; i < 50U; i++)
    {
        gimbal_pitch_target_step(0U);
    }
    assert(s_axis[AXIS_PITCH].target_deg == before);
    assert(s_pitch_target_rate_dps == 0.0f);

    /* 限幅 */
    s_axis[AXIS_PITCH].target_deg = GIM_PITCH_MAX_DEG - 0.01f;
    g_test_wheel = 660;
    for (i = 0U; i < 10U; i++)
    {
        gimbal_pitch_target_step(0U);
    }
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - GIM_PITCH_MAX_DEG) < 1e-4f);

    s_axis[AXIS_PITCH].target_deg = GIM_PITCH_MIN_DEG + 0.01f;
    g_test_wheel = -660;
    for (i = 0U; i < 10U; i++)
    {
        gimbal_pitch_target_step(0U);
    }
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - GIM_PITCH_MIN_DEG) < 1e-4f);

    /* auto_aim 与 RELAX 期间拨轮不修改目标 */
    s_axis[AXIS_PITCH].target_deg = 5.0f;
    g_test_wheel = 660;
    gimbal_pitch_target_step(1U);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - 5.0f) < 1e-4f);

    s_mode = GIMBAL_MODE_RELAX;
    gimbal_pitch_target_step(0U);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - 5.0f) < 1e-4f);
}

/* pitch：使能/RELAX 恢复时按当前 IMU 捕获目标，IMU 无效时等待 */
static void test_pitch_capture_on_enable(void)
{    reset_state();
    s_mode = GIMBAL_MODE_RELAX;
    s_axis[AXIS_PITCH].target_deg = 9.0f;
    g_test_att.valid = 0U;
    g_test_wheel = 660;
    s_pitch_capture_pending = 1U;

    /* IMU 无效：不捕获、不积分，保留待捕获标志 */
    gimbal_pitch_target_step(0U);
    assert(s_pitch_capture_pending == 1U);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - 9.0f) < 1e-4f);

    /* 恢复后从 RELAX 使能：取当前 IMU 角 */
    s_mode = GIMBAL_MODE_ANGLE;
    g_test_wheel = 0;
    g_test_att.valid = 1U;
    g_test_att.pitch = (GIM_PITCH_IMU_ZERO_DEG - 7.0f) * DEG2RAD; /* 逻辑角 +7° */
    gimbal_request_pitch_capture();
    assert(s_pitch_capture_pending == 0U);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - 7.0f) < 1e-4f);

    /* 切档时按新当前角重新捕获，清 PID */
    g_test_att.pitch = (GIM_PITCH_IMU_ZERO_DEG + 3.0f) * DEG2RAD; /* 逻辑角 -3° */
    s_axis[AXIS_PITCH].pid_angle->Iout = 100.0f;
    gimbal_request_pitch_capture();
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - (-3.0f)) < 1e-4f);
    assert(s_axis[AXIS_PITCH].pid_angle->Iout == 0.0f);
    assert(s_axis[AXIS_PITCH].pid_speed->Iout == 0.0f);

    /* 捕获失败时保留待捕获，待 IMU 恢复后由目标步进完成捕获 */
    g_test_att.valid = 0U;
    g_test_att.pitch = (GIM_PITCH_IMU_ZERO_DEG + 4.0f) * DEG2RAD;
    gimbal_request_pitch_capture();
    assert(s_pitch_capture_pending == 1U);
    g_test_att.valid = 1U;
    gimbal_pitch_target_step(0U);
    assert(s_pitch_capture_pending == 0U);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - (-4.0f)) < 1e-4f);
}

static void setup_yaw_outer(float current_center, float raw_deg)
{
    s_mode = GIMBAL_MODE_ANGLE;
    s_axis[AXIS_YAW].center_ready = true;
    s_axis[AXIS_YAW].center_ins_deg = current_center;
    g_test_att.valid = 1U;
    g_test_att.yaw_total = raw_deg * DEG2RAD;
    g_test_att.gyro[2] = 10.0f * DEG2RAD;
    s_yaw_last_valid = 1U;
    s_yaw_last_raw_deg = raw_deg;
    s_yaw_lock = 0U;
    s_auto_aim_armed = 0U;
    s_vision_tracking = 0U;
    s_vision_yaw_ff_dps = 0.0f;
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    pid_clear(s_axis[AXIS_YAW].pid_speed);
}

/* yaw：外环角度 PID、锁头保持、自瞄前馈与 IMU 无效停输出 */
static void test_yaw_outer_loop_and_lock(void)
{
    gimbal_fdb_t fdb;
    float dps = 0.0f;

    reset_state();
    setup_yaw_outer(10.0f, 30.0f);          /* 当前逻辑角 -20° */
    s_axis[AXIS_YAW].target_deg = -20.0f;

    gimbal_yaw_outer_step();
    assert(fabsf(s_fdb.yaw_deg - (-20.0f)) < 1e-3f);
    assert(fabsf(s_fdb.yaw_speed_dps - (-10.0f)) < 1e-3f);
    assert(s_fdb.online[AXIS_YAW] == true);
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - 10.0f * YAW_ANGLE_KD) < 0.02f);

    gimbal_get_fdb(&fdb);
    assert(fdb.online[AXIS_YAW] == true);
    assert(fabsf(fdb.yaw_deg - (-20.0f)) < 1e-3f);

    /* 给定目标角：误差 -10°，外环按 YAW_ANGLE_KP 输出（PID 自身限幅到
     * YAW_ANGLE_MAX），再叠加角速度阻尼并限幅 */
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    s_axis[AXIS_YAW].target_deg = -30.0f;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - clampf(clampf(-10.0f * YAW_ANGLE_KP, -YAW_ANGLE_MAX, YAW_ANGLE_MAX)
                              + 10.0f * YAW_ANGLE_KD, -YAW_ANGLE_MAX, YAW_ANGLE_MAX)) < 0.1f);

    /* RELAX：不输出有效参考 */
    s_mode = GIMBAL_MODE_RELAX;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 0U);
    s_mode = GIMBAL_MODE_ANGLE;

    /* 锁头档不再切断参考，仍由上板角度环主动保持 */
    s_yaw_lock = 1U;
    s_auto_aim_armed = 0U;
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    s_axis[AXIS_YAW].target_deg = -30.0f;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - clampf(clampf(-10.0f * YAW_ANGLE_KP, -YAW_ANGLE_MAX, YAW_ANGLE_MAX)
                              + 10.0f * YAW_ANGLE_KD, -YAW_ANGLE_MAX, YAW_ANGLE_MAX)) < 0.1f);

    /* 自瞄期间忽略锁头；无目标时保持当前角 */
    s_auto_aim_armed = 1U;
    s_yaw_lock = 1U;
    s_vision_tracking = 0U;
    s_vision_yaw_ff_dps = 0.0f;
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    s_axis[AXIS_YAW].target_deg = -20.0f;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - 10.0f * YAW_ANGLE_KD) < 0.02f);

    /* 对接层手动角速度不再旁路外环（s_yaw_manual_dps 非 0 仍走角度环） */
    s_yaw_manual_dps = 50.0f;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - 10.0f * YAW_ANGLE_KD) < 0.02f);
    s_yaw_manual_dps = 0.0f;

    /* 跟踪目标时角速度阻尼以视觉前馈为目标速率，并叠加视觉角速度前馈 */
    s_auto_aim_armed = 1U;
    s_yaw_lock = 0U;
    s_vision_tracking = 1U;
    s_vision_yaw_ff_dps = 40.0f;
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    s_axis[AXIS_YAW].target_deg = -20.0f;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - clampf(clampf(50.0f * YAW_ANGLE_KD, -YAW_ANGLE_MAX,
                                     YAW_ANGLE_MAX) + 40.0f,
                                -VISION_YAW_MAX_DPS, VISION_YAW_MAX_DPS)) < 0.1f);

    s_vision_yaw_ff_dps = 400.0f;
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - clampf(clampf(410.0f * YAW_ANGLE_KD, -YAW_ANGLE_MAX,
                                     YAW_ANGLE_MAX) + 400.0f,
                                -VISION_YAW_MAX_DPS, VISION_YAW_MAX_DPS)) < 0.1f);

    /* IMU 短暂无效：停参考、下线，但保留基准与目标，恢复后继续按原目标保持 */
    g_test_att.valid = 0U;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 0U);
    assert(s_fdb.online[AXIS_YAW] == false);
    assert(s_axis[AXIS_YAW].center_ready == true);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - (-20.0f)) < 1e-4f);

    g_test_att.valid = 1U;
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(s_fdb.online[AXIS_YAW] == true);
    assert(fabsf(s_fdb.yaw_deg - (-20.0f)) < 1e-3f);
}

/* yaw：对接层摇杆积分目标角、回中保持、限幅与 auto_aim 屏蔽 */
static void test_yaw_manual_target(void)
{
    uint8_t i;
    float before;
    float dps = 0.0f;

    reset_state();
    setup_yaw_outer(10.0f, 30.0f);          /* 当前逻辑角 -20° */
    s_axis[AXIS_YAW].target_deg = 0.0f;
    g_test_yaw_manual_dps = 0.0f;

    /* 首次捕获当前 IMU yaw 为目标 */
    gimbal_yaw_target_step(0U);
    assert(s_yaw_capture_pending == 0U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - (-20.0f)) < 1e-4f);

    /* 50 °/s 每 1 ms 增加 0.05°；回中保持 */
    g_test_yaw_manual_dps = 50.0f;
    gimbal_yaw_target_step(0U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - (-19.95f)) < 1e-4f);
    before = s_axis[AXIS_YAW].target_deg;
    g_test_yaw_manual_dps = 0.0f;
    for (i = 0U; i < 50U; i++)
    {
        gimbal_yaw_target_step(0U);
    }
    assert(s_axis[AXIS_YAW].target_deg == before);

    /* 无软限位：手动积分可越过 ±170° 并继续多圈累计 */
    s_axis[AXIS_YAW].target_deg = 169.99f;
    g_test_yaw_manual_dps = 50.0f;
    for (i = 0U; i < 100U; i++)
    {
        gimbal_yaw_target_step(0U);
    }
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 174.99f) < 1e-2f);

    s_axis[AXIS_YAW].target_deg = -169.99f;
    g_test_yaw_manual_dps = -50.0f;
    for (i = 0U; i < 100U; i++)
    {
        gimbal_yaw_target_step(0U);
    }
    assert(fabsf(s_axis[AXIS_YAW].target_deg - (-174.99f)) < 1e-2f);

    s_axis[AXIS_YAW].target_deg = 359.0f;
    g_test_yaw_manual_dps = 50.0f;
    for (i = 0U; i < 100U; i++)
    {
        gimbal_yaw_target_step(0U);
    }
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 364.0f) < 1e-2f);

    /* 直接设定目标同样不限制 yaw，pitch 行程仍限幅 */
    gimbal_set_target(200.0f, 10.0f);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 200.0f) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - 10.0f) < 1e-4f);
    gimbal_set_target(-200.0f, GIM_PITCH_MAX_DEG + 5.0f);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - (-200.0f)) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - GIM_PITCH_MAX_DEG) < 1e-4f);

    /* auto_aim 与 RELAX 期间摇杆不修改目标 */
    s_axis[AXIS_YAW].target_deg = 10.0f;
    g_test_yaw_manual_dps = 50.0f;
    gimbal_yaw_target_step(1U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 10.0f) < 1e-4f);

    s_mode = GIMBAL_MODE_RELAX;
    gimbal_yaw_target_step(0U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 10.0f) < 1e-4f);

    /* 摇杆非零时仍走上板 IMU 角度外环：目标等于当前角则只剩角速度阻尼 */
    s_mode = GIMBAL_MODE_ANGLE;
    s_yaw_manual_dps = 50.0f;
    s_axis[AXIS_YAW].target_deg = -20.0f;
    pid_clear(s_axis[AXIS_YAW].pid_angle);
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - 10.0f * YAW_ANGLE_KD) < 0.02f);

    /* 手动积分目标时外环叠加目标速率前馈与误差微分：
     * 50 + YAW_ANGLE_KP × 0.05 + YAW_ANGLE_KD × (50 - (-10)) */
    g_test_yaw_manual_dps = 50.0f;
    gimbal_yaw_target_step(0U);
    gimbal_yaw_outer_step();
    assert(gimbal_get_yaw_ref(&dps) == 1U);
    assert(fabsf(dps - (50.0f + YAW_ANGLE_KP * 0.05f + 60.0f * YAW_ANGLE_KD)) < 0.1f);
}

/* yaw：重取基准与跳变复位视觉跟踪状态 */
static void test_yaw_recenter_resets_vision(void)
{
    float dps = 0.0f;

    reset_state();
    setup_yaw_outer(10.0f, 30.0f);
    s_vision_tracking = 1U;
    s_vision_seq = 7U;
    s_vision_yaw_ff_dps = 12.0f;
    g_yaw_recenter = 1U;

    gimbal_yaw_outer_step();
    assert(s_vision_tracking == 0U);
    assert(s_vision_seq == 0U);
    assert(s_vision_yaw_ff_dps == 0.0f);
    assert(s_axis[AXIS_YAW].center_ready == false);
    assert(gimbal_get_yaw_ref(&dps) == 0U);

    reset_state();
    setup_yaw_outer(10.0f, 30.0f);
    s_vision_tracking = 1U;
    s_vision_seq = 9U;
    s_vision_yaw_ff_dps = 8.0f;
    s_yaw_last_raw_deg = 0.0f;              /* 下一帧 raw=200°，跳变超过 180° */
    g_test_att.yaw_total = 200.0f * DEG2RAD;
    g_test_att.gyro[2] = 0.0f;

    gimbal_yaw_outer_step();
    assert(s_vision_tracking == 0U);
    assert(s_vision_seq == 0U);
    assert(s_vision_yaw_ff_dps == 0.0f);
    assert(s_axis[AXIS_YAW].center_ready == false);
    assert(gimbal_get_yaw_ref(&dps) == 0U);
}

/* 视觉目标、前馈、跳变保护 */
static void test_vision_target_update(void)
{
    trans_vision_cmd_t v;
    uint32_t rej;

    reset_state();
    s_fdb.yaw_deg = 10.0f;
    s_fdb.pitch_deg = 5.0f;
    s_fdb.online[AXIS_YAW] = true;
    s_axis[AXIS_YAW].target_deg = 10.0f;
    s_axis[AXIS_PITCH].target_deg = 5.0f;

    /* IMU 当前角与反馈一致，供目标丢失/拒绝时重新捕获 */
    s_axis[AXIS_YAW].center_ready = true;
    s_axis[AXIS_YAW].center_ins_deg = 0.0f;
    g_test_att.valid = 1U;
    g_test_att.yaw_total = -10.0f * DEG2RAD;
    g_test_att.pitch = (GIM_PITCH_IMU_ZERO_DEG - 5.0f) * DEG2RAD;
    s_pitch_capture_pending = 0U;
    s_yaw_capture_pending = 0U;

    memset(&v, 0, sizeof(v));
    v.valid = 1U;
    v.mode = 1U;
    v.seq = 1U;
    v.yaw_mdeg = 25000;
    v.pitch_mdeg = -30000;
    v.yaw_vel_mdeg_s = 30000;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_tracking == 1U);
    assert(s_vision_seq == 1U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 25.0f) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - GIM_PITCH_MIN_DEG) < 1e-4f);
    assert(fabsf(s_vision_yaw_ff_dps - 30.0f) < 1e-4f);

    /* mode=2 按有目标处理，pitch 目标限幅，前馈限幅 */
    v.seq = 2U;
    v.mode = 2U;
    v.yaw_mdeg = 15000;
    v.pitch_mdeg = 60000;
    v.yaw_vel_mdeg_s = 1000000;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_tracking == 1U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 15.0f) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - GIM_PITCH_MAX_DEG) < 1e-4f);
    /* 目标从 25° 跳到 15° 视为装甲板切换，前馈清零 */
    assert(s_vision_yaw_ff_dps == 0.0f);

    v.seq = 3U;
    v.mode = 1U;
    v.yaw_mdeg = 15000;
    v.pitch_mdeg = -60000;
    v.yaw_vel_mdeg_s = 0;
    gimbal_vision_update(&v, 1U);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - GIM_PITCH_MIN_DEG) < 1e-4f);

    /* 目标小幅变化但前馈角速度与变化率不一致时丢弃前馈 */
    v.seq = 30U;
    v.mode = 1U;
    v.yaw_mdeg = 17000;
    v.pitch_mdeg = -5000;
    v.yaw_vel_mdeg_s = 200000;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_tracking == 1U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 17.0f) < 1e-4f);
    assert(s_vision_yaw_ff_dps == 0.0f);

    /* 同 seq 不重复更新 */
    v.seq = 30U;
    v.yaw_mdeg = 20000;
    gimbal_vision_update(&v, 1U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 17.0f) < 1e-4f);

    /* 旋转靶标志随目标帧透传 */
    v.seq = 31U;
    v.mode = 1U;
    v.yaw_mdeg = 17000;
    v.pitch_mdeg = -5000;
    v.yaw_vel_mdeg_s = 0;
    v.spin = 1U;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_spin == 1U);
    v.seq = 32U;
    v.spin = 0U;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_spin == 0U);

    /* 单帧目标跳变保护 */
    v.seq = 4U;
    v.yaw_mdeg = (int32_t)((10.0f + VISION_YAW_TARGET_JUMP_DEG + 1.0f) * 1000.0f);
    v.pitch_mdeg = 5000;
    v.yaw_vel_mdeg_s = 20000;
    rej = s_vision_yaw_reject;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_yaw_reject == rej + 1U);
    assert(s_vision_tracking == 0U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 10.0f) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - 5.0f) < 1e-4f);
    assert(s_vision_yaw_ff_dps == 0.0f);

    /* 无目标帧：保持当前角并清前馈 */
    s_vision_tracking = 1U;
    s_axis[AXIS_YAW].target_deg = 40.0f;
    s_axis[AXIS_PITCH].target_deg = 20.0f;
    s_vision_yaw_ff_dps = 12.0f;
    v.seq = 5U;
    v.mode = 0U;
    v.valid = 1U;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_tracking == 0U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 10.0f) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_deg - 5.0f) < 1e-4f);
    assert(s_vision_yaw_ff_dps == 0.0f);

    /* 未开启自瞄时不改动目标 */
    s_axis[AXIS_YAW].target_deg = 33.0f;
    s_vision_tracking = 0U;
    v.seq = 6U;
    v.mode = 1U;
    v.valid = 1U;
    v.yaw_mdeg = 12000;
    v.pitch_mdeg = 0;
    gimbal_vision_update(&v, 0U);
    assert(s_vision_tracking == 0U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 33.0f) < 1e-4f);

    /* yaw 反馈离线时拒绝目标 */
    s_fdb.online[AXIS_YAW] = false;
    v.seq = 7U;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_tracking == 0U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 33.0f) < 1e-4f);

    /* yaw 多圈目标不按 ±170° 夹紧 */
    s_fdb.online[AXIS_YAW] = true;
    s_fdb.yaw_deg = 400.0f;
    v.seq = 8U;
    v.mode = 1U;
    v.valid = 1U;
    v.yaw_mdeg = 450000;
    v.pitch_mdeg = 0;
    v.yaw_vel_mdeg_s = 0;
    gimbal_vision_update(&v, 1U);
    assert(s_vision_tracking == 1U);
    assert(fabsf(s_axis[AXIS_YAW].target_deg - 450.0f) < 1e-4f);
}

/* pitch：目标轨迹缓冲按软限位限幅并按限速/限加速度逼近 */
static void test_pitch_profile_buffer(void)
{
    uint16_t i;
    float    prev;
    float    prev_vel;

    reset_state();
    s_mode = GIMBAL_MODE_ANGLE;
    s_axis[AXIS_PITCH].target_deg = 0.0f;
    gimbal_pitch_profile_sync();

    /* 阶跃目标：软限位内按 PITCH_TARGET_ACC_DPS2 / PITCH_TARGET_MAX_DPS 逼近 */
    s_axis[AXIS_PITCH].target_deg = 100.0f;
    prev     = s_axis[AXIS_PITCH].target_ref_deg;
    prev_vel = s_axis[AXIS_PITCH].target_ref_vel_dps;
    for (i = 0U; i < 5000U; i++)
    {
        gimbal_pitch_profile_step();
        assert(s_axis[AXIS_PITCH].target_ref_deg <= GIM_PITCH_MAX_DEG + 1e-4f);
        assert(s_axis[AXIS_PITCH].target_ref_deg >= prev - 1e-6f);
        if (fabsf(s_axis[AXIS_PITCH].target_ref_deg - GIM_PITCH_MAX_DEG) < 1e-5f)
        {
            assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps) < 1e-4f);
        }
        else
        {
            assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps - prev_vel)
                   <= (PITCH_TARGET_ACC_DPS2 * 0.001f) + 1e-4f);
        }
        assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps)
               <= PITCH_TARGET_MAX_DPS + 1e-4f);
        prev     = s_axis[AXIS_PITCH].target_ref_deg;
        prev_vel = s_axis[AXIS_PITCH].target_ref_vel_dps;
    }
    assert(fabsf(s_axis[AXIS_PITCH].target_ref_deg - GIM_PITCH_MAX_DEG) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps) < 1e-4f);

    /* 反向阶跃到低于俯角软限位的目标，同样限速并停在 GIM_PITCH_MIN_DEG */
    s_axis[AXIS_PITCH].target_deg = -100.0f;
    prev     = s_axis[AXIS_PITCH].target_ref_deg;
    prev_vel = s_axis[AXIS_PITCH].target_ref_vel_dps;
    for (i = 0U; i < 5000U; i++)
    {
        gimbal_pitch_profile_step();
        assert(s_axis[AXIS_PITCH].target_ref_deg >= GIM_PITCH_MIN_DEG - 1e-4f);
        assert(s_axis[AXIS_PITCH].target_ref_deg <= prev + 1e-6f);
        if (fabsf(s_axis[AXIS_PITCH].target_ref_deg - GIM_PITCH_MIN_DEG) < 1e-5f)
        {
            assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps) < 1e-4f);
        }
        else
        {
            assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps - prev_vel)
                   <= (PITCH_TARGET_ACC_DPS2 * 0.001f) + 1e-4f);
        }
        assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps)
               <= PITCH_TARGET_MAX_DPS + 1e-4f);
        prev     = s_axis[AXIS_PITCH].target_ref_deg;
        prev_vel = s_axis[AXIS_PITCH].target_ref_vel_dps;
    }
    assert(fabsf(s_axis[AXIS_PITCH].target_ref_deg - GIM_PITCH_MIN_DEG) < 1e-4f);
    assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps) < 1e-4f);

    /* 捕获/失能同步：参考角立即等于目标命令且速度清零 */
    s_axis[AXIS_PITCH].target_deg = -5.0f;
    gimbal_pitch_profile_sync();
    assert(fabsf(s_axis[AXIS_PITCH].target_ref_deg - (-5.0f)) < 1e-5f);
    assert(fabsf(s_axis[AXIS_PITCH].target_ref_vel_dps) < 1e-5f);
}

int main(void)
{
    init_gimbal();

    test_pitch_imu_angle_loop();
    test_pitch_imu_invalid();
    test_pitch_wheel_target();
    test_pitch_capture_on_enable();
    test_pitch_profile_buffer();
    test_yaw_outer_loop_and_lock();
    test_yaw_manual_target();
    test_yaw_recenter_resets_vision();
    test_vision_target_update();

    printf("PASS: GimbalTask pitch wheel/IMU loops, yaw hold/manual/vision targets\n");
    return 0;
}
