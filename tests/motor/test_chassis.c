/* Native test of the chassis task and the real 1 kHz wheel controller. */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "task.h"
#include "../../Common/Task/Chassis/chassis_task.c"

static dj_motor_object_t motors[CHS_WHEEL_NUM];
static uint32_t tick;
static jmp_buf done;
static float scale = 1.0f;

uint32_t HAL_GetTick(void) { return tick; }
float power_get_scale(void) { return scale; }
void log_printf(const char *fmt, ...) { (void)fmt; }
void yaw_drive_init(void) {}
void yaw_drive_update(void) {}
void trigger_drive_init(void) {}
void trigger_drive_update(void) {}
static ins_attitude_t test_att;
void ins_get_attitude(ins_attitude_t *att) { *att = test_att; }
void dj_motor_enable(dj_motor_object_t *m) { m->stopped = false; }
void dj_motor_relax(dj_motor_object_t *m) { m->stopped = true; }
dj_motor_object_t *dj_motor_register(const dj_motor_config_t *cfg)
{
    return &motors[cfg->id - 1U];
}

static int step(chs_wheel_t *w, float rpm, bool online)
{
    dj_motor_measure_t m = {.online = online, .speed_rpm_f = rpm * w->sign};
    ++tick;
    return (int)(wheel_ctrl_cb(&m, w) * w->sign);
}

static void check_dock_heading(void)
{
    ins_attitude_t att = {.valid = 1, .yaw = PI - 0.01f};
    assert(dock_yaw_correction(24, 0, &att) == 0);
    att.yaw = -PI + 0.002f;
    assert(dock_yaw_correction(24, 0, &att) == 0); /* 越过 ±π，仍在死区 */
    att.yaw += 0.08f;
    float yaw = dock_yaw_correction(24, 0, &att);
    assert(fabsf(yaw * (CHS_LENGTH_A + CHS_LENGTH_B) - 2.4f) < 0.001f);
    assert(dock_yaw_correction(0, -200, &att) == CHS_DOCK_YAW_MAX);
    att.yaw += 0.1f;
    assert(dock_yaw_correction(-200, 0, &att) == 0 && s_dock_yaw_blocked);
    att.yaw -= 0.1f;
    assert(dock_yaw_correction(200, 0, &att) == 0 && s_dock_yaw_blocked);
    assert(dock_yaw_correction(0, 0, &att) == 0 && !s_head_ref_valid);
    assert(!s_dock_yaw_blocked);
    assert(dock_yaw_correction(-200, 0, &att) == 0);
    att.gyro[2] = -0.1f;
    assert(dock_yaw_correction(-200, 0, &att) == -CHS_DOCK_YAW_MAX);
    att.valid = 0;
    assert(dock_yaw_correction(200, 0, &att) == 0 && !s_head_ref_valid);
}

static void check_dock(void)
{
    chs_wheel_t *w = &s_wheel[0];
    assert(s_dock_active && w->ref_rpm > 16 && w->ref_rpm < 17);
    /* 实测小杆量和满杆都要测试。轮子还没动时，前馈与速度环相加。 */
    assert(s_dock_x_share == 1.0f);
    w->ref_rpm = 57.0f;
    int prev = 0;
    for (int i = 0; i < 200; ++i)
    {
        int out = step(w, 0, true);
        assert(out >= prev && out <= CHS_DOCK_DRIVE_MAX);
        assert(i == 0 ? out < 200 : out - prev <= CHS_DOCK_FF_STEP + 1);
        prev = out;
    }
    assert(w->dock_ff == CHS_DOCK_FF_X + CHS_DOCK_FF_START_X);
    assert(prev > w->dock_ff && prev == (int)(w->dock_ff + w->pid_speed->Output));
    assert(step(&s_wheel[3], 0, true) < 80);  /* 每轮单独建立前馈 */

    s_dock_slowest = 1;
    for (int i = 0; i < 10; ++i) step(w, 57, true);
    assert(w->dock_ff == CHS_DOCK_FF_X && w->out_last == CHS_DOCK_FF_X);
    assert(dock_torque_cmd(w, -100) == CHS_DOCK_FF_X - 100);
    w->act_rpm = 120;
    assert(dock_torque_cmd(w, -250) == -250 && w->dock_ff == 0);
    assert(dock_torque_cmd(w, 100) == 0);
    step(w, 0, false);
    w->ref_rpm = 10;
    for (int i = 0; i < 100; ++i) step(w, 0, true);
    assert(fabsf(w->dock_ff - 900) < .01f);
    w->ref_rpm = -10;
    for (int i = 0; i < 4; ++i) step(w, 0, true);
    assert(w->dock_ff == -4 * CHS_DOCK_FF_STEP);
    for (int i = 0; i < 100; ++i) step(w, 0, true);
    scale = 0.5f;
    for (int i = 0; i < 3; ++i) step(w, 0, true);
    assert(w->out_last == (w->dock_ff + w->pid_speed->Output) * scale);
    scale = 1.0f;
    w->ref_rpm = 0;
    for (int i = 0; i < 4; ++i) step(w, 0, true);
    assert(w->dock_ff == 0 && w->out == 0);
    w->ref_rpm = -10;
    step(w, 0, true);
    assert(step(w, 0, false) == 0 && w->dock_ff == 0);

    /* 前后、斜行和横移分开。任意一轮领先时只削减领先轮。 */
    for (int dir = -1; dir <= 1; dir += 2)
    {
        float rpm[4], act[4] = {0};
        mecanum_calc(200 * dir, 0, 0, rpm);
        for (int lead = 0; lead < 4; ++lead)
        {
            act[lead] = 350 * dir;
            s_dock_slowest = dock_slowest_ratio(200 * dir, 0, rpm, act);
            assert(s_dock_slowest == 0);
            for (int i = 0; i < 4; ++i)
            {
                chs_wheel_t *u = &s_wheel[i];
                step(u, 0, false);
                u->ref_rpm = rpm[i];
                for (int j = 0; j < 250; ++j) step(u, act[i], true);
                if (i == lead)
                {
                    assert(u->out_last == 0 && fabsf(u->pid_speed->Iout) < 1);
                }
                else
                {
                    assert(u->out_last * dir > 4000 && fabsf(u->out_last) <= CHS_DOCK_DRIVE_MAX);
                }
            }
            act[lead] = 0;
        }
        assert(dock_slowest_ratio(0, 200 * dir, rpm, act) == 1);
        assert(dock_slowest_ratio(100, 100, rpm, act) == 1);
        s_dock_slowest = 1;
        s_dock_x_share = 0;
        step(w, 0, false);
        w->ref_rpm = 57 * dir;
        for (int i = 0; i < 100; ++i) step(w, 0, true);
        assert(w->dock_ff * dir == CHS_DOCK_FF_Y + CHS_DOCK_FF_START_Y);
        s_dock_x_share = 1;
    }
}

static void check_dock_integral(void)
{
    chs_wheel_t *w = &s_wheel[0];
    pid_obj_t *pid = w->pid_speed;
    assert(s_dock_active && !s_dock_centered);
    step(w, 0, false);

    /* 切入时不能沿用普通挡同向积分。随后模拟目标 477 rpm、轮子尚未转动。 */
    pid->Iout = 2100.0f;
    pid->Ref = 477.0f;
    w->ref_rpm = 477.0f;
    step(w, 0, true);
    assert(pid->Iout > 0 && pid->Iout < 1);
    for (int i = 0; i < 4000; ++i) step(w, 0, true);
    assert(pid->Iout > 0 && pid->Iout < CHS_DOCK_SPEED_I_MAX && w->out_last == CHS_DOCK_DRIVE_MAX);
    assert(pid->IntegralLimit == CHS_SPEED_MAX);

    /* 直接反打。PID 当周期换向，电流仍遵守原有斜率限制。 */
    w->ref_rpm = -477.0f;
    int prev = w->out * w->sign;
    int out = step(w, 0, true);
    assert(pid->Iout < 0 && pid->Iout > -1 && pid->Output < 0);
    assert(prev - out == (int)CHS_OUT_SLEW);
    for (int i = 0; i < 12; ++i) out = step(w, 0, true);
    assert(out < 0);
    for (int i = 0; i < 4000; ++i) step(w, 0, true);
    assert(pid->Iout < 0 && pid->Iout > -CHS_DOCK_SPEED_I_MAX && w->out_last == -CHS_DOCK_DRIVE_MAX);

    /* 单轮过零，其他轮仍有目标时也应清掉该轮积分。 */
    w->ref_rpm = 0;
    step(w, -80, true);
    assert(pid->Iout == 0 && pid->Output > 0);
    /* 此处选 150 rpm，保证总指令限幅不会先于积分限幅生效。 */
    w->ref_rpm = 150;
    for (int i = 0; i < 4000; ++i) step(w, 0, true);
    assert(pid->Iout == CHS_DOCK_SPEED_I_MAX);

    /* 整车回中，即使存在旧轮速目标也不积累或补偿。速度未归零时保留刹车。 */
    s_dock_centered = true;
    w->ref_rpm = 25;
    assert(dock_torque_cmd(w, 1) == 1 && w->dock_ff == 0);
    for (int i = 0; i < 50; ++i) out = step(w, 80, true);
    assert(out < 0 && pid->Iout == 0);
    w->ref_rpm = 0;
    for (int i = 0; i < 100; ++i) out = step(w, 0, true);
    assert(out == 0 && pid->Iout == 0 && w->dock_ff == 0);
    s_dock_centered = false;
    step(w, 0, false);
}

/* At each read the previous frame has completed one ChassisTask iteration. */
void cmd_get_chassis(cmd_chassis_t *out)
{
    static const uint8_t modes[] = {BD_AUX_DOCK, BD_AUX_ACTIVE, 0, BD_AUX_DOCK, 0,
                                    BD_AUX_DOCK, BD_AUX_DOCK, BD_AUX_DOCK, BD_AUX_DOCK, BD_AUX_DOCK};
    static unsigned frame;
    chs_wheel_t *w = &s_wheel[0];
    if (frame == 1)
    {
        check_dock();
        check_dock_integral();
    }
    if (frame == 2 || frame == 3)
    {
        assert(!s_dock_active);
        step(w, 0, false);
        assert(step(w, 0, true) == 400 && step(w, 0, true) == 600);
        assert(w->dock_ff == 0);
        w->pid_speed->Iout = 3500.0f;
        w->ref_rpm = -10;
        step(w, 0, true);
        assert(w->pid_speed->Iout > 3499 && !w->dock_integrating);
        assert(w->pid_speed->IntegralLimit == CHS_SPEED_MAX);
    }
    if (frame == 4)
    {
        step(w, 0, true);
        assert(w->dock_ff == CHS_DOCK_FF_STEP);
        assert(w->pid_speed->Iout > 0 && w->pid_speed->Iout < 1);
    }
    if (frame == 5)
    {
        assert(s_mode == CHASSIS_MODE_STOP && !s_dock_active);
        assert(step(w, 0, true) == 0 && w->dock_ff == 0);
        test_att.valid = 1;
    }
    if (frame == 6)
    {
        assert(!s_dock_yaw_blocked && s_wheel[0].ref_rpm > 0);
        test_att.yaw = 0.16f;
    }
    if (frame == 7 || frame == 8)
    {
        assert(s_dock_yaw_blocked && s_dock_centered);
        for (int i = 0; i < 4; ++i) assert(s_wheel[i].ref_rpm == 0);
        test_att.yaw = 0;
    }
    if (frame == 9) assert(!s_dock_yaw_blocked && s_dock_centered);
    if (frame == 10)
    {
        assert(!s_dock_yaw_blocked && s_wheel[0].ref_rpm > 0);
        longjmp(done, 1);
    }

    bd_cmd_t cmd = {.aux_layer = modes[frame], .vx_mmps = (frame == 8 ? 0 : 7)};
    bd_cmd_t rx = {0};
    uint8_t data[BD_LEN_MAX];
    assert(bd_proto_pack(BD_ID_CMD, &cmd, data) == BD_LEN_CMD);
    assert(bd_proto_unpack(BD_ID_CMD, data, BD_LEN_CMD, &rx));
    *out = (cmd_chassis_t){.mode = CMD_MODE_RC, .online = (frame != 4),
                           .aux_layer = rx.aux_layer, .vx = rx.vx_mmps};
    ++frame;
}

int main(void)
{
    check_dock_heading();
    if (setjmp(done) == 0) StartChassisTask(NULL);
    puts("PASS: docking heading, torque feedforward, single wheel lead, integral limit, reversal, braking, resets, power and legacy modes");
    return 0;
}
