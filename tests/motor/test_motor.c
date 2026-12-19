/* Native simulation. No HAL, CAN transport or motor output. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "board_link.h"
#include "board_role.h"
#include "motor_guard.h"
#include "trigger_drive.h"

static uint32_t tick;
static dj_motor_object_t motor;
static bd_cmd_t cmd;
static uint8_t alive;
static uint8_t fail_register;
uint32_t HAL_GetTick(void) { return tick; }
void log_printf(const char *fmt, ...) { (void)fmt; }
uint8_t bd_can_send(uint32_t id, const uint8_t *data, uint8_t len)
{
    (void)id; (void)data; (void)len;
    assert(0 && "unexpected transmission");
    return 0U;
}
dj_motor_object_t *dj_motor_register(const dj_motor_config_t *cfg)
{
    if (fail_register)
    {
        return NULL;
    }
    motor = (dj_motor_object_t){
        .type = cfg->type, .load = cfg->load, .control = cfg->control,
        .guard_prepare = cfg->guard_prepare,
        .ctx = cfg->ctx, .overspeed_rpm = cfg->overspeed_rpm, .stopped = true
    };
    return &motor;
}
void dj_motor_enable(dj_motor_object_t *m) { m->stopped = false; }

static void receive(uint32_t id, const void *msg, uint8_t counter)
{
    uint8_t data[BD_LEN_MAX] = {0};
    uint8_t n = bd_proto_pack(id, msg, data);
    assert(n > 0);
    data[BD_ALIVE_OFFSET(n)] = counter;
    bd_link_rx_isr(id, data, n);
}

static int16_t run_callback(void)
{
    dj_guard_step(&motor, &motor.measure, 1, tick);
    return motor.guard.final_cmd;
}

static int16_t cycle(void)
{
    bd_hello_t hello = {.version = BD_PROTO_VERSION, .role = BD_ROLE_CODE_GIMBAL};
    receive(BD_ID_HELLO, &hello, ++alive);
    receive(BD_ID_CMD, &cmd, alive);
    motor.measure.last_update_ms = tick;
    return run_callback();
}

static void setup(void)
{
    fail_register = 0U;
    bd_link_init();
    trigger_drive_init();
    assert(motor.load == DJ_LOAD_TRIGGER && !motor.stopped);
    tick = 1000;
    alive = 255;
    cmd = (bd_cmd_t){.flags = BD_CMD_F_TRIGGER_EN, .chassis_mode = BD_CHASSIS_NORMAL};
    motor.measure.online = true;
    motor.measure.temperature_valid = true;
    motor.measure.temperature = 35;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    ++tick;
    assert(cycle() == 0 && trigger_drive_get_ready());
}

static void test_limits(void)
{
    const int limits[] = {16384, 10000, 25000};
    for (int i = 0; i < 3; ++i)
    {
        dj_motor_object_t obj = {.type = (dj_motor_type_e)i};
        dj_motor_measure_t m = {.online = true};
        uint8_t data[8] = {0};
        data[6] = 35;
        dj_guard_decode(obj.type, &m, data);
        dj_guard_begin(&obj, &m, 0);
        assert(dj_guard_finish(&obj, &m, INT16_MIN, 0) == -limits[i]);
        assert(dj_guard_finish(&obj, &m, INT16_MAX, 0) == limits[i]);
        obj.stopped = true;
        assert(dj_guard_finish(&obj, &m, 100, 0) == 0);
        obj.stopped = false;
        data[6] = 80;
        dj_guard_decode(obj.type, &m, data);
        assert(m.temperature_valid == (obj.type != DJ_MOTOR_M2006));
        assert((dj_guard_finish(&obj, &m, INT16_MAX, 0) < limits[i]) == m.temperature_valid);
        data[6] = 255;
        data[7] = 3;
        dj_guard_decode(obj.type, &m, data);
        assert(m.esc_error == (obj.type == DJ_MOTOR_GM6020 ? 0 : 3));
        data[6] = 35;
        data[7] = 0;
        dj_guard_decode(obj.type, &m, data);
        dj_guard_begin(&obj, &m, 0);
        assert(!!(obj.guard.latched & DJ_FAULT_TEMP) == m.temperature_valid);
        assert(!!(obj.guard.latched & DJ_FAULT_ESC) == (obj.type != DJ_MOTOR_GM6020));
        assert(dj_guard_finish(&obj, &m, 100, 0) == 0);
    }
}

static void test_loads(void)
{
    const uint32_t duration[] = {0, DRIVE_STALL_MS, DRIVE_STALL_MS, DRIVE_STALL_MS,
                                 ROD_STALL_MS, FRIC_STALL_MS, TRIGGER_STALL_MS};
    for (int i = DJ_LOAD_WHEEL; i <= DJ_LOAD_TRIGGER; ++i)
    {
        dj_motor_object_t obj = {.load = (dj_load_e)i, .guard.final_cmd = -9000};
        dj_motor_measure_t m = {.online = true, .real_current = -13000};

        if (i == DJ_LOAD_TRIGGER)
        {
            obj.guard.state.context = DJ_GUARD_CTX_MOTION;
        }
        if (i == DJ_LOAD_YAW)
        {
            obj.guard.request_cmd = -9000;
        }
        for (uint32_t dt = 0; dt <= duration[i]; ++dt)
        {
            m.last_update_ms = UINT32_MAX - 100U + dt;
            dj_guard_begin(&obj, &m, m.last_update_ms);
            if (i == DJ_LOAD_YAW)
            {
                assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT) == (dt == duration[i]));
                assert(obj.guard.latched == 0U);
            }
            else
            {
                assert(!!(obj.guard.latched & DJ_FAULT_STALL) == (dt == duration[i]));
            }
        }
    }

    /* yaw 指令回落需同时具备新鲜反馈和有效请求证据 */
    {
        dj_motor_object_t obj = {.load = DJ_LOAD_YAW};
        dj_motor_measure_t m = {.online = true};
        obj.guard.request_cmd = -9000;
        for (uint32_t dt = 0; dt <= DRIVE_STALL_MS; ++dt)
        {
            m.last_update_ms = dt;
            dj_guard_begin(&obj, &m, dt);
        }
        assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));

        /* 无效请求的 0 不得解除饱和 */
        obj.guard.request_cmd = 0;
        obj.guard.request_valid = false;
        m.last_update_ms = DRIVE_STALL_MS + 1U;
        dj_guard_begin(&obj, &m, DRIVE_STALL_MS + 1U);
        assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));

        /* 过期高速反馈不得解除饱和 */
        obj.guard.request_cmd = -9000;
        obj.guard.request_valid = true;
        m.speed_rpm_f = 1000.0f;
        m.last_update_ms = 0U;
        uint32_t now = DRIVE_STALL_MS + DJ_MOTOR_OFFLINE_MS + 2U;
        dj_guard_begin(&obj, &m, now);
        assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));

        /* 新鲜反馈且有效请求回落后才解除 */
        m.speed_rpm_f = 0.0f;
        m.last_update_ms = now;
        obj.guard.request_cmd = -6000;
        obj.guard.request_valid = true;
        dj_guard_begin(&obj, &m, now);
        assert(!(obj.guard.active & DJ_FAULT_CMD_SAT));
    }

    /* 未获得上下文或已撤权时，拨盘不计入低速受力判据 */
    {
        dj_motor_object_t obj = {.load = DJ_LOAD_TRIGGER, .guard.final_cmd = -9000};
        dj_motor_measure_t m = {.online = true, .real_current = -9000};
        obj.guard.state.context = DJ_GUARD_CTX_INHIBITED;
        for (uint32_t dt = 0; dt <= TRIGGER_STALL_MS; ++dt)
        {
            m.last_update_ms = dt;
            dj_guard_begin(&obj, &m, dt);
        }
        assert(obj.guard.latched == 0U);
    }
}

static void test_interlocks(void)
{
    setup();
    cmd.trigger_mode = BD_TRIGGER_SINGLE;
    ++cmd.shot_seq;
    assert(cycle() != 0 && !trigger_drive_get_ready());
    tick += BD_TIMEOUT_FAST_MS;
    receive(BD_ID_CMD, &cmd, alive);
    assert(run_callback() == 0 && (trigger_drive_get_fault() & BD_TRIG_F_LINK));
    assert(motor.guard.first.reason == DJ_FAULT_LINK && motor.guard.first.previous_cmd != 0);
    assert(cycle() == 0 && !trigger_drive_get_ready());
    cmd.trigger_mode = BD_TRIGGER_STOP;
    cmd.shot_seq += 4;
    assert(cycle() == 0 && cycle() == 0);
    motor.measure.total_angle += 100.0f;
    cmd.flags |= BD_CMD_F_ESTOP;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    cmd.flags = BD_CMD_F_TRIGGER_EN;
    cmd.trigger_mode = BD_TRIGGER_REVERSE;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    cmd.trigger_mode = BD_TRIGGER_STOP;
    assert(cycle() == 0 && cycle() == 0);
    cmd.aux_layer = 1;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    cmd.aux_layer = 0;
    cmd.flags = 0;
    motor.measure.total_angle += 100.0f;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    cmd.flags = BD_CMD_F_TRIGGER_EN;
    assert(cycle() == 0 && cycle() == 0);
    cmd.flags |= BD_CMD_F_RELAX;
    receive(BD_ID_CMD, &cmd, alive);
    assert(run_callback() == 0 && (trigger_drive_get_fault() & BD_TRIG_F_LINK));
    assert(cycle() == 0 && !trigger_drive_get_ready());
    tick += BD_TIMEOUT_SLOW_MS;
    assert(!bd_link_peer_ok());
}

static int16_t yaw_request_cmd = -9000;

static int16_t yaw_test_ctrl(const dj_motor_measure_t *m, void *ctx)
{
    (void)ctx;
    return m->online ? yaw_request_cmd : 0;
}

static void test_yaw_recovery(void)
{
    dj_motor_object_t obj = {.load = DJ_LOAD_YAW, .control = yaw_test_ctrl};
    dj_motor_measure_t m = {.online = true};
    uint32_t now = 0U;

    yaw_request_cmd = -9000;
    for (; now <= DRIVE_STALL_MS + 1U; ++now)
    {
        m.last_update_ms = now;
        dj_guard_step(&obj, &m, 1, now);
    }
    assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));

    /* 离线期间回调被强制 offline 返回 0，不得清 CMD_SAT */
    m.online = false;
    for (uint32_t i = 0U; i < 3U; ++i, ++now)
    {
        dj_guard_step(&obj, &m, 1, now);
        assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));
    }

    /* 反馈恢复但仍有其他故障导致强制离线，返回 0 也不得解除 */
    m.online = true;
    m.last_update_ms = now;
    m.esc_error = 2;
    for (uint32_t i = 0U; i < 3U; ++i, ++now)
    {
        dj_guard_step(&obj, &m, 1, now);
        assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));
    }

    /* 过期高速反馈不得解除 */
    obj = (dj_motor_object_t){.load = DJ_LOAD_YAW, .control = yaw_test_ctrl};
    m = (dj_motor_measure_t){.online = true};
    now = 0U;
    yaw_request_cmd = -9000;
    for (; now <= DRIVE_STALL_MS + 1U; ++now)
    {
        m.last_update_ms = now;
        dj_guard_step(&obj, &m, 1, now);
    }
    assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));
    m.speed_rpm_f = 1000.0f;
    m.last_update_ms = now - DJ_MOTOR_OFFLINE_MS - 1U;
    ++now;
    dj_guard_step(&obj, &m, 1, now);
    assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));

    /* 新鲜反馈与有效请求回落后解除 */
    obj = (dj_motor_object_t){.load = DJ_LOAD_YAW, .control = yaw_test_ctrl};
    m = (dj_motor_measure_t){.online = true};
    now = 0U;
    yaw_request_cmd = -9000;
    for (; now <= DRIVE_STALL_MS + 1U; ++now)
    {
        m.last_update_ms = now;
        dj_guard_step(&obj, &m, 1, now);
    }
    assert(!!(obj.guard.active & DJ_FAULT_CMD_SAT));
    yaw_request_cmd = -6000;
    m.last_update_ms = now;
    ++now;
    dj_guard_step(&obj, &m, 1, now);
    m.last_update_ms = now;
    ++now;
    dj_guard_step(&obj, &m, 1, now);
    assert(!(obj.guard.active & DJ_FAULT_CMD_SAT));
}

static void test_latches(void)
{
    /* 静止保位持续受力：独立原因位，不记作动作堵转 */
    setup();
    motor.measure.real_current = 900;
    motor.measure.total_angle = -100;
    for (unsigned i = 0; i <= TRIGGER_STALL_MS; i++, tick++)
    {
        cycle();
        assert(!!(trigger_drive_get_fault() & BD_TRIG_F_HOLD) == (i == TRIGGER_STALL_MS));
    }
    assert(trigger_drive_get_fault() == BD_TRIG_F_HOLD);
    assert(!(motor.guard.latched & DJ_FAULT_HOLD));
    dj_fault_record_t first = motor.guard.first;
    assert(first.current_raw == 900 && first.reason == DJ_FAULT_HOLD);
    assert(first.context == DJ_GUARD_CTX_HOLD && first.synced == 1U && first.authorized == 1U);
    assert(first.mode == BD_TRIGGER_STOP && first.pending == 0U);
    assert(first.error_deg != 0 && first.final_cmd == 0 && !trigger_drive_get_ready());
    motor.measure.real_current = 0;
    tick += 3000;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    assert(trigger_drive_get_fault() == BD_TRIG_F_HOLD);

    /* 仅切换模式不清除 HOLD */
    cmd.trigger_mode = BD_TRIGGER_SINGLE;
    assert(cycle() == 0 && motor.guard.hold_active);
    assert(trigger_drive_get_fault() == BD_TRIG_F_HOLD);
    assert(!trigger_drive_get_ready());

    /* 位置漂移且持续受力也不清除 HOLD，不进入动作堵转 */
    motor.measure.total_angle = 500.0f;
    motor.measure.real_current = 900;
    for (unsigned i = 0; i <= TRIGGER_STALL_MS; i++, tick++)
    {
        assert(cycle() == 0);
        assert(trigger_drive_get_fault() == BD_TRIG_F_HOLD);
        assert(motor.guard.hold_active && !motor.guard.timing);
        assert(!(motor.guard.latched & DJ_FAULT_STALL));
    }
    assert(!trigger_drive_get_ready());

    /* 明确撤权后才清除 HOLD 并清空同步与待执行 */
    cmd.flags = 0U;
    assert(cycle() == 0 && !motor.guard.hold_active);
    assert(trigger_drive_get_fault() == 0U);
    assert(!motor.guard.state.synced && !trigger_drive_get_ready());

    /* 重新授权但未先用 STOP 同步，新单发拒绝执行 */
    cmd.flags = BD_CMD_F_TRIGGER_EN;
    cmd.trigger_mode = BD_TRIGGER_SINGLE;
    ++cmd.shot_seq;
    assert(cycle() == 0 && !trigger_drive_get_ready());

    /* 带授权 STOP 重新同步后可恢复单发 */
    cmd.trigger_mode = BD_TRIGGER_STOP;
    assert(cycle() == 0 && cycle() == 0 && trigger_drive_get_ready());
    cmd.trigger_mode = BD_TRIGGER_SINGLE;
    ++cmd.shot_seq;
    assert(cycle() != 0 && !(trigger_drive_get_fault() & BD_TRIG_F_HOLD));

    motor.measure.temperature = 85;
    assert(cycle() == 0 && motor.guard.first.reason == first.reason);

    /* 动作阶段受阻：记动作堵转 */
    setup();
    cmd.trigger_mode = BD_TRIGGER_SINGLE;
    ++cmd.shot_seq;
    motor.measure.real_current = 900;
    assert(cycle() != 0 && !trigger_drive_get_ready());
    for (unsigned i = 0; i <= TRIGGER_STALL_MS; i++, tick++)
    {
        cycle();
        assert(!!(trigger_drive_get_fault() & BD_TRIG_F_TRIGGER_STALL) == (i == TRIGGER_STALL_MS));
    }
    assert(trigger_drive_get_fault() == BD_TRIG_F_TRIGGER_STALL);
    assert(motor.guard.first.reason == DJ_FAULT_STALL);
    assert(motor.guard.first.context == DJ_GUARD_CTX_MOTION);
    assert(motor.guard.first.mode == BD_TRIGGER_SINGLE);
    assert(!(motor.guard.latched & DJ_FAULT_HOLD));

    /* AUTO 不支持，接收侧拒动且不误置位置故障 */
    setup();
    cmd.trigger_mode = BD_TRIGGER_AUTO;
    ++cmd.shot_seq;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    assert(trigger_drive_get_fault() == BD_TRIG_F_COMMAND);
    assert(motor.guard.first.reason == DJ_FAULT_COMMAND);
    assert(!(motor.guard.latched & DJ_FAULT_POSITION));
    cmd.trigger_mode = BD_TRIGGER_STOP;
    assert(cycle() == 0 && !trigger_drive_get_ready());
    assert(cycle() == 0 && trigger_drive_get_ready());

    setup();
    motor.measure.temperature = 85;
    assert(cycle() == 0 && trigger_drive_get_fault() == BD_TRIG_F_OVERHEAT);
    motor.measure.temperature = 35;
    assert(cycle() == 0 && trigger_drive_get_fault() == BD_TRIG_F_OVERHEAT);

    setup();
    tick += DJ_MOTOR_OFFLINE_MS + 1;
    receive(BD_ID_CMD, &cmd, ++alive);
    assert(run_callback() == 0 && trigger_drive_get_fault() == BD_TRIG_F_OFFLINE);
    assert(!trigger_drive_get_ready() && !motor.guard.latched);
    cmd.trigger_mode = BD_TRIGGER_SINGLE;
    ++cmd.shot_seq;
    assert(cycle() == 0 && !trigger_drive_get_ready());

    setup();
    motor.measure.total_angle = TRIGGER_TARGET_LIMIT_DEG + 1;
    assert(cycle() == 0 && motor.guard.first.reason == DJ_FAULT_POSITION);
    assert(!trigger_drive_get_ready() && trigger_drive_get_fault() == BD_TRIG_F_DRIVE);

    setup();
    motor.measure.esc_error = 2;
    assert(cycle() == 0 && motor.guard.first.esc_error == 2);
    motor.measure.esc_error = 0;
    assert(cycle() == 0 && trigger_drive_get_fault() == BD_TRIG_F_DRIVE);

    /* 电机注册失败归入驱动故障，与未收首帧的离线区分 */
    bd_link_init();
    fail_register = 1U;
    trigger_drive_init();
    assert(trigger_drive_get_fault() == BD_TRIG_F_DRIVE);
    assert(trigger_drive_get_ready() == 0U);
    fail_register = 0U;
}

static void test_hold_deadline_stop(void)
{
    setup();
    motor.measure.real_current = 900;
    for (unsigned i = 0U; i < TRIGGER_STALL_MS; ++i, ++tick)
    {
        cycle();
        assert(trigger_drive_get_fault() == 0U);
    }
    cmd.flags = BD_CMD_F_TRIGGER_EN | BD_CMD_F_ESTOP;
    assert(cycle() == 0);
    assert(!motor.guard.hold_active && !motor.guard.timing);
    assert(!motor.guard.state.synced && motor.guard.state.pending == 0U);
    assert(!(motor.guard.latched & (DJ_FAULT_STALL | DJ_FAULT_HOLD)));
    assert(trigger_drive_get_fault() == 0U && !trigger_drive_get_ready());
}

static int16_t group_request(const dj_motor_measure_t *m, void *ctx)
{
    (void)m;
    if (ctx) ((dj_motor_object_t *)ctx)->guard.latched |= DJ_FAULT_STALL;
    return 500; /* Invalid feedback must override even a non-cooperative callback. */
}

static void test_groups(void)
{
    dj_motor_object_t group[3] = {0};
    dj_motor_measure_t samples[3] = {0};
    for (int n = 2; n <= 3; ++n)
    {
        for (int i = 0; i < n; ++i)
        {
            group[i] = (dj_motor_object_t){.load = n == 2 ? DJ_LOAD_ROD : DJ_LOAD_FRICTION,
                                           .control = group_request};
            samples[i].online = true;
        }
        dj_guard_step(group, samples, n, 0);
        assert(group[0].guard.final_cmd == 500);
        samples[n-1].online = false;
        dj_guard_step(group, samples, n, 0);
        assert(group[0].guard.active == DJ_FAULT_GROUP && group[0].guard.final_cmd == 0);
        assert(group[n-1].guard.first.reason == DJ_FAULT_OFFLINE);
        samples[n-1].online = true;
        group[n-1].ctx = &group[n-1];
        dj_guard_step(group, samples, n, 0);
        for (int i = 0; i < n; ++i) assert(group[i].guard.final_cmd == 0);
    }
}

int main(void)
{
    test_limits();
    test_loads();
    test_yaw_recovery();
    test_groups();
    test_interlocks();
    test_latches();
    test_hold_deadline_stop();
    puts("PASS: motor limits, six loads, hold/motion faults, yaw recovery evidence, command reject, group shutdown, link interlocks, emergency stop and snapshots");
    return 0;
}
