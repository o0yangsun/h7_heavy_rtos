/* Native simulation for ShootTask friction-wheel state. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../../Common/Task/Shoot/shoot_task.c"

static uint32_t tick;
static dj_motor_object_t motors[FRIC_NUM];
static uint8_t motor_count;

uint32_t HAL_GetTick(void) { return tick; }
void log_printf(const char *fmt, ...) { (void)fmt; }

dj_motor_object_t *dj_motor_register(const dj_motor_config_t *cfg)
{
    assert(motor_count < FRIC_NUM);
    dj_motor_object_t *m = &motors[motor_count++];

    *m = (dj_motor_object_t){
        .type = cfg->type, .load = cfg->load, .control = cfg->control,
        .ctx = cfg->ctx, .overspeed_rpm = cfg->overspeed_rpm, .stopped = true
    };
    return m;
}

void dj_motor_enable(dj_motor_object_t *m) { m->stopped = false; }
void dj_motor_relax(dj_motor_object_t *m) { m->stopped = true; }

uint8_t cmd_get_friction_request(void) { return 1U; }
int16_t cmd_get_ch4(void) { return 0; }
uint8_t cmd_get_aux_layer(void) { return 0U; }

static void set_wheel_rpm(uint8_t i, float out_rpm)
{
    motors[i].measure.online = true;
    motors[i].measure.last_update_ms = tick;
    motors[i].measure.speed_rpm_f = out_rpm * FRIC_GEAR_RATIO / s_fric[i].dir;
}

static void setup_shoot(void)
{
    tick = 10000U;
    motor_count = 0U;
    memset(motors, 0, sizeof(motors));
    memset((void *)&g_shoot_diag, 0, sizeof(g_shoot_diag));

    fric_init();
    assert(motor_count == FRIC_NUM);

    shoot_set_friction_rpm(300.0f);
    shoot_set_friction_enable(1U);
    fric_set_ref(s_ref_out_rpm);

    s_fric_started = 1U;
    s_fric_start_ms = tick - FRIC_SPINUP_MS - 1U;
    s_state_ms = tick;
    for (uint8_t i = 0U; i < FRIC_NUM; ++i)
    {
        motors[i].measure.temperature = 35;
        motors[i].measure.temperature_valid = true;
        set_wheel_rpm(i, 300.0f);
    }
    assert(shoot_get_friction_state() == SHOOT_FRIC_READY);
}

static void test_coherent_sample(void)
{
    setup_shoot();

    /* 回调缓存旧转速，随后新反馈为零但尚未再次调用回调。 */
    for (uint8_t i = 0U; i < FRIC_NUM; ++i)
    {
        (void)fric_ctrl_cb(&motors[i].measure, &s_fric[i]);
        assert(fabsf(s_fric[i].act_out_rpm - 300.0f) < 0.1f);
    }
    float cached = s_fric[0].act_out_rpm;
    motors[0].measure.speed_rpm_f = 0.0f;
    motors[0].measure.last_update_ms = tick;
    assert(s_fric[0].act_out_rpm == cached);
    assert(shoot_get_friction_state() == SHOOT_FRIC_STARTING);

    /* 同一份新样本恢复转速后才重新就绪。 */
    set_wheel_rpm(0U, 300.0f);
    assert(shoot_get_friction_state() == SHOOT_FRIC_READY);
}

static void test_state_timeout(void)
{
    setup_shoot();

    /* 电机反馈保持新鲜，但 ShootTask 状态超过 1s 未刷新。 */
    s_state_ms = tick;
    tick += 1000U;
    for (uint8_t i = 0U; i < FRIC_NUM; ++i)
    {
        motors[i].measure.last_update_ms = tick;
    }
    assert(shoot_get_friction_state() == SHOOT_FRIC_UNKNOWN);

    /* 状态刷新恢复但电机反馈停止，同样按未知处理。 */
    s_state_ms = tick;
    assert(shoot_get_friction_state() == SHOOT_FRIC_READY);
    motors[0].measure.online = false;
    assert(shoot_get_friction_state() == SHOOT_FRIC_UNKNOWN);

    shoot_set_friction_enable(0U);
    assert(shoot_get_friction_state() == SHOOT_FRIC_OFF);
}

int main(void)
{
    test_coherent_sample();
    test_state_timeout();
    puts("PASS: friction wheel coherent sample and ShootTask state freshness");
    return 0;
}
