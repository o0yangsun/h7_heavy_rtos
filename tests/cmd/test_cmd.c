/* Native simulation for CmdTask switch mapping and requests. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "task.h"

#include "../../Common/Task/Cmd/cmd_task.c"

static uint32_t tick;

uint32_t HAL_GetTick(void) { return tick; }
void log_printf(const char *fmt, ...) { (void)fmt; }

volatile rc_dbus_obj_t dbus_data_fdb;
volatile uint32_t dbus_heartbeat;

static void apply_all(uint8_t online)
{
    cmd_aux_apply(online);
    cmd_friction_apply(online);
    cmd_gimbal_apply(online);
    cmd_pitch_apply(online);
    cmd_auto_aim_apply(online);
}

static void set_switches(uint8_t sw1, uint8_t sw2)
{
    s_rc.sw1 = sw1;
    s_rc.sw2 = sw2;
}

static void test_switch_matrix(void)
{
    static const uint8_t sw[3] = {RC_UP, RC_MI, RC_DN};
    uint8_t i;
    uint8_t j;
    uint8_t online;

    for (i = 0U; i < 3U; i++)
    {
        for (j = 0U; j < 3U; j++)
        {
            for (online = 0U; online <= 1U; online++)
            {
                uint8_t sw1 = sw[i];
                uint8_t sw2 = sw[j];
                uint8_t exp_auto;
                uint8_t exp_fric;
                uint8_t exp_aux;
                uint8_t exp_gimbal;
                uint8_t exp_pitch;
                cmd_mode_e exp_mode;

                tick = 100000U;
                set_switches(sw1, sw2);
                s_mode = CMD_MODE_RELAX;
                s_aux_layer = 0U;
                apply_all(online);

                exp_auto   = (online != 0U && sw1 == RC_DN && sw2 != RC_UP) ? 1U : 0U;
                exp_fric   = (online != 0U && sw2 != RC_UP &&
                              (sw1 == RC_UP || (sw1 == RC_DN && sw2 == RC_DN))) ? 1U : 0U;
                exp_aux    = (online != 0U && sw2 == RC_DN && sw1 != RC_DN) ? 1U : 0U;
                exp_gimbal = (online != 0U && sw1 != RC_MI) ? 1U : 0U;
                exp_pitch  = (online != 0U && sw2 != RC_UP) ? 1U : 0U;
                exp_mode   = ((online != 0U) && (sw2 != RC_UP)) ? CMD_MODE_RC : CMD_MODE_RELAX;

                assert(cmd_get_auto_aim_request() == exp_auto);
                assert(cmd_get_friction_request() == exp_fric);
                assert(cmd_get_aux_layer() == exp_aux);
                assert(cmd_get_gimbal_request() == exp_gimbal);
                assert(cmd_get_pitch_request() == exp_pitch);
                assert(cmd_mode_from_sw(online) == exp_mode);

                /* sw1 下档不再触发小陀螺 */
                if (sw1 == RC_DN)
                {
                    assert(cmd_mode_from_sw(online) != CMD_MODE_SPIN);
                }
            }
        }
    }
}

static void test_chassis_normal_in_auto_aim(void)
{
    s_vx = s_vy = s_vw = 0.0f;
    set_switches(RC_DN, RC_MI);
    s_rc.ch1 = 660;
    s_rc.ch2 = 0;
    s_rc.ch3 = 660;
    s_rc.ch4 = 0;
    s_rc.wheel = 0;
    apply_all(1U);

    s_mode = cmd_mode_from_sw(1U);
    assert(s_mode == CMD_MODE_RC);
    assert(cmd_get_auto_aim_request() == 1U);
    assert(cmd_get_aux_layer() == 0U);

    cmd_rc_apply();
    assert(g_cmd_chassis.mode == CMD_MODE_RC);
    assert(g_cmd_chassis.online == 1U);
    assert(fabsf(g_cmd_chassis.vx - (-CMD_MAX_VX * CMD_RC_RATIO_X)) < 0.1f);
    assert(fabsf(g_cmd_chassis.vw - (CMD_MAX_VR * CMD_RC_RATIO_R)) < 0.01f);

    /* sw1 下档 + sw2 下档：自瞄、摩擦轮确认、对接层退出 */
    set_switches(RC_DN, RC_DN);
    s_rc.ch3 = 0;
    apply_all(1U);
    assert(cmd_get_auto_aim_request() == 1U);
    assert(cmd_get_friction_request() == 1U);
    assert(cmd_get_aux_layer() == 0U);

    /* sw1 下档 + sw2 中档：自瞄期间摩擦轮关闭 */
    set_switches(RC_DN, RC_MI);
    apply_all(1U);
    assert(cmd_get_auto_aim_request() == 1U);
    assert(cmd_get_friction_request() == 0U);

    /* sw1 下档 + sw2 上档：整车失能 */
    set_switches(RC_DN, RC_UP);
    apply_all(1U);
    assert(cmd_get_auto_aim_request() == 0U);
    assert(cmd_get_friction_request() == 0U);
    assert(cmd_mode_from_sw(1U) == CMD_MODE_RELAX);
}

static void test_aux_yaw_manual(void)
{
    set_switches(RC_MI, RC_DN);
    s_rc.ch3 = 660;
    apply_all(1U);
    assert(cmd_get_aux_layer() == 1U);
    assert(fabsf(cmd_get_yaw_manual_dps() - CMD_AUX_YAW_MAX_DPS) < 0.01f);

    set_switches(RC_DN, RC_DN);
    apply_all(1U);
    assert(cmd_get_aux_layer() == 0U);
    assert(cmd_get_yaw_manual_dps() == 0.0f);
}

static void test_rc_online_timeout(void)
{
    tick = 1000U;
    s_rc_tick = 1000U;
    s_rc_online = 1U;
    assert(cmd_rc_online() == 1U);

    tick = 1000U + CMD_RC_TIMEOUT_MS - 1U;
    assert(cmd_rc_online() == 1U);

    tick = 1000U + CMD_RC_TIMEOUT_MS;
    assert(cmd_rc_online() == 0U);
}

int main(void)
{
    memset(&s_rc, 0, sizeof(s_rc));
    memset((void *)&g_cmd_chassis, 0, sizeof(g_cmd_chassis));
    memset((void *)&g_cmd_diag, 0, sizeof(g_cmd_diag));

    test_switch_matrix();
    test_chassis_normal_in_auto_aim();
    test_aux_yaw_manual();
    test_rc_online_timeout();

    printf("PASS: CmdTask switch mapping, auto-aim/friction/aux requests and RC timeout\n");
    return 0;
}
