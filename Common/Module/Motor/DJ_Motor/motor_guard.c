#include "motor_guard.h"
#include <math.h>
#include <stdlib.h>

/* 协议满量程只用于最终钳位，不代表允许连续堵转。 */
static int32_t command_limit(dj_motor_type_e type)
{
    switch (type)
    {
        case DJ_MOTOR_M3508:  return 16384;
        case DJ_MOTOR_M2006:  return 10000;
        case DJ_MOTOR_GM6020: return 25000; /* 电压模式 */
        default:              return 0;
    }
}

void dj_guard_decode(dj_motor_type_e type, dj_motor_measure_t *m, const uint8_t data[8])
{
    m->temperature_valid = type != DJ_MOTOR_M2006;
    m->temperature = m->temperature_valid ? data[6] : 0U;
    m->esc_error = type == DJ_MOTOR_GM6020 ? 0U : data[7];
    if (m->first_esc_error == 0U)
        m->first_esc_error = m->esc_error;
    if (m->temperature_valid && m->temperature >= SHOOT_TEMP_CUTOFF_C)
        m->overheat_seen = true;
}

/* 只在连续有效反馈下计时。使用原始反馈，不把输出指令当实测电流。
 * 拨盘按控制阶段区分动作受阻与保位受力；GM6020 电压模式单独记录指令饱和。 */
enum {
    GUARD_STALL_NONE = 0U,
    GUARD_STALL_LOAD,
    GUARD_STALL_HOLD,
    GUARD_STALL_YAW_SAT
};

static uint32_t stall_period(const dj_motor_object_t *motor, const dj_motor_measure_t *m,
                             uint8_t *kind)
{
    int current = abs((int)m->real_current);
    float rpm = fabsf(m->speed_rpm_f);
    bool slow_load = current > TRIGGER_STALL_CURRENT && rpm < TRIGGER_STALL_RPM;

    *kind = GUARD_STALL_NONE;
    switch (motor->load)
    {
        case DJ_LOAD_TRIGGER:
            if (motor->guard.hold_active)
                return 0U;
            if (!slow_load)
                return 0U;
            if (motor->guard.state.context == DJ_GUARD_CTX_HOLD)
            {
                *kind = GUARD_STALL_HOLD;
                return TRIGGER_STALL_MS;
            }
            if (motor->guard.state.context == DJ_GUARD_CTX_MOTION)
            {
                *kind = GUARD_STALL_LOAD;
                return TRIGGER_STALL_MS;
            }
            return 0U;
        case DJ_LOAD_ROD:
            if (current > ROD_STALL_CURRENT && rpm < ROD_STALL_RPM)
            {
                *kind = GUARD_STALL_LOAD;
                return ROD_STALL_MS;
            }
            return 0U;
        case DJ_LOAD_FRICTION:
            if (current > FRIC_STALL_CURRENT && rpm < FRIC_STALL_RPM)
            {
                *kind = GUARD_STALL_LOAD;
                return FRIC_STALL_MS;
            }
            return 0U;
        case DJ_LOAD_WHEEL:
            if (current > WHEEL_STALL_RAW && rpm < WHEEL_STALL_RPM)
            {
                *kind = GUARD_STALL_LOAD;
                return DRIVE_STALL_MS;
            }
            return 0U;
        case DJ_LOAD_PITCH:
            if (current > PITCH_STALL_RAW && rpm < PITCH_STALL_RPM)
            {
                *kind = GUARD_STALL_LOAD;
                return DRIVE_STALL_MS;
            }
            return 0U;
        case DJ_LOAD_YAW:
            if (abs((int)motor->guard.request_cmd) >= GIM_YAW_HOLD_MAX_OUT &&
                rpm < YAW_STALL_RPM)
            {
                *kind = GUARD_STALL_YAW_SAT;
                return DRIVE_STALL_MS;
            }
            return 0U;
        default:
            return 0U;
    }
}

void dj_guard_begin(dj_motor_object_t *motor, const dj_motor_measure_t *m, uint32_t now)
{
    dj_guard_t *g = &motor->guard;
    bool fresh = m->online && (uint32_t)(now - m->last_update_ms) <= DJ_MOTOR_OFFLINE_MS;
    uint8_t kind = GUARD_STALL_NONE;
    uint32_t duration;

    if ((motor->load == DJ_LOAD_YAW) && g->sat_active &&
        !motor->stopped && fresh && g->request_valid &&
        ((abs((int)g->request_cmd) < YAW_SAT_RECOVER_OUT) ||
         (fabsf(m->speed_rpm_f) >= YAW_STALL_RPM)))
    {
        g->sat_active = false;
        g->timing = false;
        g->stall_kind = GUARD_STALL_NONE;
    }
    g->request_valid = false;

    duration = fresh ? stall_period(motor, m, &kind) : 0U;
    g->snapshot = g->state;
    g->active = 0U;
    if (fresh)
        g->had_feedback = true;
    else
        g->active |= DJ_FAULT_OFFLINE;
    /* GENERAL 负载（yaw/pitch/trigger）不参与电调错误与过温锁存，
     * 避免启动瞬态帧把电机永久断流。 */
    if (motor->load != DJ_LOAD_GENERAL)
    {
        if (m->first_esc_error || m->esc_error)
            g->latched |= DJ_FAULT_ESC;
        if (m->overheat_seen || (m->temperature_valid && m->temperature >= SHOOT_TEMP_CUTOFF_C))
            g->latched |= DJ_FAULT_TEMP;
    }

    if (duration == 0U)
    {
        g->timing = false;
        g->stall_kind = GUARD_STALL_NONE;
    }
    else if (!g->timing || g->stall_kind != kind)
    {
        g->stall_since = now;
        g->stall_kind = kind;
        g->timing = true;
    }
    else if ((uint32_t)(now - g->stall_since) >= duration)
    {
        if (kind == GUARD_STALL_HOLD)
            g->hold_active = true;
        else if (kind == GUARD_STALL_YAW_SAT)
            g->sat_active = true;
        else
            g->latched |= DJ_FAULT_STALL;
    }

    if (g->hold_active)
        g->active |= DJ_FAULT_HOLD;
    if (g->sat_active)
        g->active |= DJ_FAULT_CMD_SAT;

    if (fresh && motor->overspeed_rpm > 0.0f &&
        fabsf((float)m->speed_rpm) > motor->overspeed_rpm)
    {
        g->active |= DJ_FAULT_SPEED;
        if (motor->overspeed_cnt < DJ_OVERSPEED_TRIP)
            motor->overspeed_cnt++;
        if (motor->overspeed_cnt >= DJ_OVERSPEED_TRIP)
            motor->overspeed_lock = true;
    }
    else
        motor->overspeed_cnt = 0U;
    if (motor->overspeed_lock)
        g->active |= DJ_FAULT_SPEED;
    g->active |= g->latched;
}

int16_t dj_guard_finish(dj_motor_object_t *motor, const dj_motor_measure_t *m,
                        int16_t request, uint32_t now)
{
    dj_guard_t *g = &motor->guard;
    int32_t limit = command_limit(motor->type);
    /* 现有拨盘和摩擦轮已在回调内降额，这里只收紧上限，避免重复乘系数。 */
    if ((motor->load != DJ_LOAD_GENERAL) &&
        m->temperature_valid && (m->temperature >= SHOOT_TEMP_DERATE_C) &&
        (m->temperature < SHOOT_TEMP_CUTOFF_C))
    {
        float span = SHOOT_TEMP_CUTOFF_C - SHOOT_TEMP_DERATE_C;
        float fraction = (m->temperature - SHOOT_TEMP_DERATE_C) / span;
        limit = (int32_t)(limit * (1.0f - fraction * (1.0f - SHOOT_TEMP_DERATE_MIN)));
    }
    g->active |= g->latched;
    int32_t out = (motor->stopped || !m->online || g->active) ? 0 : request;
    if (out > limit) out = limit;
    if (out < -limit) out = -limit;

    /* 未收到首帧和等待成组设备上线属于初始化，不占用首次故障记录。 */
    uint16_t reason = g->active & ~DJ_FAULT_GROUP;
    if (!g->had_feedback) reason &= ~DJ_FAULT_OFFLINE;
    if (reason && !g->first.reason)
    {
        g->first = (dj_fault_record_t){
            .tick_ms = now, .feedback_age_ms = now - m->last_update_ms,
            .reason = reason, .context = g->snapshot.context, .mode = g->snapshot.mode,
            .synced = g->snapshot.synced, .authorized = g->snapshot.authorized,
            .pending = g->snapshot.pending,
            .rpm = m->speed_rpm, .current_raw = m->real_current,
            .previous_cmd = g->final_cmd, .requested_cmd = request, .final_cmd = (int16_t)out,
            .temperature = m->temperature, .temperature_valid = m->temperature_valid,
            .esc_error = m->first_esc_error ? m->first_esc_error : m->esc_error,
            .angle_deg = m->total_angle, .error_deg = g->error_deg
        };
    }
    g->request_cmd = request;
    g->final_cmd = (int16_t)out;
    return g->final_cmd;
}

static bool group_blocked(const dj_motor_object_t *motor, uint8_t rods, uint8_t friction)
{
    return !motor->stopped &&
           ((motor->load == DJ_LOAD_ROD && rods != ROD_MOTOR_NUM) ||
            (motor->load == DJ_LOAD_FRICTION && friction != FRIC_NUM));
}

void dj_guard_step(dj_motor_object_t *motors, const dj_motor_measure_t *samples,
                   uint8_t count, uint32_t now)
{
    /* count 由注册表限制在 DJ_MOTOR_MAX_COUNT 内。 */
    int16_t requests[DJ_MOTOR_MAX_COUNT] = {0};
    uint8_t rods = 0U, friction = 0U;
    for (uint8_t i = 0; i < count; ++i)
    {
        dj_motor_object_t *motor = &motors[i];
        if (motor->guard_prepare != NULL)
            motor->guard_prepare(&samples[i], motor->ctx);
        dj_guard_begin(motor, &samples[i], now);
        if (!motor->guard.active && !motor->stopped && motor->control)
        {
            if (motor->load == DJ_LOAD_ROD) ++rods;
            if (motor->load == DJ_LOAD_FRICTION) ++friction;
        }
    }

    for (uint8_t i = 0; i < count; ++i)
    {
        dj_motor_object_t *motor = &motors[i];
        if (motor->stopped || !motor->control)
        {
            motor->guard.request_valid = false;
            continue;
        }
        dj_motor_measure_t feedback = samples[i];
        /* 让控制器走离线清积分路径，保留原始反馈作为故障依据。
         * yaw 指令饱和时仍运行回调，以便按当前请求值判断恢复。 */
        if ((motor->guard.active & (uint16_t)~DJ_FAULT_CMD_SAT) ||
            group_blocked(motor, rods, friction))
            feedback.online = false;
        motor->guard.request_valid = feedback.online ? 1U : 0U;
        requests[i] = motor->control(&feedback, motor->ctx);
        if (motor->guard.latched)
        {
            if (motor->load == DJ_LOAD_ROD) rods = 0U;
            if (motor->load == DJ_LOAD_FRICTION) friction = 0U;
        }
    }

    /* 回调也可能发现新的故障，所有成员完成检查后才允许写入 CAN 帧。 */
    for (uint8_t i = 0; i < count; ++i)
    {
        dj_motor_object_t *motor = &motors[i];
        if (group_blocked(motor, rods, friction))
            motor->guard.active |= DJ_FAULT_GROUP;
        dj_guard_finish(motor, &samples[i], requests[i], now);
    }
}
