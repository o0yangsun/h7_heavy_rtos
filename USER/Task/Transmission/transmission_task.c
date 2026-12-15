/**
  ******************************************************************************
  * @file    transmission_task.c
  * @brief   小电脑链路线程：BCP 帧收发与指令快照，1 ms 周期
  *
  *   下行解析 0x22 视觉、0x12 底盘、0xF0 心跳；上行 10 ms 发 0x23、100 ms 发 0x24。
  *   0x24 的 can_fire 与 reject_reason 由 shoot_task 提供，本线程只做序列化：
  *   有故障时拒绝原因取拨盘故障，无故障但拨盘未到位取拨盘未就绪；
  *   摩擦轮、热量与裁判判据待接入。
  ******************************************************************************
  */

#include "transmission_task.h"
#include "trans_frame.h"
#include "trans_usb.h"
#include "gimbal_task.h"
#include "shoot_task.h"
#include "task_common.h"
#include "log_uart.h"
#include "robot.h"
#include "robot_config.h"
#include "cmsis_os.h"
#include "main.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

volatile trans_diag_t g_trans_diag;

static task_stat_t          s_stat;
static trans_frame_parser_t s_parser;
static trans_vision_cmd_t   s_vision;
static trans_pc_chassis_t   s_pc_chassis;
/* 视觉联调固定上报 AUTO_AIM；接入云台状态机后改为按模式映射。 */
static volatile uint8_t     s_gimbal_mode = TRANS_GIMBAL_MODE_REPORT;

static trans_yaw_unwrap_t s_yaw_unwrap;
static uint8_t            s_gimbal_was_online;
static float              s_pitch_deg;
static float              s_yaw_vel_last_dps;
static uint32_t           s_yaw_vel_last_ms;
static float              s_yaw_acc_lpf_dps2;

/* 0x24 是发射许可上报，不是开火命令：击发仍由 shoot_task 按遥控执行。
 * 未接入前保持不可开火占位，弹速无测速填 0，launcher_state 未知填 255。 */
#define TRANS_SHOOT_CAN_FIRE_PLACEHOLDER        0U
#define TRANS_SHOOT_REJECT_PLACEHOLDER          ((uint8_t)TRANS_SHOOT_REJECT_REFEREE_NOT_READY)
#define TRANS_SHOOT_BULLET_SPEED_PLACEHOLDER    0U
#define TRANS_SHOOT_LAUNCHER_STATE_PLACEHOLDER  255U

static float trans_update_yaw_acc(float yaw_vel_dps, uint32_t now_ms)
{
    float dt;
    float acc;

    if (s_yaw_vel_last_ms == 0U)
    {
        s_yaw_vel_last_ms  = now_ms;
        s_yaw_vel_last_dps = yaw_vel_dps;
        return 0.0f;
    }

    dt = (float)(now_ms - s_yaw_vel_last_ms) * 0.001f;
    if (dt < 0.001f)
    {
        dt = 0.001f;
    }

    acc = (yaw_vel_dps - s_yaw_vel_last_dps) / dt;
    s_yaw_acc_lpf_dps2 += TRANS_YAW_ACC_LPF_ALPHA * (acc - s_yaw_acc_lpf_dps2);
    s_yaw_vel_last_dps  = yaw_vel_dps;
    s_yaw_vel_last_ms   = now_ms;

    return s_yaw_acc_lpf_dps2;
}

static void trans_dispatch(const trans_frame_t *f, uint32_t now_ms)
{
    g_trans_diag.last_id    = f->id;
    g_trans_diag.last_len   = f->len;
    g_trans_diag.last_rx_ms = now_ms;

    switch (f->id)
    {
        case TRANS_ID_VISION_CMD:
            if (trans_msg_parse_vision(f, &s_vision, now_ms) != 0U)
            {
                s_vision.seq++;
                g_trans_diag.rx_0x22++;
            }
            else
            {
                g_trans_diag.invalid_payload++;
            }
            break;

        case TRANS_ID_CHASSIS_CMD:
            if (trans_msg_parse_pc_chassis(f, &s_pc_chassis, now_ms) != 0U)
            {
                g_trans_diag.rx_0x12++;
            }
            else
            {
                g_trans_diag.invalid_payload++;
            }
            break;

        case TRANS_ID_HEARTBEAT:
            g_trans_diag.rx_0xf0++;
            break;

        default:
            g_trans_diag.unknown_id++;
            break;
    }
}

void trans_rx_push(const uint8_t *buf, uint16_t len)
{
    trans_usb_rx_isr(buf, len);
}

void trans_rx_byte(uint8_t b)
{
    trans_usb_rx_isr(&b, 1U);
}

uint8_t trans_send_frame(uint8_t id, const void *data, uint8_t len)
{
#if ENABLE_TRANSMISSION
    uint8_t  frame[TRANS_FRAME_MAX_SIZE];
    uint16_t n;

    if (len > TRANS_FRAME_MAX_PAYLOAD)
    {
        return 0U;
    }

    n = trans_frame_build(id, (const uint8_t *)data, len, frame, (uint16_t)sizeof(frame));
    if (n == 0U)
    {
        return 0U;
    }

    if (trans_usb_tx(frame, n) == 0U)
    {
        return 0U;
    }

    g_trans_diag.tx_frames++;
    return 1U;
#else
    (void)id;
    (void)data;
    (void)len;
    return 0U;
#endif
}

uint8_t trans_link_online(void)
{
    uint32_t last = g_trans_diag.last_rx_ms;

    if (last == 0U)
    {
        return 0U;
    }

    return trans_msg_is_fresh(HAL_GetTick(), last, TRANS_RX_TIMEOUT_MS);
}

void trans_get_vision(trans_vision_cmd_t *out)
{
    if (out == 0)
    {
        return;
    }

    taskENTER_CRITICAL();
    *out = s_vision;
    taskEXIT_CRITICAL();

    if ((out->seq == 0U) || (out->valid == 0U) ||
        (trans_msg_is_fresh(HAL_GetTick(), out->tick_ms, TRANS_RX_TIMEOUT_MS) == 0U))
    {
        out->valid = 0U;
    }
}

void trans_get_pc_chassis(trans_pc_chassis_t *out)
{
    if (out == 0)
    {
        return;
    }

    taskENTER_CRITICAL();
    *out = s_pc_chassis;
    taskEXIT_CRITICAL();

    if ((out->valid == 0U) ||
        (trans_msg_is_fresh(HAL_GetTick(), out->tick_ms, TRANS_RX_TIMEOUT_MS) == 0U))
    {
        out->valid = 0U;
    }
}

void trans_set_gimbal_mode(uint8_t mode)
{
    if (mode <= 3U)
    {
        s_gimbal_mode = mode;
    }
}

void StartTransmissionTask(void const *argument)
{
    static trans_frame_t frame;
    uint8_t  chunk[32];
    uint32_t next_tx_23;
    uint32_t next_tx_24;

    (void)argument;

    memset((void *)&g_trans_diag, 0, sizeof(g_trans_diag));
    memset(&s_vision, 0, sizeof(s_vision));
    memset(&s_pc_chassis, 0, sizeof(s_pc_chassis));
    trans_frame_parser_init(&s_parser);

    trans_yaw_unwrap_reset(&s_yaw_unwrap);
    s_gimbal_was_online = 0U;
    s_pitch_deg         = 0.0f;
    s_yaw_vel_last_dps  = 0.0f;
    s_yaw_vel_last_ms   = 0U;
    s_yaw_acc_lpf_dps2  = 0.0f;

    task_stat_init(&s_stat, TRANS_TASK_PERIOD_MS);

    next_tx_23 = HAL_GetTick() + TRANS_GIMBAL_FB_PERIOD_MS;
    next_tx_24 = HAL_GetTick() + TRANS_SHOOT_STATUS_PERIOD_MS;

    log_printf("[TRN] up: USB BCP addr=0x%02X 23:%ums 24:%ums mode=%u\r\n",
               (unsigned)TRANS_FRAME_ADDR,
               (unsigned)TRANS_GIMBAL_FB_PERIOD_MS,
               (unsigned)TRANS_SHOOT_STATUS_PERIOD_MS,
               (unsigned)s_gimbal_mode);

    for (;;)
    {
        uint32_t now = HAL_GetTick();
        uint16_t drained = 0U;
        uint16_t n;
        uint16_t i;

        task_stat_begin(&s_stat, now);

        trans_usb_poll();

#if TRANS_RX_ENABLE
        while (drained < TRANS_RX_DRAIN_MAX)
        {
            uint16_t want = (uint16_t)(TRANS_RX_DRAIN_MAX - drained);

            if (want > (uint16_t)sizeof(chunk))
            {
                want = (uint16_t)sizeof(chunk);
            }

            n = trans_usb_read(chunk, want);
            if (n == 0U)
            {
                break;
            }

            g_trans_diag.rx_bytes += n;
            drained = (uint16_t)(drained + n);

            for (i = 0U; i < n; i++)
            {
                if (trans_frame_parser_feed(&s_parser, chunk[i], &frame) != 0U)
                {
                    g_trans_diag.rx_frames++;
                    trans_dispatch(&frame, now);
                }
            }
        }
#endif

        g_trans_diag.checksum_errors = s_parser.checksum_errors;
        g_trans_diag.length_errors   = s_parser.length_errors;
        g_trans_diag.address_errors  = s_parser.address_errors;
        g_trans_diag.discarded_bytes = s_parser.discarded_bytes;
        g_trans_diag.ring_overflow   = trans_usb_overflow_count();
        g_trans_diag.tx_busy         = trans_usb_tx_busy_count();
        g_trans_diag.tx_error        = trans_usb_tx_error_count();
        g_trans_diag.log_dropped     = log_uart_dropped_count();
        g_trans_diag.loop_cnt        = s_stat.loop_cnt;
        g_trans_diag.loop_dt_max_ms  = s_stat.dt_max_ms;
        g_trans_diag.loop_overrun_cnt = s_stat.overrun_cnt;

        if ((s_vision.seq != 0U) &&
            ((now - s_vision.tick_ms) >= TRANS_RX_TIMEOUT_MS))
        {
            s_vision.valid = 0U;
        }
        if ((s_pc_chassis.valid != 0U) &&
            ((now - s_pc_chassis.tick_ms) >= TRANS_RX_TIMEOUT_MS))
        {
            s_pc_chassis.valid = 0U;
        }

#if ENABLE_TRANSMISSION
        if (trans_usb_ready() != 0U)
        {
            if ((int32_t)(now - next_tx_23) >= 0)
            {
                uint32_t late_ms = now - next_tx_23;
                gimbal_fdb_t fdb;
                float yaw_deg;
                float pitch_deg;
                float yaw_vel;
                float yaw_acc;
                uint8_t payload[TRANS_GIMBAL_FB_PAYLOAD_LEN];
                uint8_t plen;

                if (late_ms >= TRANS_GIMBAL_FB_PERIOD_MS)
                {
                    g_trans_diag.tx_0x23_missed += late_ms / TRANS_GIMBAL_FB_PERIOD_MS;
                }
                do
                {
                    next_tx_23 += TRANS_GIMBAL_FB_PERIOD_MS;
                } while ((int32_t)(now - next_tx_23) >= 0);

                /* GIM_USE_IMU_FEEDBACK=0 时 fdb 的 yaw/pitch 来自电机编码器，
                 * 是相对中位角，不是 IMU 绝对角，底盘转动后不保持绝对方位；
                 * 云台离线时沿用上次连续角。 */
                gimbal_get_fdb(&fdb);

                if (fdb.online[0] != false)
                {
                    if (s_gimbal_was_online == 0U)
                    {
                        trans_yaw_unwrap_reset(&s_yaw_unwrap);
                        s_gimbal_was_online = 1U;
                    }
                    yaw_deg = trans_yaw_unwrap_update(&s_yaw_unwrap, fdb.yaw_deg);
                }
                else
                {
                    s_gimbal_was_online = 0U;
                    yaw_deg = s_yaw_unwrap.continuous_deg;
                }

                if (fdb.online[1] != false)
                {
                    s_pitch_deg = fdb.pitch_deg;
                }
                pitch_deg = s_pitch_deg;

                yaw_vel = (fdb.online[0] != false) ? fdb.yaw_speed_dps : 0.0f;
                yaw_acc = trans_update_yaw_acc(yaw_vel, now);

                plen = trans_msg_build_gimbal_fb(payload, s_gimbal_mode,
                                                 yaw_deg, pitch_deg,
                                                 yaw_vel, yaw_acc);
                if (trans_send_frame(TRANS_ID_GIMBAL_FB, payload, plen) != 0U)
                {
                    g_trans_diag.tx_0x23++;
                }
                else
                {
                    g_trans_diag.tx_0x23_fail++;
                }
            }

            if ((int32_t)(now - next_tx_24) >= 0)
            {
                uint32_t late_ms = now - next_tx_24;
                uint8_t payload[TRANS_SHOOT_PAYLOAD_LEN];
                uint8_t plen;
                uint8_t can_fire;
                uint8_t reject;

                if (late_ms >= TRANS_SHOOT_STATUS_PERIOD_MS)
                {
                    g_trans_diag.tx_0x24_missed += late_ms / TRANS_SHOOT_STATUS_PERIOD_MS;
                }
                do
                {
                    next_tx_24 += TRANS_SHOOT_STATUS_PERIOD_MS;
                } while ((int32_t)(now - next_tx_24) >= 0);

                /* 许可取自发射模块：故障优先，其次看拨盘是否到位 */
                if (shoot_get_fault() != 0U)
                {
                    can_fire = 0U;
                    reject   = (uint8_t)TRANS_SHOOT_REJECT_TRIGGER_FAULT;
                }
                else if (shoot_get_ready() == 0U)
                {
                    can_fire = 0U;
                    reject   = (uint8_t)TRANS_SHOOT_REJECT_TRIGGER_NOT_READY;
                }
                else
                {
                    can_fire = 1U;
                    reject   = (uint8_t)TRANS_SHOOT_REJECT_NONE;
                }

                plen = trans_msg_build_shoot_status(
                    payload,
                    can_fire,
                    reject,
                    TRANS_SHOOT_BULLET_SPEED_PLACEHOLDER,
                    TRANS_SHOOT_LAUNCHER_STATE_PLACEHOLDER);
                if (trans_send_frame(TRANS_ID_SHOOT_STATUS, payload, plen) != 0U)
                {
                    g_trans_diag.tx_0x24++;
                }
                else
                {
                    g_trans_diag.tx_0x24_fail++;
                }
            }

            trans_usb_poll();
        }
        else
        {
            next_tx_23 = now + TRANS_GIMBAL_FB_PERIOD_MS;
            next_tx_24 = now + TRANS_SHOOT_STATUS_PERIOD_MS;
        }
#endif

        task_stat_end(&s_stat, HAL_GetTick());
        osDelay(1);
    }
}
