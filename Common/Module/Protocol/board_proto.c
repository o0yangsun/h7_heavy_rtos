/**
  ******************************************************************************
  * @file    board_proto.c
  * @brief   BCP-B 板间消息编解码实现，详见 board_proto.h
  ******************************************************************************
  */

#include "board_proto.h"

#include <stddef.h>

/* 发送缓冲按 BD_LEN_MAX 分配，最长载荷不得越界 */
_Static_assert(BD_LEN_REFEREE <= BD_LEN_MAX, "BD_LEN_MAX is smaller than the longest payload");
_Static_assert(BD_LEN_CMD     <= BD_LEN_MAX, "BD_LEN_MAX is smaller than the longest payload");
_Static_assert(BD_LEN_STATUS  <= BD_LEN_MAX, "BD_LEN_MAX is smaller than the longest payload");

/* ------------------------------ 字节序辅助 ------------------------------- */

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void put_i16(uint8_t *p, int16_t v)
{
    put_u16(p, (uint16_t)v);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)get_u16(p);
}

static void clear_payload(uint8_t *out, uint8_t len)
{
    uint8_t i;

    for (i = 0U; i < len; i++)
    {
        out[i] = 0U;
    }
}

/* ------------------------------ 事件 CRC -------------------------------- */

/** 事件帧的 CRC8，多项式 0x07，初值 0x00，覆盖 0~5 字节 */
static uint8_t bd_crc8(const uint8_t *p, uint8_t len)
{
    uint8_t crc = 0U;
    uint8_t i;
    uint8_t b;

    for (i = 0U; i < len; i++)
    {
        crc ^= p[i];
        for (b = 0U; b < 8U; b++)
        {
            crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                        : (uint8_t)(crc << 1);
        }
    }

    return crc;
}

/* ------------------------------ 长度查询 -------------------------------- */

uint8_t bd_proto_len(uint32_t id)
{
    switch (id)
    {
        case BD_ID_CMD:       return BD_LEN_CMD;
        case BD_ID_GIM_ATT:   return BD_LEN_GIM_ATT;
        case BD_ID_HELLO:     return BD_LEN_HELLO;
        case BD_ID_EVENT:     return BD_LEN_EVENT;
        case BD_ID_EVENT_ACK: return BD_LEN_EVENT_ACK;
        case BD_ID_STATUS:    return BD_LEN_STATUS;
        case BD_ID_POWER:     return BD_LEN_POWER;
        case BD_ID_REFEREE:   return BD_LEN_REFEREE;
        case BD_ID_FAULT:     return BD_LEN_FAULT;
        case BD_ID_CHS_ATT:   return BD_LEN_CHS_ATT;
        default:              return 0U;
    }
}

/* -------------------------------- 打包 ---------------------------------- */

static void pack_cmd(const bd_cmd_t *m, uint8_t *out)
{
    put_i16(&out[0],  m->vx_mmps);
    put_i16(&out[2],  m->vy_mmps);
    put_i16(&out[4],  m->vw_mrps);
    put_i16(&out[6],  m->yaw_ref);
    out[8]  = m->trigger_mode;
    out[9]  = m->shot_seq;
    out[10] = m->flags;
    out[11] = m->chassis_mode;
    put_i16(&out[12], m->pitch_cdeg);
    put_i16(&out[14], m->rod_cmd);
    out[16] = m->aux_layer;
    out[17] = 0U;
    out[18] = 0U;
}

static void pack_status(const bd_status_t *m, uint8_t *out)
{
    put_i16(&out[0],  m->vx_mmps);
    put_i16(&out[2],  m->vy_mmps);
    put_i16(&out[4],  m->vw_mrps);
    put_u16(&out[6],  m->yaw_ecd);
    put_i16(&out[8],  m->yaw_rpm);
    put_i16(&out[10], m->gyro_z_dps10);
    put_i16(&out[12], m->yaw_current);
    out[14] = m->flags;
    out[15] = m->trig_fault;
    out[16] = (uint8_t)m->trig_temp;
    out[17] = m->trig_ready;
    out[18] = 0U;
}

static void pack_power(const bd_power_t *m, uint8_t *out)
{
    put_i16(&out[0], m->bat_power_dw);
    put_i16(&out[2], m->total_power_dw);
    out[4] = m->cap_energy;
    out[5] = m->flags;
    out[6] = m->scale;
}

static void pack_referee(const bd_referee_t *m, uint8_t *out)
{
    put_u16(&out[0],  m->heat_limit);
    put_u16(&out[2],  m->barrel_heat);
    out[4] = m->cooling;
    out[5] = m->bullets;
    put_u16(&out[6],  m->hp);
    put_u16(&out[8],  m->power_limit);
    put_u16(&out[10], m->buffer_energy);
    out[12] = m->game_progress;
    out[13] = m->robot_id;
    out[14] = m->color;
    out[15] = m->level;
    put_u16(&out[16], m->stage_remain_time);
    put_u16(&out[18], m->chassis_power_dw);
    out[20] = m->online;
    out[21] = m->flags;
}

static void pack_gim_att(const bd_gim_att_t *m, uint8_t *out)
{
    put_i16(&out[0], m->pitch_cdeg);
    put_i16(&out[2], m->roll_cdeg);
    put_i16(&out[4], m->yaw_cdeg);
    out[6] = m->flags;
}

static void pack_chs_att(const bd_chs_att_t *m, uint8_t *out)
{
    put_i16(&out[0], m->roll_cdeg);
    put_i16(&out[2], m->pitch_cdeg);
    put_i16(&out[4], m->yaw_rate_dps10);
    out[6] = m->flags;
}

static void pack_fault(const bd_fault_t *m, uint8_t *out)
{
    put_u16(&out[0], m->err_code);
    out[2] = m->wheel_online;
    put_u16(&out[3], m->uptime_s);
    out[5] = m->flags;
}

static void pack_hello(const bd_hello_t *m, uint8_t *out)
{
    out[0] = m->version;
    out[1] = m->role;
    out[2] = m->fw_version;
    put_u16(&out[3], m->uptime_s);
    out[5] = m->flags;
}

static void pack_event(const bd_event_t *m, uint8_t *out)
{
    out[0] = m->seq;
    out[1] = m->opcode;
    out[2] = m->arg[0];
    out[3] = m->arg[1];
    out[4] = m->arg[2];
    out[5] = 0U;
    out[6] = bd_crc8(out, 6U);
}

/* -------------------------------- 解包 ---------------------------------- */

static void unpack_cmd(const uint8_t *in, bd_cmd_t *m)
{
    m->vx_mmps      = get_i16(&in[0]);
    m->vy_mmps      = get_i16(&in[2]);
    m->vw_mrps      = get_i16(&in[4]);
    m->yaw_ref      = get_i16(&in[6]);
    m->trigger_mode = in[8];
    m->shot_seq     = in[9];
    m->flags        = in[10];
    m->chassis_mode = in[11];
    m->pitch_cdeg   = get_i16(&in[12]);
    m->rod_cmd      = get_i16(&in[14]);
    m->aux_layer    = in[16];
    m->reserved[0]  = in[17];
    m->reserved[1]  = in[18];
}

static void unpack_status(const uint8_t *in, bd_status_t *m)
{
    m->vx_mmps      = get_i16(&in[0]);
    m->vy_mmps      = get_i16(&in[2]);
    m->vw_mrps      = get_i16(&in[4]);
    m->yaw_ecd      = get_u16(&in[6]);
    m->yaw_rpm      = get_i16(&in[8]);
    m->gyro_z_dps10 = get_i16(&in[10]);
    m->yaw_current  = get_i16(&in[12]);
    m->flags        = in[14];
    m->trig_fault   = in[15];
    m->trig_temp    = (int8_t)in[16];
    m->trig_ready   = in[17];
    m->reserved     = in[18];
}

static void unpack_power(const uint8_t *in, bd_power_t *m)
{
    m->bat_power_dw   = get_i16(&in[0]);
    m->total_power_dw = get_i16(&in[2]);
    m->cap_energy     = in[4];
    m->flags          = in[5];
    m->scale          = in[6];
}

static void unpack_referee(const uint8_t *in, bd_referee_t *m)
{
    m->heat_limit        = get_u16(&in[0]);
    m->barrel_heat       = get_u16(&in[2]);
    m->cooling           = in[4];
    m->bullets           = in[5];
    m->hp                = get_u16(&in[6]);
    m->power_limit       = get_u16(&in[8]);
    m->buffer_energy     = get_u16(&in[10]);
    m->game_progress     = in[12];
    m->robot_id          = in[13];
    m->color             = in[14];
    m->level             = in[15];
    m->stage_remain_time = get_u16(&in[16]);
    m->chassis_power_dw  = get_u16(&in[18]);
    m->online            = in[20];
    m->flags             = in[21];
}

static void unpack_gim_att(const uint8_t *in, bd_gim_att_t *m)
{
    m->pitch_cdeg = get_i16(&in[0]);
    m->roll_cdeg  = get_i16(&in[2]);
    m->yaw_cdeg   = get_i16(&in[4]);
    m->flags      = in[6];
}

static void unpack_chs_att(const uint8_t *in, bd_chs_att_t *m)
{
    m->roll_cdeg     = get_i16(&in[0]);
    m->pitch_cdeg    = get_i16(&in[2]);
    m->yaw_rate_dps10 = get_i16(&in[4]);
    m->flags         = in[6];
}

static void unpack_fault(const uint8_t *in, bd_fault_t *m)
{
    m->err_code     = get_u16(&in[0]);
    m->wheel_online = in[2];
    m->uptime_s     = get_u16(&in[3]);
    m->flags        = in[5];
}

static void unpack_hello(const uint8_t *in, bd_hello_t *m)
{
    m->version    = in[0];
    m->role       = in[1];
    m->fw_version = in[2];
    m->uptime_s   = get_u16(&in[3]);
    m->flags      = in[5];
}

static void unpack_event(const uint8_t *in, bd_event_t *m)
{
    m->seq    = in[0];
    m->opcode = in[1];
    m->arg[0] = in[2];
    m->arg[1] = in[3];
    m->arg[2] = in[4];
}

/* ------------------------------ 对外接口 -------------------------------- */

uint8_t bd_proto_pack(uint32_t id, const void *msg, uint8_t *out)
{
    uint8_t len = bd_proto_len(id);

    if ((msg == NULL) || (out == NULL) || (len == 0U) || (len > BD_LEN_MAX))
    {
        return 0U;
    }

    clear_payload(out, len);

    switch (id)
    {
        case BD_ID_CMD:       pack_cmd((const bd_cmd_t *)msg, out);           break;
        case BD_ID_STATUS:    pack_status((const bd_status_t *)msg, out);     break;
        case BD_ID_POWER:     pack_power((const bd_power_t *)msg, out);       break;
        case BD_ID_REFEREE:   pack_referee((const bd_referee_t *)msg, out);   break;
        case BD_ID_GIM_ATT:   pack_gim_att((const bd_gim_att_t *)msg, out);   break;
        case BD_ID_CHS_ATT:   pack_chs_att((const bd_chs_att_t *)msg, out);   break;
        case BD_ID_FAULT:     pack_fault((const bd_fault_t *)msg, out);       break;
        case BD_ID_HELLO:     pack_hello((const bd_hello_t *)msg, out);       break;
        case BD_ID_EVENT:
        case BD_ID_EVENT_ACK: pack_event((const bd_event_t *)msg, out);       break;
        default:
            return 0U;
    }

    return len;
}

uint8_t bd_proto_unpack(uint32_t id, const uint8_t *in, uint8_t len, void *msg)
{
    uint8_t expect = bd_proto_len(id);

    if ((in == NULL) || (msg == NULL) || (expect == 0U) || (len != expect))
    {
        return 0U;
    }

    switch (id)
    {
        case BD_ID_CMD:       unpack_cmd(in, (bd_cmd_t *)msg);         break;
        case BD_ID_STATUS:    unpack_status(in, (bd_status_t *)msg);   break;
        case BD_ID_POWER:     unpack_power(in, (bd_power_t *)msg);     break;
        case BD_ID_REFEREE:   unpack_referee(in, (bd_referee_t *)msg); break;
        case BD_ID_GIM_ATT:   unpack_gim_att(in, (bd_gim_att_t *)msg); break;
        case BD_ID_CHS_ATT:   unpack_chs_att(in, (bd_chs_att_t *)msg); break;
        case BD_ID_FAULT:     unpack_fault(in, (bd_fault_t *)msg);     break;
        case BD_ID_HELLO:     unpack_hello(in, (bd_hello_t *)msg);     break;
        case BD_ID_EVENT:
        case BD_ID_EVENT_ACK:
            if (in[6] != bd_crc8(in, 6U))
            {
                return 0U;
            }
            unpack_event(in, (bd_event_t *)msg);
            break;
        default:
            return 0U;
    }

    return 1U;
}
