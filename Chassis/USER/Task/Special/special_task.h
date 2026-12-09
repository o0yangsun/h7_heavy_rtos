/**
  ******************************************************************************
  * @file    special_task.h
  * @brief   特殊机构线程：两个 M2006 同步驱动丝杆前后
  ******************************************************************************
  */

#ifndef __SPECIAL_TASK_H__
#define __SPECIAL_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 丝杆运行状态 */
typedef enum
{
    ROD_STATE_STOP = 0,     /**< 停止，保持当前位置 */
    ROD_STATE_FWD,          /**< 伸出 */
    ROD_STATE_BACK,         /**< 收回 */
    ROD_STATE_LIMIT,        /**< 到达软限位 */
    ROD_STATE_FAULT,        /**< 堵转或两电机不同步 */
} rod_state_e;

typedef struct
{
    uint32_t    loop_cnt;
    rod_state_e state;
    float       target_rpm;     /**< 输出轴目标转速 */
    float       act_rpm;        /**< 输出轴实测转速，取主电机 */
    float       rod_deg;        /**< 输出轴累计角度 */
    int16_t     out_master;     /**< 主电机电流 */
    int16_t     out_slave;      /**< 从电机电流 */
    uint8_t     online_mask;    /**< bit0 主，bit1 从 */
    uint8_t     fault;          /**< bit0 堵转，bit1 不同步 */
} special_diag_t;

extern volatile special_diag_t g_special_diag;

/** 读诊断快照 */
void special_get_diag(special_diag_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __SPECIAL_TASK_H__ */
