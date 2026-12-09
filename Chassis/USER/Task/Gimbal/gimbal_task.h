/**
  ******************************************************************************
  * @file    gimbal_task.h
  * @brief   云台任务：yaw GM6020(CAN2) / pitch M3508(CAN3)
  *
  * yaw：角度环 -> 角速度环 -> 电压输出。
  * pitch：拨轮给目标角速度，速度环 -> 电流输出；开环模式下为恒流加降流。
  ******************************************************************************
  */

#ifndef __GIMBAL_TASK_H__
#define __GIMBAL_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/** 云台工作模式 */
typedef enum
{
    GIMBAL_MODE_RELAX = 0,      /**< 断力 */
    GIMBAL_MODE_HOME,           /**< 回中，到位后自动切 ANGLE */
    GIMBAL_MODE_ANGLE,          /**< 角度控制 */
    GIMBAL_MODE_SPEED,          /**< 速度控制 */
} gimbal_mode_e;

/** 云台反馈 */
typedef struct
{
    gimbal_mode_e mode;
    bool     homed;
    bool     online[2];         /**< 0=yaw 1=pitch */
    float    yaw_deg;           /**< ° */
    float    pitch_deg;         /**< ° */
    float    yaw_target;        /**< ° */
    float    pitch_target;      /**< ° */
    float    yaw_speed_dps;     /**< °/s */
    float    pitch_speed_dps;   /**< °/s */
    int16_t  yaw_out;           /**< 电压输出 */
    int16_t  pitch_out;         /**< 电压输出 */
} gimbal_fdb_t;

/** 设置工作模式 */
void gimbal_set_mode(gimbal_mode_e mode);

/**
 * @brief 设置目标角度（相对中位，单位 °）
 * @note  yaw 与 pitch 都限幅到机械行程内；当前 pitch 由速度环驱动，目标角不参与控制
 */
void gimbal_set_target(float yaw_deg, float pitch_deg);

/** 设置目标角速度（°/s） */
void gimbal_set_speed(float yaw_dps, float pitch_dps);

/** 读反馈快照 */
void gimbal_get_fdb(gimbal_fdb_t *out);

/** 当前模式 */
gimbal_mode_e gimbal_get_mode(void);

/**
 * @brief 读 yaw 角度外环输出的目标角速度
 * @param dps 输出，单位 °/s
 * @return 1 = 有效，0 = IMU 未就绪或 yaw 未出力
 * @note  上板专用。yaw 速度内环在下板，本值经 0x300 下发
 */
uint8_t gimbal_get_yaw_ref(float *dps);

#ifdef __cplusplus
}
#endif

#endif /* __GIMBAL_TASK_H__ */
