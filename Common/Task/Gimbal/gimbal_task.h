/**
  ******************************************************************************
  * @file    gimbal_task.h
  * @brief   云台任务：yaw GM6020(CAN2) / pitch M3508(CAN1)
  *
  * yaw：上板 IMU 角度外环 -> 0x300 -> 下板编码器速度内环。
  * pitch：拨轮/视觉目标角 -> 上板 IMU 角度外环 -> 编码器速度内环。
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
 * @note  yaw 与 pitch 都限幅到机械行程内；pitch 目标角在同一次调用中生效
 */
void gimbal_set_target(float yaw_deg, float pitch_deg);

/** 设置目标角速度（°/s），仅 GIMBAL_MODE_SPEED 使用 */
void gimbal_set_speed(float yaw_dps, float pitch_dps);

/** 读反馈快照 */
void gimbal_get_fdb(gimbal_fdb_t *out);

/** 当前模式 */
gimbal_mode_e gimbal_get_mode(void);

/** 自瞄使能状态，1 = sw1 下档且 sw2 非上档 */
uint8_t gimbal_get_auto_aim_armed(void);

/** 视觉开火请求，1 = mode=2 且当前目标已被接受 */
uint8_t gimbal_vision_fire_request(void);

/**
 * @brief 读 yaw 角度外环输出的目标角速度
 * @param dps 输出，单位 °/s
 * @return 1 = 有效，0 = IMU 未就绪或 yaw 未出力
 * @note  上板专用。yaw 速度内环在下板，本值经 0x300 下发
 */
uint8_t gimbal_get_yaw_ref(float *dps);

/**
 * @brief 读 IMU 实测 yaw 角速度
 * @param dps 输出，单位 °/s
 * @return 1 = yaw 在线，0 = 无有效反馈
 * @note  上板专用。下板速度内环用它替代 GM6020 的 1 rpm 量化转速
 */
uint8_t gimbal_get_yaw_speed(float *dps);

#ifdef __cplusplus
}
#endif

#endif /* __GIMBAL_TASK_H__ */
