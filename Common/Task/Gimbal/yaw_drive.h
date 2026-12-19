/**
  ******************************************************************************
  * @file    yaw_drive.h
  * @brief   下板 yaw 速度内环：跟踪上板下发的目标角速度
  *
 *   上板用云台 IMU 闭合角度外环，输出 °/s 目标角速度；速度内环的参考与
 *   上板 IMU 实测角速度均经 0x300 往返，不依赖 GM6020 的整数 rpm 反馈。
 *   仅下板编译。
  ******************************************************************************
  */

#ifndef YAW_DRIVE_H
#define YAW_DRIVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 注册 yaw 电机与速度环，需在调度器启动后、首次发帧前调用 */
void yaw_drive_init(void);

/** 从链路刷新参考值与使能，1 kHz 在底盘线程中调用 */
void yaw_drive_update(void);

/** 当前目标角速度 °/s */
float yaw_drive_get_ref(void);

/** 当前实测角速度 °/s */
float yaw_drive_get_actual(void);

/** 1 = 本次已使能出力 */
uint8_t yaw_drive_is_enabled(void);

/** GM6020 机械角 0~8191，电机未注册时返回 0 */
uint16_t yaw_drive_get_ecd(void);

/** 转子转速 rpm，电机未注册时返回 0 */
int16_t yaw_drive_get_rpm(void);

/** 实测转矩电流原始值，电机未注册时返回 0 */
int16_t yaw_drive_get_current(void);

#ifdef __cplusplus
}
#endif

#endif /* YAW_DRIVE_H */
