/**
  ******************************************************************************
  * @file    trigger_drive.h
  * @brief   下板拨弹驱动：位置/速度环，命令来自板间链路
  *
  *   上板只负责开火决策（模式 + 单调递增发数序号），本模块在下板用本地
  *   编码器闭合角度与速度环。发数按序号增量补执行，丢帧不漏发。仅下板编译。
  ******************************************************************************
  */

#ifndef TRIGGER_DRIVE_H
#define TRIGGER_DRIVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 注册拨弹电机与双环，需在调度器启动后、首次发帧前调用 */
void trigger_drive_init(void);

/** 从链路刷新模式与补发数，1 kHz 在底盘线程中调用 */
void trigger_drive_update(void);

/** 当前模式，取值同 shoot_trigger_mode_e */
uint8_t trigger_drive_get_mode(void);

/** 目标与实测角，电机轴累计角度 */
float trigger_drive_get_target(void);
float trigger_drive_get_angle(void);

/** 故障位，取值见 BD_TRIG_F_* */
uint8_t trigger_drive_get_fault(void);

/** 拨弹电机温度 ℃ */
int8_t trigger_drive_get_temp(void);

/** 1 = 拨盘到位可击发 */
uint8_t trigger_drive_get_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* TRIGGER_DRIVE_H */
