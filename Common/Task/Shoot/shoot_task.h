/**
  ******************************************************************************
  * @file    shoot_task.h
  * @brief   上板摩擦轮控制。双板拨盘接口见 trigger_drive.h
  ******************************************************************************
  */

#ifndef __SHOOT_TASK_H__
#define __SHOOT_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 摩擦轮数量 */
#define SHOOT_FRIC_NUM          3U

/** 拨弹工作模式 */
typedef enum
{
    TRIGGER_MODE_STOP = 0,      /**< 保持当前位置，出力托住 */
    TRIGGER_MODE_SINGLE,        /**< 单发：目标角度前进一步 */
    TRIGGER_MODE_AUTO,          /**< 连发：定速正转 */
    TRIGGER_MODE_REVERSE,       /**< 下板进入反转时按步定位 */
} shoot_trigger_mode_e;

/** 发射故障位 */
#define SHOOT_FAULT_FRIC_STALL      0x01U   /**< 摩擦轮堵转 */
#define SHOOT_FAULT_TRIGGER_STALL   0x02U   /**< 拨盘堵转 */
#define SHOOT_FAULT_DRIVE           0x08U   /**< 摩擦轮反馈缺失或驱动保护 */
#define SHOOT_FAULT_OVERHEAT        0x04U   /**< 电机温度超限 */

/** 摩擦轮实际状态，供发射许可独立否决 */
typedef enum
{
    SHOOT_FRIC_OFF = 0,     /**< 已关闭或请求撤销 */
    SHOOT_FRIC_STARTING,    /**< 已使能但软启动或转速跟踪未稳定 */
    SHOOT_FRIC_READY,       /**< 三机在线、无故障且转速已跟踪目标 */
    SHOOT_FRIC_FAULT,       /**< 驱动或温度故障 */
    SHOOT_FRIC_UNKNOWN      /**< 电机未注册或反馈缺失/过期 */
} shoot_fric_state_e;

/** 运行诊断信息 */
typedef struct
{
    float    ref_out_rpm[SHOOT_FRIC_NUM];   /**< 摩擦轮目标输出轴转速 */
    float    act_out_rpm[SHOOT_FRIC_NUM];   /**< 摩擦轮实测输出轴转速 */
    int16_t  out[SHOOT_FRIC_NUM];           /**< 摩擦轮电流输出 */
    uint8_t  online_mask;                   /**< bit0~bit2 对应三个摩擦轮 */

    float    trigger_angle;                 /**< 拨弹电机轴累计角度 */
    float    trigger_target;                /**< 拨弹目标角度 */
    int16_t  trigger_out;                   /**< 拨弹电流输出 */
    uint8_t  trigger_mode;                  /**< shoot_trigger_mode_e */
    uint8_t  trigger_online;

    uint8_t  fault;                         /**< SHOOT_FAULT_* 位或，0 表示正常 */
    uint8_t  trigger_ready;                 /**< 旧单板位置状态，双板请读 0x310 */
    int16_t  trigger_temp;                  /**< 拨盘电机温度 °C */
    int16_t  fric_temp_max;                 /**< 三个摩擦轮最高温 °C */
    uint8_t  fric_state;                    /**< shoot_fric_state_e */

    uint32_t loop_cnt;
    uint8_t  enabled;
} shoot_diag_t;

extern volatile shoot_diag_t g_shoot_diag;

/* --------------------------------- 摩擦轮 --------------------------------- */

/**
 * @brief 设置摩擦轮目标转速
 * @param out_rpm 输出轴转速，正为发射方向，内部限幅到 ±FRIC_MAX_OUT_RPM
 * @note  台架模式下由 ShootTask 周期覆盖，外部设置不会保留
 */
void shoot_set_friction_rpm(float out_rpm);

/** 当前摩擦轮目标输出轴转速 */
float shoot_get_friction_rpm(void);

/**
 * @brief 使能或松开摩擦轮
 * @param enable 0 松开（输出强制 0），非 0 允许出力
 * @note  初始状态为松开，须显式调用才会转动
 */
void shoot_set_friction_enable(uint8_t enable);

/* ---------------------------------- 拨弹 ---------------------------------- */

/**
 * @brief 切换拨弹工作模式
 * @param mode 目标模式
 * @note  STOP 会以当前角度为目标，避免切换瞬间跳变
 */
void shoot_set_trigger_mode(shoot_trigger_mode_e mode);

/** 当前拨弹模式 */
shoot_trigger_mode_e shoot_get_trigger_mode(void);

/**
 * @brief 前进一步拨弹
 * @note  连发与反转模式下忽略请求；单发目标最多领先实际角度两发
 */
void shoot_trigger_once(void);

/**
 * @brief 发射机构故障位
 * @return SHOOT_FAULT_* 的按位或，0 表示正常
 */
uint8_t shoot_get_fault(void);

/**
 * @brief 摩擦轮实际状态查询
 * @return OFF/STARTING/READY/FAULT/UNKNOWN，用于发射许可独立否决
 */
shoot_fric_state_e shoot_get_friction_state(void);

/**
 * @brief 旧单板到位查询。双板模式不依赖此接口授权
 * @return 1 = 本地无故障且位置到位
 */
uint8_t shoot_get_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* __SHOOT_TASK_H__ */
