/**
  ******************************************************************************
  * @file    cmd_task.h
  * @brief   指令线程：把遥控器输入翻译成整车指令，键鼠输入仅缓存
  ******************************************************************************
  */

#ifndef __CMD_TASK_H__
#define __CMD_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    CMD_MODE_RELAX = 0,     /**< 失能 */
    CMD_MODE_RC,            /**< 遥控器正常行驶 */
    CMD_MODE_SPIN,          /**< 小陀螺 */
    CMD_MODE_PC,            /**< 上位机/键鼠控车，当前无切换路径 */
    CMD_MODE_AUTO           /**< 自动/视觉，当前无切换路径 */
} cmd_mode_e;

typedef struct
{
    float vx;               /**< mm/s，正 = 前进 */
    float vy;               /**< mm/s，正 = 左移 */
    float vw;               /**< rad/s，正 = 逆时针 */
    cmd_mode_e mode;
    uint8_t online;         /**< 1 = 指令有效 */
    uint8_t aux_layer;      /**< 0 = 关闭，非零为对接层，编码同 0x300 的 BD_AUX_* */
} cmd_chassis_t;

extern volatile cmd_chassis_t g_cmd_chassis;

typedef struct
{
    uint32_t loop_cnt;
    uint32_t rc_frames;     /**< 收到的遥控帧数 */
    uint32_t rc_lost;       /**< 掉线次数 */
    cmd_mode_e mode;
    uint32_t mode_change_cnt;
    uint8_t  sw1;           /**< 最近一次拨杆值 */
    uint8_t  sw2;
} cmd_diag_t;

extern volatile cmd_diag_t g_cmd_diag;

/** 键鼠输入，PC 控车预留 */
void cmd_set_keyboard(uint16_t key_code, int16_t mouse_x, int16_t mouse_y, int16_t mouse_z);

/**
 * @brief 超电使能请求
 * @return 1 = 请求超电工作（sw2 下档），0 = 请求停机
 * @note  ENABLE_SUPERCAP_BY_SW2 为 0 时恒返回 1
 */
uint8_t cmd_get_supercap_request(void);

/**
 * @brief 摩擦轮启动请求
 * @return 1 = 请求启动（sw1 上档，或 sw1 下档且 sw2 下档，sw2 非上档且遥控在线），0 = 停止
 * @note  ENABLE_FRICTION_BY_SW1 为 0 时恒返回 1
 */
uint8_t cmd_get_friction_request(void);

/**
 * @brief 云台锁头请求
 * @return 1 = 锁头档（sw1 上/下且遥控在线），0 = 中档
 * @note  ENABLE_GIMBAL_BY_SW1 为 0 时恒返回 1
 */
uint8_t cmd_get_gimbal_request(void);

/**
 * @brief 视觉自瞄模式请求
 * @return 1 = sw1 下档、sw2 非上档且遥控在线，0 = 其他
 */
uint8_t cmd_get_auto_aim_request(void);

/**
 * @brief pitch 出力请求
 * @return 1 = 允许 pitch 出力（sw2 非上档且遥控在线），0 = 松开
 * @note  ENABLE_PITCH_BY_WHEEL 为 0 时恒返回 0
 */
uint8_t cmd_get_pitch_request(void);

/**
 * @brief 遥控器左侧拨轮原始值
 * @return -1024 ~ 1023，带阻尼回中
 */
int16_t cmd_get_wheel(void);

/**
 * @brief 遥控器左摇杆竖直通道原始值
 * @return -660 ~ 660；对接层内返回 0，此时该通道归丝杆
 */
int16_t cmd_get_ch4(void);

/**
 * @brief 对接层状态
 * @return 1 = sw2 下档：底盘降速平移，左摇杆改控丝杆与 yaw
 */
uint8_t cmd_get_aux_layer(void);

/** 精细对接模式（sw1 中档 + sw2 下档，遥控在线） */
uint8_t cmd_is_fine_docking(void);

/**
 * @brief 丝杆点动命令
 * @return -660 ~ 660，仅对接层内有效，层外返回 0
 */
int16_t cmd_get_rod_cmd(void);

/**
 * @brief yaw 手动角速度
 * @return °/s，仅对接层内有效，层外返回 0
 */
float cmd_get_yaw_manual_dps(void);

/** 下游读取接口，拷贝一份返回 */
void cmd_get_chassis(cmd_chassis_t *out);

/**
 * @brief 遥控是否在线（帧未超时）
 * @return 1 = 在线，0 = 掉线
 * @note  与 cmd_get_chassis() 的 online 不同：本值不随 sw2 档位变化，
 *        用于开火等"只关心遥控是否还在"的判断
 */
uint8_t cmd_rc_online(void);

/**
 * @brief 取一次"重取 yaw 基准"请求
 * @return 1 = 本次收到请求（已清零），0 = 无请求
 * @note  sw2 在 CMD_YAW_RECENTER_GAP_MS 内快速上拨两次即触发，
 *        用于比赛中不动电重新对齐绝对方位。消费后自动清零。
 */
uint8_t cmd_take_yaw_recenter(void);

/**
 * @brief 取一次精细对接 yaw 锁定事件
 * @return 1 = 本次刚进入锁定（已清零），0 = 无
 */
uint8_t cmd_take_yaw_lock_event(void);

/** 精细对接 yaw 是否处于锁定状态，1 = 锁定 */
uint8_t cmd_get_yaw_locked(void);

#ifdef __cplusplus
}
#endif

#endif /* __CMD_TASK_H__ */
