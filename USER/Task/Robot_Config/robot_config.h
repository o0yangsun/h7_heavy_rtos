/**
  ******************************************************************************
  * @file    robot_config.h
  * @brief   功能模块与调试开关
  ******************************************************************************
  */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/******************************************
 * 1. 功能模块开关
 *****************************************/
#define ENABLE_IMU                      1   /* BMI088 + EKF */
#define ENABLE_INA226                   0   /* INA226 母线采样，需先在 CubeMX 启用 I2C1 */
#define ENABLE_SUPERCAP                 1   /* 超级电容，CAN2 */
#define ENABLE_SUPERCAP_BY_SW2          0   /* 0 = 超电常开；sw2 下档改作对接层 */
#define ENABLE_AUX_LAYER                1   /* 1 = sw2 下档为对接层（丝杆 + yaw 手动） */
#define ENABLE_FRICTION                 1   /* 三个摩擦轮，CAN3 */
#define ENABLE_TRIGGER                  1   /* 拨弹电机，CAN2 */
#define ENABLE_SHOOT_PROTECT            1   /* 发射机构过热降额与堵转监测 */
#define ENABLE_REFEREE                  1   /* 裁判系统，USART1 DMA 空闲中断 */
#define ENABLE_SPECIAL_ROD              1   /* 两个 2006 同步驱动丝杆，CAN2 */
#define ROD_OPENLOOP_TEST               0   /* 1 = 开环方波测试，确认转向后改回 0 */
#define ENABLE_TRANSMISSION             1   /* 小电脑链路总开关 */
#define TRANS_BACKEND_USB               1   /* 1：USB CDC，0：USART10 */
#define TRANS_RX_ENABLE                 1   /* 解析小电脑下行帧 */
#define TRANS_GIMBAL_MODE_REPORT        1U  /* 0x23 上报 gimbal_mode；视觉联调固定 1，接入云台状态后改映射 */
#define ENABLE_RC_DBUS                  1   /* UART5 接收 DBUS */
#define ENABLE_RC_DBUS_RX_INVERT        0   /* 0：外部反相，1：MCU 内部反相 */
#define ENABLE_WIRELESS                 0   /* USART10 接收无线帧，USB 链路下关闭 */

/******************************************
 * 2. 诊断打印（周期打印已移除，保留宏兼容）
 *****************************************/
#define ENABLE_DIAG_CMD                 0
#define ENABLE_DIAG_CHASSIS             0
#define ENABLE_DIAG_GIMBAL              0
#define ENABLE_DIAG_INS                 0
#define ENABLE_DIAG_MOTOR               0
#define ENABLE_DIAG_POWER               0
#define ENABLE_DIAG_REFEREE             0
#define ENABLE_DIAG_SPECIAL             0
#define ENABLE_DIAG_TRANSMISSION        0
#define ENABLE_DIAG_USART               0

/******************************************
 * 3. 台架与调试
 *****************************************/
#define ENABLE_CHASSIS_BENCH            0
#define CHASSIS_CMD_FROM_CMD_TASK       1   /* 1：指令来自 CmdTask，0：手动注入 */

#define GIMBAL_DEBUG_AXIS               0   /* 0：双轴，1：仅 yaw，2：仅 pitch */
#define ENABLE_GIMBAL_BENCH             0   /* 台架正弦摆动，调云台时置 1 */
#define ENABLE_GIMBAL_BY_SW1            1   /* 1 = sw1 上/下为锁头，中档保持相对角 */
#define ENABLE_PITCH_BY_WHEEL           1   /* 1 = sw2 非上档时 pitch 跟随拨轮 */
#define ENABLE_PITCH_OPENLOOP           1   /* 1 = pitch 开环电流，不使用任何反馈 */
#define ENABLE_FRICTION_BENCH           1   /* 摩擦轮台架：上电延时后定速转动 */
#define ENABLE_FRICTION_BY_SW1          1   /* 1 = sw1 上拨启动摩擦轮，其他档位停止 */

#define ENABLE_MOTOR_BENCH              0
#define ENABLE_MOTOR_LOOPBACK           0
#define ENABLE_MOTOR_CAN_TX_PROBE       0   /* 2：TX 引脚静态显性 */
#define ENABLE_MOTOR_TX_DISABLE         0
#define ENABLE_MOTOR_BUS_ID_PROBE       0
#define ENABLE_MOTOR_MINIMAL_TX         0
#define ENABLE_MOTOR_CAN1_MONITOR       1
#define ENABLE_MOTOR_CAN_SCAN           1

#define ENABLE_CAN_MONITOR              0   /* 只听模式，不发送、不应答 ACK */
#define ENABLE_RC_RAMP                  0   /* 遥控速度斜坡；改成输出软启动后不需要指令斜坡 */

#endif /* ROBOT_CONFIG_H */
