/**
  ******************************************************************************
  * @file    robot_config.h
  * @brief   功能模块与调试开关
  ******************************************************************************
  */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "board_role.h"

/******************************************
 * 1. 功能模块开关
 *****************************************/
#define ENABLE_IMU                      1   /* BMI088 + EKF */
#define ENABLE_INA226                   0   /* INA226 母线采样，需先在 CubeMX 启用 I2C1 */
#define ENABLE_SUPERCAP_BY_SW2          1   /* 1 = sw2 中/下档启用超电，上档（整车失能）关闭 */
#define ENABLE_AUX_LAYER                1   /* 1 = sw2 下档为对接层（丝杆 + yaw 手动） */
#define ENABLE_TRIGGER                  0   /* 拨弹由下板 trigger_drive 独占，shoot_task 只保留摩擦轮 */
#define ENABLE_TRIGGER_JAM_RETRY        0   /* 0 = 卡弹后只报故障不反转退弹，退弹逻辑尚未调好 */
#define ENABLE_SHOOT_PROTECT            1   /* 发射机构过热降额与堵转监测 */
#define TRANS_BACKEND_USB               1   /* 1：USB CDC，0：USART10 */
#define TRANS_RX_ENABLE                 1   /* 解析小电脑下行帧 */
#define TRANS_GIMBAL_MODE_REPORT        0U  /* 0x23 gimbal_mode 初始值，运行时由云台任务更新 */
#define ENABLE_RC_DBUS                  1   /* UART5 接收 DBUS */
#define ENABLE_RC_DBUS_RX_INVERT        0   /* 0：外部反相，1：MCU 内部反相 */
#define ENABLE_WIRELESS                 0   /* USART10 接收无线帧，USB 链路下关闭 */

/* 以下按角色裁剪：每块板只编译自己真正用到的模块 */
#if (BOARD_ROLE == BOARD_ROLE_GIMBAL)
#define ENABLE_SUPERCAP                 0   /* 超电在下板 */
#define ENABLE_FRICTION                 1   /* 三个摩擦轮，CAN1 */
#define ENABLE_REFEREE                  0   /* 裁判串口在下板 */
#define ENABLE_TRANSMISSION             1   /* 小电脑 USB 链路 */
#define ENABLE_SPECIAL_ROD              1   /* 两个 2006 同步驱动丝杆，CAN2 */
#else
#define ENABLE_SUPERCAP                 1   /* 超级电容，CAN2 */
#define ENABLE_FRICTION                 0   /* 摩擦轮在上板 */
#define ENABLE_REFEREE                  1   /* 裁判系统，USART1 DMA 空闲中断 */
#define ENABLE_TRANSMISSION             0   /* 小电脑在上板 */
#define ENABLE_SPECIAL_ROD              0   /* 丝杆在上板 CAN2 */
#endif

#define ROD_OPENLOOP_TEST               0   /* 1 = 开环方波测试，确认转向后改回 0 */

/******************************************
 * 2. 诊断打印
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
#define ENABLE_DIAG_BOARD_LINK          0

/******************************************
 * 3. 台架与调试
 *****************************************/
#define ENABLE_CHASSIS_BENCH            0
#define CHASSIS_CMD_FROM_CMD_TASK       1   /* 1：指令来自 CmdTask，0：手动注入 */
#define ENABLE_CHS_YAW_HOLD             1   /* 1：对接层用底盘 IMU yaw 角速度闭环压住慢速漂移 */

#define GIMBAL_DEBUG_AXIS               0   /* 0：双轴，1：仅 yaw，2：仅 pitch */
#define ENABLE_GIMBAL_BENCH             0   /* 台架正弦摆动，调云台时置 1 */
#define ENABLE_GIMBAL_BY_SW1            1   /* 1 = sw1 上档锁头，下档自瞄，中档相对保持，均由上板 IMU 外环保持 */
#define ENABLE_PITCH_BY_WHEEL           1   /* 1 = sw2 非上档时 pitch 拨轮积分目标角 */
#define ENABLE_PITCH_OPENLOOP           0   /* 1 = pitch 走开环电流，仅台架/故障回退，不参与角度与视觉模式 */
#define ENABLE_FRICTION_BENCH           0   /* 摩擦轮台架：上电延时后定速转动，上车必须为 0 */
#define ENABLE_FRICTION_BY_SW1          1   /* 1 = sw1 上档或 sw1 下档且 sw2 下档启动摩擦轮 */
/* 1 = 拨弹授权要求摩擦轮实际状态 READY；摩擦轮未接入时置 0 */
#define FIRE_REQUIRE_FRICTION           0

#define ENABLE_MOTOR_BENCH              0
#define ENABLE_MOTOR_LOOPBACK           0
#define ENABLE_MOTOR_CAN_TX_PROBE       0   /* 2：TX 引脚静态显性 */
#define ENABLE_MOTOR_TX_DISABLE         0
#define ENABLE_MOTOR_BUS_ID_PROBE       0
#define ENABLE_MOTOR_MINIMAL_TX         0
/* 台架诊断：接真实电调时必须关闭。
 * CAN_SCAN 会在启动时切换 CAN1 波特率并发送 0x123，畸形帧会让 C620 帧错误
 * 计数飙升甚至锁死；同时把启动后的正常控制延后约 2.2 s。 */
#define ENABLE_MOTOR_CAN1_MONITOR       0
#define ENABLE_MOTOR_CAN_SCAN           0

#define ENABLE_CAN_MONITOR              0   /* 只听模式，不发送、不应答 ACK */
#define ENABLE_RC_RAMP                  0   /* 遥控速度斜坡；改成输出软启动后不需要指令斜坡 */

#endif /* ROBOT_CONFIG_H */
