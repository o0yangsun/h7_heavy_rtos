/**
  ******************************************************************************
  * @file    board_role.h
  * @brief   板间链路：角色选择、总线分配、周期与超时配置
  ******************************************************************************
  */

#ifndef BOARD_ROLE_H
#define BOARD_ROLE_H

/******************************************
 * 1. 角色
 *****************************************/
/* BOARD_ROLE 由各板 CMake 目标单独传入，禁止在共享代码中默认选择某块板。 */
#define BOARD_ROLE_GIMBAL           1
#define BOARD_ROLE_CHASSIS          2

#ifndef BOARD_ROLE
#error "Missing BOARD_ROLE: build the Chassis or Gimbal firmware target"
#elif (BOARD_ROLE != BOARD_ROLE_GIMBAL) && (BOARD_ROLE != BOARD_ROLE_CHASSIS)
#error "BOARD_ROLE must be 1 (gimbal) or 2 (chassis)"
#endif

/******************************************
 * 2. 链路总开关
 *****************************************/
/* 0 = CAN3 仍按电机总线初始化，保持单板行为；
 * 1 = CAN3 交给板间链路，dj_motor 跳过其初始化并拒绝在 CAN3 上注册电机。
 * robot.h 已完成总线重映射（pitch/摩擦轮移到 CAN1），可以置 1。 */
#ifndef ENABLE_BOARD_LINK
#define ENABLE_BOARD_LINK           1
#endif

/* 上板发指令、下板发状态。两端必须同时打开，否则只剩单向。 */
#define BOARD_LINK_BUS              3U
#define BOARD_LINK_INSTANCE         FDCAN3

/* 协议版本，两端不一致时禁止下发使能 */
#define BD_PROTO_VERSION            0x10U

/* 注意：下板的 yaw_drive 与 trigger_drive 整体依赖本开关。关闭链路时
 * 这两个执行器一并失效，因为它们的目标值只来自 0x300。 */

/******************************************
 * 3. CAN3 FD 位时序
 *****************************************/
/* 仲裁段 1 Mbps，数据段 5 Mbps，均以 80 MHz 内核时钟反推。
 * 滑环误码偏高时按注释降档，改动后两端必须同步。 */
#define BD_NOM_PRESCALER            1U
#define BD_NOM_TS1                  59U
#define BD_NOM_TS2                  20U
#define BD_NOM_SJW                  20U
#define BD_DATA_PRESCALER           1U      /* 2U 时数据段降为 2.5 Mbps */
#define BD_DATA_TS1                 13U
#define BD_DATA_TS2                 2U
#define BD_DATA_SJW                 2U

/* 32 字节元素可容纳最大的 24 字节裁判帧 */
#define BD_RX_FIFO_ELMTS            8U
#define BD_TX_FIFO_ELMTS            8U
#define BD_MESSAGE_RAM_OFFSET       1024U   /* CAN1=0, CAN2=512, CAN3=1024 */

/******************************************
 * 4. 发送周期
 *****************************************/
#define BD_PERIOD_CMD_MS            1U      /* 0x300 底盘+云台指令 */
#define BD_PERIOD_STATUS_MS         1U      /* 0x310 底盘+yaw 状态 */
#define BD_PERIOD_GIM_ATT_MS        20U     /* 0x302 云台姿态 */
#define BD_PERIOD_CHS_ATT_MS        20U     /* 0x314 底盘姿态 */
#define BD_PERIOD_POWER_MS          20U     /* 0x311 功率/超电 */
#define BD_PERIOD_REFEREE_MS        50U     /* 0x312 裁判数据 */
#define BD_PERIOD_FAULT_MS          50U     /* 0x313 下板错误/在线 */
#define BD_PERIOD_HELLO_MS          100U    /* 0x303 握手/版本 */
#define BD_TASK_PERIOD_MS           1U

/******************************************
 * 5. 超时
 *****************************************/
#define BD_TIMEOUT_FAST_MS          50U     /* 0x300 / 0x310，50 帧 */
#define BD_TIMEOUT_SLOW_MS          500U    /* 功率、裁判、姿态等慢速帧 */

/* 时间同步不做跨板比对，只以本地收到时刻计算年龄，避免两板时基差异 */
#define BD_ALIVE_MAX_GAP            3U      /* 连续 3 帧 alive 不变才计为丢帧 */

/* bus-off 恢复间隔。对端未上电时单节点会反复 bus-off，
 * 不冷却会每毫秒 Stop/Start 一次，busoff 计数将失去诊断意义 */
#define BD_BUS_RETRY_MS             500U

/******************************************
 * 6. 台架调试
 *****************************************/
/* 1 = CAN3 内部自环，单块板即可验证编解码与超时逻辑 */
#ifndef ENABLE_BOARD_LINK_LOOPBACK
#define ENABLE_BOARD_LINK_LOOPBACK  0
#endif

/* 1 = 发送合成测试数据，不依赖 CmdTask / ChassisTask */
#ifndef ENABLE_BOARD_LINK_BENCH
#define ENABLE_BOARD_LINK_BENCH     0
#endif

#define BD_DIAG_PERIOD_MS           1000U

#endif /* BOARD_ROLE_H */
