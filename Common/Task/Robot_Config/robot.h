/**
  ******************************************************************************
  * @file    robot.h
  * @brief   整车参数配置：CAN 分配、机械参数和控制参数
  ******************************************************************************
  */

#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>

/* ------------------------------ 串口分配 ---------------------------------- */
/* UART5   100000 8E1  DBUS 遥控
 * UART7   115200      日志
 * USART10 115200      无线链路
 * USART1  115200      裁判系统，CubeMX 初始化为舵机总线 921600，referee_uart_start 改为 115200 */
#define REFEREE_UART_INSTANCE       USART1
#define REFEREE_UART_HANDLE         huart1
#define REFEREE_UART_BAUDRATE       115200U
#define REFEREE_RX_BUF_SIZE         256U

/* ------------------------------ CAN 总线分配 ------------------------------ */
/* 上下板共用同一套编号，各板只使用自己那份设备：
 * CAN1：上板 = 3 摩擦轮 + pitch；下板 = 4 麦轮
 * CAN2：上板 = 特化机构丝杆（双 M2006）；下板 = 超电 + 拨弹 + yaw
 * CAN3：上下板 = 板间链路，不属于电机总线
 *
 * 注意：ROD_CAN_BUS 取 CAN_SPECIAL，即上板 CAN2。下板不使用该宏。 */
#define CAN_CHASSIS                 1U
#define CAN_FRICTION                1U
#define CAN_PITCH                   1U
#define CAN_YAW                     2U
#define CAN_TRIGGER                 2U
#define CAN_SPECIAL                 2U
#define CAN_SUPERCAP                2U

/* -------------------------------- 底盘参数 -------------------------------- */
#define CHS_WHEEL_NUM               4U
#define CHS_WHEEL_PERIMETER         478.0f      /* mm */
#define CHS_LENGTH_A                238.0f      /* mm，底盘长的一半 */
#define CHS_LENGTH_B                233.0f      /* mm，底盘宽的一半 */
#define CHS_GEAR_RATIO              (1.0f / 19.0f)
#define CHS_WHEEL_TYPE              1           /* 0：45 度全向轮，1：麦轮 */

/* 数组下标与电机 ID 一一对应：ID1 左前、ID2 右前、ID3 右后、ID4 左后 */
#define CHS_IDX_FL                  0U          /* ID1 左前 */
#define CHS_IDX_FR                  1U          /* ID2 右前 */
#define CHS_IDX_RR                  2U          /* ID3 右后 */
#define CHS_IDX_RL                  3U          /* ID4 左后 */

#define CHS_WHEEL_ID_FL             1U
#define CHS_WHEEL_ID_FR             2U
#define CHS_WHEEL_ID_RR             3U
#define CHS_WHEEL_ID_RL             4U

/* 单轮目标转速上限，逆解后四轮等比缩放，正解与限幅都用它。
 * M3508 空载 9400，取 7000 保留速度环调节余量；再高则满杆时 PID 长期饱和。 */
#define CHS_MAX_WHEEL_RPM           7000.0f

/* 单轮配置：电机 ID、安装方向、运动学系数
 * sign   安装方向修正，同时作用于速度反馈和电流输出
 * kx/ky/kw  vx/vy/vw 对该轮转速的贡献，kw 已含逐轮自转修正 */
typedef struct
{
    uint8_t id;
    float   sign;
    float   kx;
    float   ky;
    float   kw;
} chs_wheel_cfg_t;

/* 顺序 ID1~ID4：左前、右前、右后、左后。
 * ID1/ID2 装反取 -1；ID2/ID4 纯自转方向与期望相反，kw 相应取 -1。
 * 改了任意一行都要重新确认前进、平移、自转三个方向。 */
#define CHS_WHEEL_CFG                                                       \
{                                                                           \
    {CHS_WHEEL_ID_FL, -1.0f, +1.0f, -1.0f, -1.0f},  /* ID1 左前 */          \
    {CHS_WHEEL_ID_FR, -1.0f, +1.0f, +1.0f, -1.0f},  /* ID2 右前 */          \
    {CHS_WHEEL_ID_RR, +1.0f, +1.0f, -1.0f, +1.0f},  /* ID3 右后 */          \
    {CHS_WHEEL_ID_RL, +1.0f, +1.0f, +1.0f, +1.0f},  /* ID4 左后 */          \
}

#define CHS_MAX_VX                  5000.0f     /* mm/s */
#define CHS_MAX_VY                  5000.0f     /* mm/s */
#define CHS_MAX_VW                  8.0f        /* rad/s */

/* 底盘速度环 */
#define CHS_SPEED_KP                3.0f
#define CHS_SPEED_KI                2.0f
/* 微分增益不宜过大：1 ms 周期下 Kd/dt = 1000*Kd，会把转速噪声放大成电流抖动 */
#define CHS_SPEED_KD                0.02f
#define CHS_SPEED_D_LPF_RC          0.005f      /* 微分一阶低通时间常数，秒 */
#define CHS_SPEED_MAX               16384.0f
/* 静摩擦补偿：有目标时输出的最小幅值，低于此值车轮启不动 */
#define CHS_SPEED_MIN_OUT           600.0f
/* 低于该转速视为堵转，才施加最小输出补偿 */
#define CHS_SPEED_STATIC_RPM        30.0f
/* 精细对接：C620 转矩电流前馈 + 轮速 PID，电流均为 CAN 原始单位。 */
#define CHS_DOCK_FF_X               2050.0f     /* 左右，按实测稳定横移的电流估计 */
#define CHS_DOCK_FF_Y               600.0f      /* 前后，较低滚阻 */
#define CHS_DOCK_FF_START_X         650.0f      /* 横移起步附加值，随实际转速退出 */
#define CHS_DOCK_FF_START_Y         250.0f
#define CHS_DOCK_FF_STEP            16.0f       /* 每 1 ms 最大前馈增量 */
#define CHS_DOCK_FULL_REF_RPM       30.0f       /* 极低目标转速下按比例降低前馈 */
#define CHS_DOCK_FADE_RPM           90.0f       /* 起步附加值退出转速上限 */
#define CHS_DOCK_SPEED_I_MAX        1100.0f     /* 积分只修正剩余负载 */
#define CHS_DOCK_DRIVE_MAX          4400.0f     /* 单轮同向驱动上限，不限制反向制动 */
#define CHS_DOCK_SYNC_DEAD_RPM      25.0f       /* 横移单轮领先量死区 */
#define CHS_DOCK_SYNC_KP            10.0f       /* 每 rpm 领先量减小的电流 */
#define CHS_DOCK_YAW_STOP           0.13963f    /* 横移偏航约 8° 停止，摇杆回中解除 */
#define CHS_DOCK_HEADING_KP         1.2f        /* IMU 相对航向误差 rad -> rad/s */
#define CHS_DOCK_HEADING_DEAD       0.01745f    /* 约 1 度 */
#define CHS_DOCK_RATE_KP            0.6f        /* 陀螺仪角速度阻尼 */
#define CHS_DOCK_YAW_RATIO          0.10f       /* 自转贡献至多为平移合速度的 10% */
#define CHS_DOCK_YAW_MAX            0.04f       /* 修正角速度绝对上限 rad/s */
/* 电刹模式下转速低于此值即认为静止，清积分避免噪声累积 */
#define CHS_LOCK_IDLE_RPM           3.0f
/* 对接层 yaw 角速度闭环：用底盘 IMU gyro_z 压住慢速起步的漂移 */
#define CHS_YAW_HOLD_SIGN           (-1.0f)  /* 修正方向：实测 vw 负向使 gyro_z 正向 */
#define CHS_YAW_HOLD_KP             1.0f    /* 角速度误差 -> vw 修正增益 */
#define CHS_YAW_HOLD_KI             0.5f    /* 积分增益，消除恒定扰动 */
#define CHS_YAW_HOLD_IMAX           0.5f    /* 积分限幅 rad/s */
#define CHS_YAW_HOLD_VW_MAX         0.3f    /* 修正 vw 上限 rad/s */
#define CHS_YAW_HOLD_DEADZONE       0.02f   /* 角速度死区 rad/s（约 1.1°/s），死区内不纠正 */
/* 对接层航向基准保持：进层静置抓基准，之后把偏角拉回 */
#define CHS_HEAD_HOLD_SETTLE_MS     2500U   /* 抓基准前静置时长 */
#define CHS_HEAD_HOLD_STILL_RAD_S   0.052f  /* 抓基准静止角速度门限 rad/s（约 3°/s） */
#define CHS_HEAD_HOLD_KP            2.0f    /* 航向误差 -> vw 增益 */
#define CHS_HEAD_HOLD_KI            0.5f    /* 航向积分，消除恒定扰动 */
#define CHS_HEAD_HOLD_IMAX          0.5f    /* 航向积分限幅 rad/s */
#define CHS_HEAD_HOLD_MAX           0.5f    /* 航向修正 vw 上限 rad/s */
#define CHS_HEAD_HOLD_DEADZONE      0.035f  /* 航向死区 rad（约 2°），死区内不纠正避免静摩擦极限环 */

/* 底盘台架测试 */
#define CHS_BENCH_WHEEL_RPM         800.0f
#define CHS_BENCH_STAGE_MS          3000U
#define CHS_BENCH_START_DELAY_MS    5000U

/* -------------------------------- 云台参数 -------------------------------- */
/* 云台角度反馈源：1 = 使用上板 IMU 的 yaw/pitch；pitch 速度内环使用编码器转速。
 * IMU 无效时角度闭环停止出力。 */
#define GIM_USE_IMU_FEEDBACK        1
/* 机械中位对应的上板 IMU pitch 读数（°），装好 IMU 后标定 */
#define GIM_PITCH_IMU_ZERO_DEG      1.6433f

#define GIM_YAW_BUS                 CAN_YAW
#define GIM_YAW_ID                  3U          /* GM6020 直驱，反馈帧 0x207 */
#define GIM_PITCH_BUS               CAN_PITCH
#define GIM_PITCH_ID                5U          /* M3508 经 C620，反馈帧 0x205 */
/* M3508 直驱丝杆，丝杆带动俯仰轴：实测俯仰 1° 对应转子约 421° */
#define GIM_PITCH_GEAR_RATIO        421.0f

/* 固定中位：0 = 上电取第一帧反馈作为中位；1 = 使用下面的常量。
 * 注意本开关是两轴共用的，打开会同时影响 pitch，切换前需一并标定 pitch。 */
#define GIM_USE_FIXED_CENTER        0
/* 云台摆正时 GM6020 编码器读数 7506（0~8191）。
 * yaw 外环用上板 IMU 的绝对方位，本值暂不参与控制；
 * 若把 yaw 反馈切回编码器，需同时打开 GIM_USE_FIXED_CENTER。 */
#define GIM_YAW_CENTER_ECD          7506U
#define GIM_PITCH_CENTER_ECD        0U
/* 云台朝车头时的 yaw 逻辑角记录（°，0x23 反馈），仅作调试对照，不参与控制 */
#define GIM_YAW_FORWARD_DEG         (-175.0f)

/* yaw 方位基准的取点条件：上电或重取时必须静止这么久才认 */
#define YAW_CENTER_SETTLE_MS        800U    /* 静止持续时间 */
#define YAW_CENTER_GYRO_MAX_DPS     20.0f   /* 判定静止的角速度门限，°/s */
#define YAW_CENTER_JUMP_DEG         180.0f  /* 单帧跳变超过此值视为 EKF 复位 */
#define GIM_IMU_RECOVER_CAPTURE_MS  250U    /* IMU 短暂失效恢复后不重取目标，连续失效超过此时长才重取 */

/* sw2 快速上-下拨两次重取 yaw 基准：两次上跳沿的最大间隔 */
#define CMD_YAW_RECENTER_GAP_MS     800U

#define GIM_YAW_SIGN                (+1.0f)
#define GIM_PITCH_SIGN              (-1.0f)

/* 方位误差符号。GM6020 负向转速使上板 IMU 的 yaw 增大，
 * 若直接用 (IMU - 基准) 作误差，角度环构成正反馈。
 * 必须与 GIM_YAW_SIGN 分开：后者作用于下板速度环，反向后内环失稳。 */
#define GIM_YAW_HEADING_SIGN        (-1.0f)

#define GIM_PITCH_MIN_DEG           (-13.0f)   /* 俯角软限位，机械设计最大俯角 -15° */
#define GIM_PITCH_MAX_DEG           (23.0f)    /* 仰角软限位，机械设计最大仰角 +25° */

#define GIM_HOME_TIME_MS            1500U
#define GIM_HOME_RATE_DPS           90.0f
#define GIM_HOME_TOL_DEG            0.5f
#define GIM_ECD_PER_DEG             (8192.0f / 360.0f)

/* yaw 串级参数 */
#define YAW_ANGLE_KP                18.0f
#define YAW_ANGLE_KD                0.8f        /* 角速度阻尼，抑制内外环延迟引起的过冲振荡 */
#define YAW_SPIN_ANGLE_KP           22.0f       /* 旋转靶(小陀螺)模式 yaw 外环比例 */
#define YAW_SPIN_ANGLE_KD           0.6f        /* 旋转靶模式 yaw 角速度阻尼 */
#define YAW_ANGLE_MAX               250.0f      /* 外环输出上限，°/s */
/* 速度环刚度。外环在上板、内环在下板，跨板延迟限制可用增益。 */
#define YAW_SPEED_KP                600.0f
/* 积分时间常数 TI = KP/KI = 0.2 s；小速度误差下建立保持力矩，消除静摩擦残留角度误差 */
#define YAW_SPEED_KI                3000.0f
/* 速度反馈低通系数（1 kHz 下 τ≈1/α 毫秒），抑制上板 IMU 角速度噪声被 KP 放大 */
#define YAW_SPEED_LPF_ALPHA         0.15f
#define YAW_SPEED_REV_RESET_DPS     5.0f    /* 目标角速度换向清积分门限，°/s */
#define YAW_SPEED_ILIM              18000.0f    /* 不低于保持输出上限，否则静止时总力矩提前封顶，静摩擦区残留角度偏差 */
#define YAW_MAX_VOLT                20000.0f    /* 速度环 PID 自身限幅，GM6020 满量程 ±25000 */
/* yaw 力矩天花板。静止保持出力约 3000，上限决定顶推时的最大保持力矩。 */
#define GIM_YAW_HOLD_MAX_OUT        16000.0f
#define GIM_YAW_MANUAL_MAX_OUT      16000.0f

/* pitch 速度内环：M3508 直驱丝杆，编码器转子转速闭环，输出电流 ±16384。
 * 角度外环由 IMU 闭合，外环输出 °/s 按传动比换算到转子 rpm。
 * 421:1 下 PITCH_OVERSPEED_RPM=1500 对应俯仰约 21°/s，外环上限留余量。 */
#define PITCH_ANGLE_KP              10.0f
#define PITCH_ANGLE_MAX             15.0f
#define PITCH_REF_ACC_DPS2          500.0f      /* 俯仰速度参考加速度限幅，°/s²；高于目标轨迹加速度，避免二次限加速造成制动滞后 */
/* pitch 目标轨迹缓冲：按梯形速度规划跟随目标命令，避免目标跳变直接给到外环 */
#define PITCH_TARGET_MAX_DPS        13.0f
#define PITCH_TARGET_ACC_DPS2       100.0f      /* 俯仰目标轨迹加速度限幅，°/s² */
#define PITCH_SPEED_KP              6.0f
#define PITCH_SPEED_KI              2.0f
#define PITCH_SPEED_ILIM            8000.0f
#define PITCH_MAX_OUT               16384.0f     /* 3508 电流量程 */
/* 速度反馈一阶低通系数（1 kHz 调用）：rpm_lpf += alpha * (rpm - rpm_lpf)，
 * 抑制编码器转速量化噪声被 KP 放大，时间常数约 1/(alpha*1000) s */
#define PITCH_SPEED_LPF_ALPHA       0.15f
#define PITCH_GRAVITY_FF            0.0f

/* 拨轮积分 pitch 目标角：满偏对应的目标角变化速率（°/s）。
 * DR16 拨轮实测输出 -660~660，与摇杆同量程。
 * 取 3°/s 贴合旧开环 200 rpm 转子对应的俯仰速率（约 2.85°/s）。 */
#define PITCH_WHEEL_MAX_DPS         3.0f
#define PITCH_WHEEL_RAW_MAX         660.0f
#define PITCH_WHEEL_DEADBAND        60      /* 拨轮回中抖动可达数十，死区取大一些 */

/* 开环电流：拨轮满偏对应的电流占空，无反馈，转速由负载决定。
 * 满量程 16384 对应 20 A，4000 约 4.9 A。 */
#define PITCH_OPENLOOP_CURRENT      4000.0f

/* 开环限速：静摩擦被突破后负载骤降，小电流也能把电机推到数千 rpm。
 * 达到阈值的 DERATE 比例后开始线性降流，到阈值时降到 0。 */
#define PITCH_OPENLOOP_MAX_RPM      200.0f
#define PITCH_OPENLOOP_DERATE       0.6f

/* 回中阻尼刹车：拨轮回中时按转速反向出力，抵抗外力转动。
 * 增益远低于速度环，避免转速反馈量化噪声被放大成自激。 */
#define PITCH_BRAKE_KP              25.0f
#define PITCH_BRAKE_RPM_MIN         5.0f
#define PITCH_BRAKE_MAX             3000.0f

/* -------------------------------- 遥控参数 -------------------------------- */
#define CMD_PERIOD_MS               1U
#define CMD_RC_TIMEOUT_MS           500U

#define RC_MAX_VALUE                660.0f

/* 右摇杆负责平移，左水平负责自转；方向与实际相反时改 CMD_RC_SIGN_* */
#define CMD_RC_CH_VX                0           /* rc.ch1：右摇杆水平，左右移动 */
#define CMD_RC_CH_VY                1           /* rc.ch2：右摇杆竖直，前后移动 */
#define CMD_RC_CH_VW                2           /* rc.ch3：左摇杆水平，自转 */
#define CMD_RC_SIGN_VX              (-1.0f)     /* 右水平 */
#define CMD_RC_SIGN_VY              (+1.0f)     /* 右竖直，前推为正 */
#define CMD_RC_SIGN_VW              (+1.0f)     /* 左水平 */

#define CMD_RC_RATIO_X              0.5f
#define CMD_RC_RATIO_Y              0.8f
#define CMD_RC_RATIO_R              0.85f
#define CMD_MAX_VX                  5000.0f     /* mm/s */
#define CMD_MAX_VY                  5000.0f     /* mm/s */
#define CMD_MAX_VR                  8.0f        /* rad/s */
#define CMD_SPIN_VW                 3.0f        /* rad/s */
#define CMD_RC_ACC_XY               2.0f        /* mm/s per ms */
#define CMD_RC_ACC_W                0.005f      /* rad/s per ms */

/* -------------------------------- 对接层参数 ------------------------------ */
/* sw2 下档且 sw1 非下档：底盘降速平移，左摇杆改控丝杆（竖直）与 yaw（水平） */
/* sw1 上 + sw2 下沿用普通摇杆比例 */
#define CMD_AUX_MAX_VX              1000.0f     /* 左右速度基数 mm/s */
#define CMD_AUX_MAX_VY              1000.0f     /* 前后速度基数 mm/s */

/* sw1 中 + sw2 下精细对接，独立于普通驾驶比例和 ENABLE_RC_RAMP */
#define CMD_DOCK_MAX_SPEED          200.0f      /* 平移合速度上限 mm/s */
#define CMD_DOCK_DEADBAND           20.0f       /* 右摇杆每轴死区，满量程 660 */
#define CMD_DOCK_EXPO               0.5f        /* 0 为线性，1 为纯二次 */
#define CMD_DOCK_ACC_XY             1.0f        /* 合速度提速步长 mm/s，每 1 ms */
/* 精细对接 yaw 锁定：左右摇杆内八保持 3s 切换 */
#define CMD_DOCK_YAW_LOCK_EARLY     300         /* 内八提前抑制门限，先冻结对接输出 */
#define CMD_DOCK_YAW_LOCK_THRESHOLD 520         /* 内八四通道满偏门限，满量程 660 */
#define CMD_DOCK_YAW_LOCK_CENTER    150         /* 四通道回中门限，解除手势输出抑制 */
#define CMD_DOCK_YAW_LOCK_MS        3000U
#define CMD_DOCK_YAW_CONFIRM_MS     100U        /* 精细对接 yaw 摇杆起始确认时间 */
#define CMD_DOCK_YAW_BEEP_HZ        2000U
#define CMD_DOCK_YAW_BEEP_ON_MS     60U
#define CMD_DOCK_YAW_BEEP_GAP_MS    60U
#define CMD_DOCK_UNLOCK_BEEP_ON_MS  120U
#define CMD_DOCK_PITCH_BASE_DEG     9.46f       /* 精细对接进入时 pitch 基准角，抬头为正 */
#define CMD_DOCK_PITCH_TRIM_DEG     5.0f        /* 精细对接拨轮相对基准的微调范围 */
/* yaw 手动满偏角速度，取旧速度环实车满偏约 70 °/s 的手感。 */
#define CMD_AUX_YAW_MAX_DPS         70.0f
#define CMD_AUX_YAW_DEADBAND        40          /* yaw 手动死区 */
#define CMD_AUX_ROD_DEADBAND        60          /* 丝杆死区 */

/* 起步软启动：指令零延时，只限制起步阶段的电流上限。
 * 目标从 0 变为非 0 后 CHS_LAUNCH_MS 内，输出上限从 RATIO 线性放开到 100% */
#define CHS_LAUNCH_MS               120U
#define CHS_LAUNCH_RATIO            0.55f

/* 输出斜率限制：每 1ms 电流指令最大变化量（满量程 16384，400 约 41ms 爬满）。
 * 只压电流阶跃，不改变目标速度与稳态，起步冲击被摊平 */
#define CHS_OUT_SLEW                400.0f

/* 3508 功率模型（raw 单位，取自开源舵轮步兵参数）
 * P = Kt·I·ω + k1·ω² + k2·I² + C
 *   I 为 PID 输出原始值（±16384），ω 为转子转速 rpm */
#define CHS_PWR_KT_RAW              1.575e-06f      /* 机械功率系数，按本车高速点标定 */
#define CHS_PWR_K1                  1.453e-07f      /* 铁损/摩擦系数 */
#define CHS_PWR_K2                  1.23e-07f       /* 铜损系数 */
#define CHS_PWR_C                   1.4f            /* 单电机静态损耗 W，待机实测标定 */

/* -------------------------------- 功率参数 -------------------------------- */
#define POWER_PERIOD_MS             10U
#define POWER_LIMIT_W               47.0f       /* 裁判离线时的回落上限；比较对象是电池侧 Pbat */
#define SUPERCAP_BUDGET_W           47.0f       /* 下发给超电板的电池侧功率预算 W，板端目标 = 45W */
#define POWER_BUFFER_MAX_J          60.0f
/* 功率一阶低通系数：超电上报的 Pbat+Pcap 在充放电切换时会跳变，
 * 10ms 周期下 alpha=0.1 约等于 100ms 时间常数 */
#define POWER_LPF_ALPHA             0.1f

/* -------------------------------- 姿态参数 -------------------------------- */
#define INS_PERIOD_MS               1U

/* IMU 安装矩阵：机体坐标 x 前、y 左、z 上，把芯片坐标旋转到机体坐标。
 * 默认按芯片与机体同向贴装取单位阵，换装或贴反时按实际方向改写。 */
#define INS_MOUNT_MATRIX                    \
{                                           \
    {+1.0f,  0.0f,  0.0f},                  \
    { 0.0f, +1.0f,  0.0f},                  \
    { 0.0f,  0.0f, +1.0f},                  \
}

/* EKF 参数，与 hero 工程一致 */
#define INS_EKF_Q1                  10.0f       /* 四元数过程噪声 */
#define INS_EKF_Q2                  0.1f        /* 零偏过程噪声，跟踪温度引起的零偏变化 */
#define INS_EKF_R                   1000000.0f  /* 加速度量测噪声 */
#define INS_EKF_LAMBDA              1.0f        /* 渐消因子 */
#define INS_EKF_ACC_LPF             0.0f        /* 加速度低通时间常数，秒 */

/* IMU 加热丝：TIM3_CH4 (PB1)，目标温度为 BMI088 的最佳工作点 */
#define IMU_HEAT_TARGET_C           40.0f       /* 目标温度 ℃ */
#define IMU_HEAT_HYST_C             0.5f        /* 超过目标温度该值后停止加热，℃ */
#define IMU_HEAT_KP                 0.5f        /* 误差 1℃ 对应 0.5% 占空比 */
#define IMU_HEAT_KI                 0.05f       /* 积分增益 %/(℃·s) */
#define IMU_HEAT_DUTY_MAX           3.0f        /* 占空比上限 %，限制发热功率 */
#define IMU_HEAT_DT_S               0.1f       /* 调用周期，秒 */
#define IMU_HEAT_VALID_MIN_C        5.0f        /* 低于此温度视为读数无效 */
#define IMU_HEAT_PERIOD_MS          100U        /* 温控更新周期 */

/* -------------------------------- 裁判参数 -------------------------------- */
#define REFEREE_PERIOD_MS           10U

/* -------------------------------- 传输参数 -------------------------------- */
#define TRANS_TASK_PERIOD_MS            1U
#define TRANS_GIMBAL_FB_PERIOD_MS       5U       /* 0x23，200Hz；小电脑超时 150 ms */
#define TRANS_SHOOT_STATUS_PERIOD_MS    50U      /* 0x24，小电脑超时 200 ms */
#define TRANS_RX_TIMEOUT_MS             150U     /* 下行帧失效时间，与 PC vision_timeout 对齐 */
#define TRANS_RX_DRAIN_MAX              128U     /* 单圈最多处理的字节数 */
#define TRANS_RX_RING_SIZE              512U     /* USB 接收环形缓冲，必须是 2 的幂 */

#define TRANS_YAW_VEL_LIMIT_DPS         720.0f   /* 小电脑侧限幅 */
#define TRANS_YAW_ACC_LIMIT_DPS2        20000.0f
#define TRANS_PITCH_LIMIT_DEG           60.0f
#define TRANS_YAW_ACC_LPF_ALPHA         0.2f

/* 视觉自瞄控制参数 */
#define VISION_YAW_MAX_DPS              250.0f   /* 视觉 yaw 参考角速度限幅 */
#define VISION_YAW_VEL_FF_GAIN          1.0f     /* 0x22 yaw 角速度前馈增益 */
#define VISION_YAW_ACC_FF_GAIN_S        0.08f    /* 0x22 yaw 角加速度前馈等效超前时间 */
#define VISION_YAW_TARGET_JUMP_DEG      300.0f   /* 单帧目标与当前反馈偏差上限 */
#define VISION_YAW_FF_JUMP_DEG          5.0f     /* 单帧目标跳变超过此值视为装甲板切换，前馈清零 */
#define VISION_YAW_FF_VEL_ERR_DPS       100.0f   /* 前馈角速度与目标差分变化率不一致门限 */

/* ------------------------------ 特殊机构参数 ------------------------------ */
#define SPECIAL_PERIOD_MS           20U
/* CAN2 上两个 M2006 + C610：拨码 ID4/ID3，走 0x200 帧槽 3/2，反馈 0x204/0x203。
 * 上板 CAN2 只挂这两台，无其他节点。 */
#define ROD_CAN_BUS                 CAN_SPECIAL
#define ROD_ID_MASTER               4U      /* 实测拨码 ID4，反馈 0x204 */
#define ROD_ID_SLAVE                3U      /* 第二台拨码 ID3，反馈 0x203 */
#define ROD_MOTOR_NUM               2U      /* 已接入的电机数量 */
#define ROD_GEAR_RATIO              36.0f
/* 输出方向修正，只作用于电流输出，不参与反馈换算。
 * 开环实测正电流对应正转速，两机同向安装，均取 +1 */
#define ROD_SIGN_MASTER             (+1.0f)
#define ROD_SIGN_SLAVE              (+1.0f)
/* 遥控满偏对应的输出轴转速，正为伸出 */
#define ROD_CMD_MAX                 660.0f
#define ROD_MAX_OUT_RPM             240.0f
/* 速度环：输入转子 rpm，输出电流 */
#define ROD_SPEED_KP                8.0f        /* 调试值，先保证不发散 */
#define ROD_SPEED_KI                0.0f
#define ROD_SPEED_ILIM              6000.0f
#define ROD_CURRENT_MAX             10000.0f
/* 两电机角度差保护：先标定联动方向再打开，阈值按实测放宽 */
#define ROD_ANGLE_DIFF_ENABLE       0
#define ROD_ANGLE_DIFF_MAX          30.0f
/* 堵转：电流大且转子转速低持续该时间则停机 */
#define ROD_STALL_CURRENT           7000.0f
#define ROD_STALL_RPM               200.0f
#define ROD_STALL_MS                200U
/* 目标斜坡，避免点动瞬间电流突变 */
#define ROD_ACC_RPM_PER_MS          2.0f
/* 开环测试电流，正负各保持 2 s */
#define ROD_TEST_CURRENT            1500.0f

/* ---------------------------- 全局超速保护门限 ---------------------------- */
/* 由 dj_motor 在写帧前统一检查，0 = 关闭该路。
 * 取值须高于指令上限、低于手册空载转速；两者过近时没有可用窗口，直接关闭。 */
#define WHEEL_OVERSPEED_RPM            0.0f     /* 关闭：指令 9000 已达空载 9400 的 96% */
#define YAW_OVERSPEED_RPM            200.0f     /* GM6020 空载 320；小陀螺反向需 76，留 2.6 倍余量 */
#define PITCH_OVERSPEED_RPM         1500.0f     /* M3508 空载 9400，实测约 240 */
#define FRIC_OVERSPEED_RPM             0.0f     /* 关闭：指令 8640 已达空载 9400 的 92% */
#define TRIGGER_OVERSPEED_RPM       9085.0f     /* 拨弹 M3508 额定转速（手册 9085） */
#define ROD_OVERSPEED_RPM           12960.0f     /* M2006 空载 18000（500×36），满杆指令 8640，取 1.5 倍 */

/* 新增低速持续受力保护初值，需在无载台架核对原始反馈量程。
 * 轮、pitch 用 C620 反馈原始值，yaw 用电压指令和转速，不按安培解释。 */
#define WHEEL_STALL_RAW            12000
#define WHEEL_STALL_RPM             30.0f
#define PITCH_STALL_RAW             3000
#define PITCH_STALL_RPM              5.0f
#define YAW_STALL_RPM                3.0f
#define YAW_SAT_RECOVER_OUT        7000.0f
#define DRIVE_STALL_MS              1000U

/* pitch 编码器相对中位限位减速区（预留）；限位基准为 center_ecd。
 * GIM_USE_FIXED_CENTER=0 时 center_ecd 取上电首帧，不是固定机械零位。 */
#define PITCH_TRAVEL_SLOW_DEG        5.0f

/* -------------------------------- 发射参数 -------------------------------- */
#define SHOOT_PERIOD_MS             100U
/* ShootTask 状态刷新超时，超时后摩擦轮状态按 UNKNOWN 拒动 */
#define SHOOT_STATE_TIMEOUT_MS      300U

/* 摩擦轮：CAN1 上三个 M3508，ID1~ID3，按输出轴转速闭环。
 * 反馈为转子转速，除以减速比得到输出轴转速。 */
#define FRIC_NUM                    3U
#define FRIC_GEAR_RATIO             (3591.0f / 187.0f)

#define FRIC_ID_1                   1U
#define FRIC_ID_2                   2U
#define FRIC_ID_3                   3U

/* 安装方向修正：同时作用于转速反馈和电流输出。
 * 三个轮按实际安装方向取符号，当前 1、2 号取 -1，3 号取 +1。 */
#define FRIC_DIR_1                  (-1.0f)
#define FRIC_DIR_2                  (-1.0f)
#define FRIC_DIR_3                  (+1.0f)

/* 转子 8600 rpm 对应输出轴约 448 rpm */
#define FRIC_MAX_OUT_RPM            450.0f

/* 速度环参数取自 hero_rtos 的实测整定值，反馈为转子 rpm */
#define FRIC_SPEED_KP               18.0f
#define FRIC_SPEED_KI               0.0f
#define FRIC_SPEED_KD               0.001f
#define FRIC_SPEED_ILIM             2000.0f
#define FRIC_SPEED_MAX              16384.0f
/* 有目标时的最小输出幅值，低于此值轮子启不动 */
#define FRIC_SPEED_MIN_OUT          500.0f
#define FRIC_SPEED_STATIC_RPM       20.0f
/* 发射许可用的摩擦轮就绪判据，初值需按实车转速环跟踪误差核对 */
#define FRIC_READY_MIN_OUT_RPM      100.0f
#define FRIC_READY_TOL_OUT_RPM       30.0f

/* 台架：sw1 上拨后三个轮定速转动，用于确认转向和转速 */
#define FRIC_BENCH_OUT_RPM          300.0f
#define FRIC_BENCH_START_DELAY_MS   4000U
/* 启动后从 0 线性升到目标转速的时间，避免电流突变 */
#define FRIC_SPINUP_MS              3000U

/* 拨弹电机：CAN2 上的 M3508，ID1，反馈帧 0x201。
 * CAN2 上 yaw 为 GM6020 ID3（0x207），控制帧 0x1FF；拨弹走 0x200，互不冲突。
 * 参数取自 hero_rtos 实测整定值。 */
#define TRIGGER_BUS                 CAN_TRIGGER
#define TRIGGER_ID                  1U
#define TRIGGER_GEAR_RATIO          (3591.0f / 187.0f)
/* 拨盘方向符号同时用于转子角、转速反馈和最终电流指令。 */
#define TRIGGER_FORWARD_SIGN        (+1.0f)

/* 单发拨弹盘的机械转角，换算到电机轴需乘减速比 */
#define TRIGGER_SHOT_DEG            120.0f

/* 角度环：输入电机轴累计角度，输出目标转速 */
#define TRIGGER_ANGLE_KP            2.0f
#define TRIGGER_ANGLE_MAX           10000.0f
/* 速度环：输入转子 rpm，输出电流 */
#define TRIGGER_SPEED_KP            5.0f
#define TRIGGER_SPEED_KI            3.0f
#define TRIGGER_SPEED_ILIM          1500.0f
#define TRIGGER_SPEED_MAX           16384.0f

/* 连发转速与反转到位的判定容差 */
#define TRIGGER_AUTO_RPM            2000.0f
/* 反转取连发的一半，退弹更平缓，避免弹链被拉散 */
#define TRIGGER_REVERSE_RPM         1000.0f
/* 退弹静摩擦大，静止时速度误差只有 TRIGGER_REVERSE_RPM，P 项约 5×1000。
 * 下限需高于该值才有效，7000 约 8.5 A，只在接近静止时生效 */
#define TRIGGER_REVERSE_MIN_OUT     7000.0f
#define TRIGGER_REVERSE_MIN_RPM     20.0f

/* -------------------------------- 发射保护 -------------------------------- */
/* 双板共用温度上限。达到 CUTOFF 锁存，RECOVER 仅供旧单板分支 */
#define SHOOT_TEMP_DERATE_C         70
#define SHOOT_TEMP_CUTOFF_C         85
#define SHOOT_TEMP_RECOVER_C        65
#define SHOOT_TEMP_DERATE_MIN       0.3f

/* 拨盘动作阶段低速且反馈电流持续偏高判堵转；保位阶段另记保位持续受力。
 * 电流使用 CAN 反馈原始值，转速是电机轴 rpm，时间单位为 ms。 */
#define TRIGGER_STALL_CURRENT       700.0f
#define TRIGGER_STALL_RPM           30.0f
#define TRIGGER_STALL_MS            1000U
#define TRIGGER_JAM_DEG             1200.0f

/* 摩擦轮堵转 */
#define FRIC_STALL_CURRENT          12000.0f
#define FRIC_STALL_RPM              800.0f
#define FRIC_STALL_MS               500U

/* 旧单板分支的起转与换向屏蔽 */
#define SHOOT_STALL_BLANK_MS        200U
/* 下板堵转自动退弹：反转一个单发步长，限时到位并稳定后清故障重试。
 * 重试次数按窗口计数，超限锁存故障冷却后再放开。 */
#define TRIGGER_RETRACT_TIMEOUT_MS  1500U
#define TRIGGER_RETRACT_SETTLE_MS   200U
#define TRIGGER_RETRY_WINDOW_MS     8000U
#define TRIGGER_RETRY_MAX           3U
#define TRIGGER_RETRY_LOCK_MS       5000U
/* 旧单板分支退弹时间与故障恢复等待时间 */
#define TRIGGER_RETRACT_MS          500U
#define SHOOT_FAULT_RECOVER_MS      2000U
/* 下板位置到位指示，不是动作完成或授权位 */
#define TRIGGER_READY_DEG           180.0f
/* 堵转判据位置门限，高于到位容差与带弹保持误差（约87°），避免未到位死区 */
#define TRIGGER_POS_TOL_DEG         200.0f

/* 目标与反馈角度偏差超过该值视为状态异常，锁存故障并断流。
 * 单发步长为 120°×19.2≈2304°，取 8000° 留出三倍余量。 */
#define TRIGGER_TARGET_LIMIT_DEG    8000.0f

/* 目标角允许领先实际角度的发数。连续推杆时目标会不断累加，
 * 限制领先量可避免电机长时间高速追击一个很远的目标。 */
#define TRIGGER_TARGET_LEAD_SHOTS   2.0f

/* ch4 摇杆触发阈值：上推单发、下推反转、中间保持。
 * REARM 是重新武装阈值，必须回落到该值以下才允许下一次单发，
 * 否则摇杆在 SINGLE 附近抖动会连续累加目标角。 */
#define TRIGGER_CH_SINGLE           400
#define TRIGGER_CH_REARM            200
#define TRIGGER_CH_REVERSE          (-400)
/* 两次单发的最小间隔，防止机械抖动引起的重复触发 */
#define TRIGGER_MIN_INTERVAL_MS     250U

/* 视觉持续请求开火：单发后等待拨盘到位的最短间隔与超时 */
#define VISION_FIRE_HOLD_MS             900U
#define VISION_FIRE_READY_TIMEOUT_MS    1500U
#define VISION_FIRE_READY_STABLE_MS     50U
#define VISION_FIRE_FRICTION_STABLE_MS  100U

/* -------------------------------- 串口参数 -------------------------------- */
#define USART_PERIOD_MS             1U
#define DBUS_INJECT_PERIOD_MS       10U

/* -------------------------------- 电机参数 -------------------------------- */
#define DJ_MOTOR_MAX_COUNT          12U
#define DJ_MOTOR_OFFLINE_MS         100U

#endif /* ROBOT_H */
