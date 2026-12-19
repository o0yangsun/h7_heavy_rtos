# 双板电机保护与故障定位

适用于当前默认双板配置。硬件信息来自操作者，拨盘使用 M3508、标配减速箱和 C620。原始审查和协议手册出处见 [改动前记录](motor_protection_review.md)。本次没有提高控制输出、调整 PID 或增加自动退弹重试。现场遇阻的起因仍需实测记录确认。

## 先看第一次停机

在 CLion 调试窗口读取下板 `s_trig.motor->guard.first`。先记录再重启，断电或复位会清空 RAM。不要用 MCU 断点代替安全停机。排查机构前先隔离动力和储能，确认已卸弹且无残余受力。

| 字段 | 解释 |
|---|---|
| `tick_ms`、`feedback_age_ms` | 首次检测时刻及当时反馈年龄，单位 ms。故障原因太早出现时可对照启动时间 |
| `reason` | 驱动故障位。启动等待首帧和单纯的同组联停不占用首次记录 |
| `context`、`mode`、`synced`、`authorized`、`pending` | 触发前控制阶段、负载模式、是否已同步、是否获得授权及待执行数。`context` 区分保位、动作、撤权与未知 |
| `current_raw`、`rpm` | 转矩电流原始反馈和转子原始转速。原始反馈不可直接读作安培 |
| `temperature_valid`、`temperature`、`esc_error` | 温度有效性、摄氏温度和首次电调错误码。短暂的错误和过热可跨接收帧保留，其他字段取电机任务检测当时的样本 |
| `angle_deg`、`error_deg` | 转子累计角、拨盘逻辑方向的位置偏差，单位度。未同步时偏差记为零 |
| `previous_cmd`、`requested_cmd`、`final_cmd` | 上周期帧缓冲值、本周期回调返回值、本周期最终帧缓冲值。保护可能已令回调返回零，不能据此推断此前没有出力 |

例如，若首次记录为低速持续过载、前一周期仍有指令、本周期为零，说明保护接管了输出。拨盘首次记录中的 `DJ_FAULT_STALL` 表示动作阶段受阻并锁存，`DJ_FAULT_HOLD` 表示保位阶段持续受力，断流且仅在明确撤权后解除，不锁存；`DJ_FAULT_CMD_SAT` 表示 yaw 指令饱和/低速，断流后仅在反馈新鲜且有效请求回落或转速恢复后解除，不锁存。仍需结合已有的 CAN2 反馈 0x201、指令 0x200 和供电记录来判断最初的停转。帧缓冲不能证明电调已收到指令。快照只保留第一次异常，若首次为断链，后来的故障查 `guard.latched`、`measure.first_esc_error`、`overspeed_lock` 和 `guard.active`。

## 两套位定义

- 单电机 `guard.active` 和 `first.reason` 使用 `DJ_FAULT_*`。0x01 反馈离线，0x02 电调错误，0x04 过温，0x08 低速过载/动作堵转，0x10 超速，0x20 同组联停，0x40 拨盘位置异常，0x80 已同步时失去指令或握手，0x100 拨盘保位持续受力（可恢复），0x200 指令饱和且低速（可恢复），0x400 非法或不支持的控制模式。
- 下板 0x310 的 `trig_fault` 使用 `BD_TRIG_F_*`。0x02 动作阶段拨盘过载，0x04 过温，0x08 反馈离线，0x10 驱动或位置故障，0x20 链路故障，0x40 保位持续受力，0x80 非法或不支持模式。0xFF 仍表示状态帧取不到。多个故障可叠加。上板摩擦轮状态另查 `g_shoot_diag.fault` 和 `g_shoot_diag.fric_state`。
- 两块板各有一份 `g_motor_diag`。其中 `online_mask`、`fault_mask`、`latched_mask` 的位序按本板电机注册顺序排列，可用 `[MAP]` 日志或 `s_motor[i].bus/id` 对照。总线故障另看 `dead_mask`、`busoff`、`tx_error`。

## 保护与恢复

- 统一限幅为 M3508/C620 ±16384、M2006/C610 ±10000、GM6020 电压模式 ±25000。均为协议值。C620、C610 的 DATA[7] 非零按故障处理，需核对实际电调固件与对应手册。GM6020 不解释此字节。C610 的 DATA[6] 不作温度使用。
- 温度有效时从 70 ℃ 起收紧输出上限，85 ℃ 锁存。拨盘和摩擦轮保留原有按比例降额。反馈超过 100 ms 未更新则断流。丝杆双机、摩擦轮三机在同组成员不可用时一起断流。
- 以下条件连续成立才判低速过载。拨盘按控制阶段区分动作受阻与保位受力，AUTO 在接收侧拒绝。保留摩擦轮和丝杆的原有指令侧检查。行走轮、pitch 和 yaw 的新增判断是工程初值，未用实车标定；pitch 开环路径另按编码器角度限制行程。该检查无法覆盖全部高速过载或热积累。

| 机构 | 取绝对值的信号 | 滤波转子转速 | 持续时间 |
|---|---|---|---|
| 拨盘动作阶段 | 电流反馈 > 700 | < 30 rpm | 1000 ms |
| 拨盘保位阶段 | 电流反馈 > 700 | < 30 rpm | 1000 ms |
| 丝杆各轴 | 电流反馈 > 7000 | < 200 rpm | 200 ms |
| 摩擦轮各轴 | 电流反馈 > 12000 | < 800 rpm | 500 ms |
| 行走轮各轴 | 电流反馈 > 12000 | < 30 rpm | 1000 ms |
| pitch | 电流反馈 > 3000 | < 5 rpm | 1000 ms |
| yaw | 上周期电压指令 ≥ 8000 | < 3 rpm | 1000 ms |

- 驱动层过载、过温、电调错误和拨盘位置异常锁存至对应控制板重启。排障后在整车失能、遥控回中的状态下再复位。超速仍走原有独立锁定逻辑，行走轮与摩擦轮的超速门限仍为零。拨盘保位受力仅在明确撤权后解除，期间位置漂移和仅切换模式都保持零输出；撤权后清空同步与待执行，须用带授权的 STOP 重新同步后才接受新单发。yaw 指令饱和仅在反馈新鲜且上周期回调在有效反馈上给出请求后，按请求回落到 `YAW_SAT_RECOVER_OUT` 以下或转速恢复解除；强制离线回调的零、过期反馈和无效请求都不解除。两者均不进入 `guard.latched`。pitch 开环限位以编码器相对 `center_ecd` 的角度为准，上电零点、行程方向和减速区需在台架标定。
- 拨盘授权需要遥控有效、非对接层、配置支持、`FIRE_REQUIRE_FRICTION=1` 时的上板摩擦轮实际状态就绪、握手及双向状态有效，并通过上板已有保护；底盘/云台上档不阻止拨弹。拒绝原因通过 `[FIRE]` 日志和 `fire_eval()` 区分。摩擦轮状态分为关闭、启动未稳定、就绪、故障和未知，请求位不能代替实际状态；双板上板未编译摩擦轮模块时直接按配置不支持拒动。控制和状态帧有效期 50 ms，握手有效期 500 ms。重复计数的控制、状态、握手帧不续期。链路故障、撤权、急停或反馈离线清空待执行动作，禁止恢复后补执行。
- 上板重新授权前要求 ch4 回中。下板先用带授权的 STOP 帧同步当前位置和序号，再响应后续新命令。授权期间 STOP 可保持位置，撤权时输出为零。`trig_ready` 只表示有效反馈下位置到位，不确认原动作完成。拨盘电机注册失败归入 `BD_TRIG_F_DRIVE`。帧布局保持不变，建议上下板配套使用。
- 摩擦轮就绪从同一份反馈快照同时取在线、时间戳和转速，不使用控制回调缓存的旧转速。ShootTask 循环另有状态刷新时间戳，超过 `SHOOT_STATE_TIMEOUT_MS` 未刷新时返回 `UNKNOWN`，与电机反馈新鲜度分开判断。

## 复现离线测试

从仓库根目录使用本机 GCC，不能使用 ARM 交叉编译器。以下命令在已配置 MinGW 运行库的终端中执行，测试桩只在此命令里使用，不参与固件构建。

```powershell
New-Item -ItemType Directory -Force build/motor-review | Out-Null
gcc -std=c11 -Wall -Wextra -DBOARD_ROLE=BOARD_ROLE_CHASSIS -Itests/motor -ICommon/Task/Shoot -ICommon/Task/Robot_Config -ICommon/Algorithm/PID -ICommon/Algorithm/User_Lib -ICommon/Module/Log -ICommon/Module/Protocol -ICommon/Module/Motor/DJ_Motor tests/motor/test_motor.c Common/Task/Shoot/trigger_drive.c Common/Module/Motor/DJ_Motor/motor_guard.c Common/Module/Protocol/board_link.c Common/Module/Protocol/board_proto.c Common/Algorithm/PID/pid.c -o build/motor-review/guard-test.exe
if ($LASTEXITCODE -eq 0) { & .\build\motor-review\guard-test.exe }

gcc -std=c11 -Wall -Wextra -DBOARD_ROLE=BOARD_ROLE_GIMBAL -Itests/motor -ICommon/Task/Shoot -ICommon/Task/Robot_Config -ICommon/Task -ICommon/Algorithm/PID -ICommon/Algorithm/User_Lib -ICommon/Module/Log -ICommon/Module/Protocol -ICommon/Module/Motor/DJ_Motor -ICommon/Task/Cmd tests/shoot/test_shoot.c Common/Algorithm/PID/pid.c -o build/motor-review/shoot-test.exe
if ($LASTEXITCODE -eq 0) { & .\build\motor-review\shoot-test.exe }
```

测试使用真实保护模块、下板拨盘回调、PID、板间打包与接收逻辑，替代了硬件、调度器和 CAN 发送。覆盖三型号限幅、六类负载、时钟回绕、成组停机、重复帧、授权丢失、保位与动作堵转分类及其可恢复条件、AUTO 拒动、注册失败、故障锁存、首次记录、yaw 饱和恢复证据、摩擦轮同一反馈样本和 ShootTask 状态刷新超时。未模拟完整上板遥控任务、真实总线时序、电机动力学或机械负载。
