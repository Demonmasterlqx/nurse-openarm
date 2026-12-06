# OpenArmHW 单侧硬件接口

护理车每侧配置七个臂关节和一个 `parallel_link` 夹爪。主动指 `finger_joint1` 从闭合的 0 m 平移到全开的 0.044 m。

`openarm_hardware/OpenArmHW` 控制七个臂关节和可选夹爪。`hand=true` 时，`ee_type` 支持 `parallel_link`（关节位置用 m）和 `pinch_gripper`（rad）。省略 `ee_type` 时使用 `parallel_link`。`hand=false` 的无夹爪描述可传空字符串。

## 激活与接管

组件 configure 时打开查询，进入 `ACTIVE` 后电机默认失能。`read()` 用 SDK refresh 查询驱动器，间隔至多 10 ms，至多为 `feedback_timeout_ms` 的一半。未收到过的测量为 NaN。持续缺少新鲜反馈时，每 `missing_motor_warning_cycles` 个控制循环按缺失轴名及电机 ID 输出 `WARN`（默认 100，须为正整数）。反馈恢复后停止该轴的重复告警。发现已使能轴时发送失能帧。

`/openarm/enable` 收到 `true` 时，本侧所有配置轴须有新鲜的 `DISABLED` 反馈，原运动控制器须已释放位置接口。驱动从实测位置开始保持，速度和前馈为零。每轴须在 300 ms 内回报 `ENABLED`。使用其他 bringup 手动管理控制器时，先停用占用硬件位置接口的控制器，待使能确认后再激活。`kp1` 至 `kp7` 和 `kp_hand` 的范围为 `[0,500]`，`kd1` 至 `kd7` 和 `kd_hand` 为 `[0,5]`。

释放单个接口时，位置回到最近测量，速度、前馈回到零，增益回到配置值。同一拍重新认领的接口保留命令，MIT 处于 gravity 时切换 JTC 可保持零刚度和重力前馈。

## 失联与故障

启动时 CAN 口不存在或为 `DOWN`，以及运行中端口掉线时，驱动立即按臂侧和接口名输出 `ERROR`，持续离线时每 `missing_motor_warning_cycles` 个控制循环再报一次。离线侧撤销运动输出，旧测量失效，组件保持 `ACTIVE`。驱动每 100 ms 尝试按接口名重新连接。重连后先请求失能，收到全部轴的新鲜 `DISABLED` 反馈后才接受新的使能请求。离线期间 CLI 的使能回执为 `rejected`，失能回执为 `unconfirmed`。

`feedback_timeout_ms` 默认 20 ms。SocketCAN 的 `SO_TIMESTAMPNS` 标记帧到达内核的时刻。超过时限的帧不能更新关节测量、确认使能或重置看门狗。显式使能后，驱动在 300 ms 确认窗口内可间隔 100 ms 重发使能。已经确认使能的轴重新报告 `DISABLED` 时，整侧失能，等待下一次显式使能。

`feedback_timeout_action=stop` 在反馈过期或使能确认超期时撤销整侧驱动，组件保持在线，恢复后须再次请求使能。电机故障、bus-off、接收系统调用出错或持续发送失败仍走硬件错误处理。`warn` 使用最近测量并报告异常。两种策略都会拦截非有限 MIT 命令并使整侧失能。

收到 `false`、生命周期停用、关机和故障处理都会撤销写权限。后台接收各轴失能发送后的 `DISABLED` 回包，每 10 ms 重试未确认轴，最多 300 ms。确认超时按轴告警，驱动继续查询。状态话题 `/openarm/{side}/drive_state` 报告电机状态、对应请求和当前未确认轴。失能后手臂失去主动支撑。
