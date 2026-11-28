# OpenArmHW 单侧硬件接口

`openarm_hardware/OpenArmHW` 控制七个臂关节和可选夹爪。`hand=true` 时，`ee_type` 支持 `parallel_link`（关节位置用 m）和 `pinch_gripper`（rad）。省略 `ee_type` 时使用 `parallel_link`。`hand=false` 的无夹爪描述可传空字符串。

## 激活与接管

configure 和 INACTIVE 的 `read()` 用 SDK 的 refresh 命令查询每个驱动器。查询间隔至多 10 ms，至多为 `feedback_timeout_ms` 的一半。激活时非阻塞地读取已经到达的回复，每个轴都须有时限内的有效样本。缺样本、轴报告故障或使能帧发送失败时，激活立即返回 `FAILURE`，组件保持 INACTIVE；后台日志列出轴名、未匹配帧计数及最近 CAN ID。冷启动时应先把两侧配置为 INACTIVE，待管理器开始周期读后再请求激活，然后启动控制器。

激活成功时，各轴保持实测位置，速度和前馈为零。每轴须在使能后的 300 ms 内回报 `ENABLED`。`kp1` 至 `kp7` 和 `kp_hand` 的范围为 `[0,500]`，`kd1` 至 `kd7` 和 `kd_hand` 为 `[0,5]`。bringup 在控制器激活后通过 JTC 执行回零。

释放单个接口时，位置回到最近测量，速度、前馈回到零，增益回到配置值。同一拍重新认领的接口保留命令，MIT 处于 gravity 时切换 JTC 可保持零刚度和重力前馈。

## 失联与故障

`feedback_timeout_ms` 默认 20 ms。SocketCAN 的 `SO_TIMESTAMPNS` 标记帧到达内核的时刻。超过时限的帧不能更新关节测量、确认使能或重置看门狗。运行中收到新鲜的 `DISABLED` 时，单轴使能重试间隔为 100 ms。

`feedback_timeout_action=stop` 在反馈过期、电机故障、使能确认超期、显式 bus-off、接收系统调用出错、同一轴持续发送失败达反馈时限时撤销整侧驱动，并向管理器返回 `ERROR`。`warn` 使用最近测量并报告异常。单次运行发送背压记入计数。两种策略遇到非有限 MIT 命令都会禁止该帧并使整侧失能。

停用、关机和故障处理先撤销写命令及重新使能的权限，立即给各轴发失能帧。独立线程接收每轴首个成功失能发送后的 `DISABLED` 回包，每 10 ms 重试尚未确认的轴，最多 300 ms。生命周期错误转移后仍继续重试。日志逐轴记录尝试次数、失败次数、最后一次发送的 errno 和确认结果。后台遇到总线故障或确认截止仍缺轴时，`stop` 在后续管理器读拍报告错误。未确认的轴阻止再次激活；失能后手臂会失去主动支撑。
