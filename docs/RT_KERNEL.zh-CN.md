# PREEMPT_RT 实时内核

控制主机（Intel N250，4 核，Ubuntu 24.04）默认引导自编译的主线 PREEMPT_RT 内核 `6.18.65-rt-openarm`。主线 6.12 起已内置 PREEMPT_RT，无需额外补丁。

## 内核配置

以 `/boot/config-7.0.0-43-generic` 为基础，经 `scripts/config` 修改：

- `PREEMPT_RT=y`，关闭 `PREEMPT_DYNAMIC` / `PREEMPT_VOLUNTARY` / `PREEMPT_LAZY` / `PREEMPT`
- `HZ=1000`，保留 `NO_HZ_FULL=y`
- 清空 `SYSTEM_TRUSTED_KEYS`、`SYSTEM_REVOCATION_KEYS`，关闭调试信息，`LOCALVERSION=-rt-openarm`
- CAN 适配器驱动 `CAN_GS_USB=m` 保持开启

源码与构建产物位于 `~/rt-kernel/`，用 `make -j4 bindeb-pkg` 生成 `linux-image-6.18.65-rt-openarm` 和 `linux-headers-6.18.65-rt-openarm` 两个 deb 并以 `dpkg -i` 安装。Secure Boot 已关闭，自签内核可直接引导。

## 引导

`/etc/default/grub` 设为 `GRUB_DEFAULT=saved`，内核参数追加 `panic=10`。默认项通过 GRUB 菜单 ID 固定，不受新 generic 内核排序影响：

```bash
sudo grub-set-default "gnulinux-advanced-<root-uuid>>gnulinux-6.18.65-rt-openarm-advanced-<root-uuid>"
sudo grub-editenv list
```

回退到 generic 内核：`sudo grub-set-default 0 && sudo reboot`。试验新内核时用 `sudo grub-reboot "<菜单项>"` 一次性引导，引导失败会 panic 后重启回到已保存的默认项。

## 实时权限

`/etc/security/limits.d/90-openarm-realtime.conf`：

```
@realtime - rtprio 98
@realtime - memlock unlimited
```

`minipc` 已加入 `realtime` 组。`ros2_control_node` 启动时日志应出现 `Successful set up FIFO RT scheduling policy with priority 50`。

`controller_manager` 4.50.0 在 `ros2_control_node.cpp` 中用 `realtime_tools::has_realtime_kernel()` 作为 `lock_memory` 默认值。本机该函数返回 `true`。迁移前的 v2 假硬件压力测试中，`/proc/<pid>/status` 的 `VmLck` 为 1,734,832 kB，控制线程的调度策略为 FIFO、优先级为 50。使用 bringup 原有参数即可锁页。

## 迁移前实测结果（2026-11-26）

空载 `cyclictest -m -S -p 95 -i 1000 -D 60` 的既有记录为四核最大延迟 26–35 µs、平均 2 µs。`gs_usb` 已加载，`can0`、`can1` 存在。本轮 1 kHz 控制验证全部使用双臂 `mock_components/GenericSystem`。下表计数取自每次运行的 `Overrun detected` 日志。

| 项目 | 修复前 | 修复后 | 验证结果 |
| --- | ---: | ---: | --- |
| 控制冒烟，v1 | 1 | 0 | 轨迹、直接参考、在线改参、重新激活保持均通过 |
| 控制冒烟，v2 | 1 | 0 | 同上 |
| MoveIt 冒烟，v2 | 1 | 0 | 双臂和夹爪规划执行通过 |
| 遥操作脚本圆周，v2 | 3 | 1 | 左/右 RMS 1.032 / 1.027 mm，恢复 trajectory 成功 |
| v2 稳态，`stress-ng --cpu 3 --vm 1 --vm-bytes 256M -t 60` | — | 1 | 周期 1.489 ms，压力窗口外 0 条 |

修复前四次运行均在首次激活左臂 MIT 时超期，遥操作另在接管和交还时各超期一次。修复后四次首次激活均在期限内。遥操作交还时仍有一次 1.603 ms 的控制周期，管理器在这拍切换双臂及双夹爪控制器，切换合计 1.345 ms。压力测试中的另一条超期出现在加载约 1.9 s 时，此拍的 `read`、`update` 和 `write` 分别用时 390、684 和 28 µs。单次 MIT 激活回调和参数不变时的两种 `update` 路径均已测得零堆分配。此前使用 7.0 generic 内核的测试每次记录 7–14 条 overrun。[分配计数、压力窗口和测试条件](../processing/rt_alloc/REPORT.md)

## 迁移前管理器命令限位实测（2026-11-28）

保留 `enforce_command_limits: true`。本机 N250 在 v2 假硬件静止保持、七个控制器和 1 kHz 下，开、关限位器各运行两次，每次采样 5,000 拍。开启时 `read → update → write` 每拍约 790 次分配，关闭时为 22 次。开启时计算耗时 P99 为 251–495 µs，关闭时为 289–291 µs。四次最大计算耗时均低于 1 ms。在 J4 下限处，开启限位器将向限位外施加的 −0.043286 N·m 前馈限制为 0。真机最坏周期仍需实测。[控制组测量方法及完整数据](../processing/fix_r2/summary_ctrl.md)

## 后续可选

- 若需隔离其他系统负载，再评估 `isolcpus=3 nohz_full=3 rcu_nocbs=3`；[控制与融合的应用线程绑核](OPERATION.zh-CN.md#3-头部相机预览)不依赖这些内核参数
- 在负载（`stress-ng`、相机、MoveIt 规划）下复测 `cyclictest`
- 实机 CAN 下复测 overrun 与 `read`/`write` 耗时
