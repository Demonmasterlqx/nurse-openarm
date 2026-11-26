# MIT 控制器实时回路验证

2026-11-26，在 `6.18.65-rt-openarm` 上验证。基线为顶层 `5af1cec`、teleop 子模块 `c0e3521`。动力学补丁提交在子模块分支 `linge/rt-dynamics`，提交号 `8a3048e`。顶层 `f5aa279` 仅增加测试，可复现修复前计数。`1462f4e` 同时更新控制器和子模块指针。

| 被测区间（调用线程） | 修复前 | 修复后 |
| --- | ---: | ---: |
| 1000 轮重力、科氏力、质量矩阵对角项 | 5000 | 0 |
| 非链式 `update`，1000 拍 | 5000 | 0 |
| 链式 `update`，1000 拍 | 5000 | 0 |
| 直接 `on_activate`，1 次 | 918 | 0 |

`test_realtime_allocations` 用描述包的 `v2/default_bimanual`、`ros2_control:=true` 和 `use_fake_hardware:=true` 生成 URDF，使用 `openarm_body_link0` 到 `openarm_left_ee_base_link` 的七轴链。控制器按插件入口加载，手工借出 14 个测量接口和 35 个命令接口。每种模式都经过生命周期激活，从第一拍起连续更新 1000 拍，校验返回值和实际写出的命令。链式用例写导出的 reference，非链式用例读取激活保持值。激活用例在配置和借出接口后直接调用 `on_activate`，单独测量回调本身。

计数器仅在被测线程的指定区间开启，测试程序替换标量、数组和对齐 `new` / `delete`，并拦截 glibc 的 `malloc`、`calloc`、`realloc`，覆盖系统 KDL 经 Eigen 直接申请的内存。旧实现每轮产生四个临时关节向量和一个临时惯量矩阵。两种完整更新的基线计数均与单独运行 KDL 相等，旧版 `try_publish(state_)` 在本次预分配布局下未测出额外分配。修复后直接填写 `RealtimePublisher::msg_` 中的八个数值及时间戳，由后台线程复制并发布。发布线程和 DDS 的分配在调用线程计数范围之外。

## 假硬件实测

每个场景各运行一次，对完整启动日志逐行计数 `Overrun detected`。同一拍附带的 `Overrun might occur` 耗时明细单独用于定位。四项功能脚本在修复前后均通过，所有场景使用 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。

| 场景 | ROS 域（前 / 后） | 修复前 | 修复后 | 修复后观测 |
| --- | --- | ---: | ---: | --- |
| `smoke_fake_hardware.py` v1 | 200 / 212 | 1 | 0 | 轨迹、直接参考、改参及重新激活保持通过 |
| `smoke_fake_hardware.py` v2 | 201 / 213 | 1 | 0 | 同上 |
| `smoke_moveit.py` v2 | 202 / 214 | 1 | 0 | 双臂及左夹爪执行成功，右臂 FK 误差 0.963 mm、0.004028 rad |
| `teleop/tests/check_scripted.py` v2 | 203 / 215 | 3 | 1 | 左/右 RMS 1.032 / 1.027 mm，两圈后恢复双臂和夹爪的 trajectory 模式 |

修复前每次首次激活左 MIT 均有一条警告。遥操作全程还包括接管及交还时各一条，与既有 `processing/rt_kernel/teleop-launch.log` 的三条记录一致。修复后仅在交还时记录 1.603324 ms 的周期。管理器同时激活两侧关节轨迹控制器和夹爪轨迹控制器，停用两个夹爪 forward 控制器。该拍 `update` 为 1437.398 µs，其中切换耗时 1344.810 µs，激活部分合计 1160.906 µs。该明细只提供整个切换的耗时，无法分摊到单个控制器。

## 60 秒稳态压力

在 ROS 域 220 启动 v2 假硬件，核对两个 `GenericSystem`、七个 active 控制器和两个 inactive 夹爪 forward 控制器后，运行 `stress-ng --cpu 3 --vm 1 --vm-bytes 256M -t 60`。本机用 apt 安装的 stress-ng 版本为 0.17.06，3 个 CPU worker 和 1 个 VM worker 均通过。命令的墙钟窗口为北京时间 11:10:35.607 至 11:11:36.436，包含 worker 退出耗时。

**压力窗口内 1 条 overrun，启动及退出阶段各 0 条。** 加载后约 1.906 s，管理器记录周期 1.488796 ms，`read` / `update` / `write` 分别为 389.554 / 683.678 / 27.510 µs。这拍未切换控制器。单次限时测量无法给出最坏延迟上界。域 216 的预检在启动负载前因采集线程信息的 `ps` 参数冲突而退出并清理，完整压力测量使用上述独立域 220。

`ros-jazzy-controller-manager` 4.50.0 的 `controller_manager/src/ros2_control_node.cpp` 第 66–73 行用 `has_realtime_kernel()` 作为 `lock_memory` 默认值。本机 `realtime_tools` 3.14.1 的该函数返回 `true`。压力运行进程 `VmLck` 实测为 1,734,832 kB，`ps -L` 报告控制线程为 `FF`、优先级 50，与启动日志一致。bringup 使用默认锁页设置。

## 构建、测试和清理

`colcon build --base-paths src --packages-select openarm_mit_controller openarm_mit_bringup` 两包成功。`colcon test` 在同一选包范围内用 `--ctest-args -R` 逐个运行全部三个 gtest 目标，分别使用域 217–219。前馈 2 项、插件加载 1 项、实时分配 4 项均通过。bringup 的启动验证由上述冒烟脚本执行。修复前后的四个分配用例还分别在域 204–207 和 208–211 独立运行。原始日志保存在本机本报告所在目录。

每个域结束后均执行 `ros2 daemon stop`，所有测试节点已退出。进程核查只见测试开始前已运行的域 197 假硬件，该实例在前后对照期间持续运行。

## 遗留问题

- 在线改参会在控制线程读取新参数的那一拍复制数组并分配，参数监听器也使用互斥锁。分配用例固定参数，测量范围限于所列 MIT 回调。
- 多控制器切换和持续负载下仍分别观察到一次 overrun。计数单位为管理器的日志条数，每条中的 `missed cycles` 是另一项指标。
- MoveIt 冒烟在双臂及夹爪动作全部成功后开始关闭。`move_group` 在两次测试结束时均超出 SIGINT 等待时间，launch 在基线使用 SIGTERM、本轮使用 SIGKILL 完成清理。部分启动日志在退出阶段还记录了 `pal_statistics` 后台线程的 ROS context 失效。
