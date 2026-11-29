<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm MIT 前馈控制器

`openarm_mit_controller/MitController` 为一侧七个臂关节输出 MIT 命令。双臂各运行一个实例，两个夹爪使用独立的 `GripperController`。

## 启动与指令

```bash
cd /home/minipc/openarm
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true
```

默认使用假硬件，RViz 默认关闭，可传 `rviz:=true`。`arm_type:=v1.0` 使用 parallel_link 夹爪对应的链末端。入口也接受 bringup 的 `left_can_interface`、`right_can_interface` 和 `can_fd` 参数。需要 MoveIt 规划与执行时，使用同包的 `openarm_mit_moveit.launch.py`。启动参数、夹爪 action 映射和测试命令见[双臂启动包说明](../openarm_mit_bringup/README.md)。

链式模式下，MoveIt 或其他客户端向 `/{left,right}_joint_trajectory_controller/follow_joint_trajectory` 发送七轴轨迹。标准 JTC 根据时间戳做样条插值，使用物理关节名读取反馈，并把插值结果写入同侧 MIT 控制器的 21 个 reference 接口。MIT 控制器据此写入 35 个硬件命令接口。可用 `ros2 control list_controllers --chained-interfaces` 检查连接。

仅在调试或标定时通过 `openarm_debug_route direct` 停用两侧 JTC，使用 `/{side}_mit_controller/reference`。完成后用 `openarm_debug_route chained` 恢复。[调试步骤](../openarm_mit_bringup/README.md#调试用-mit-直发)

直接输入按 `joints` 顺序填写，`positions` 需要七个有限值，`velocities` 和 `accelerations` 各自可省略，省略的一组按零处理。每个点在控制拍读到时生效，`time_from_start` 不参与调度。最后一个直接参考超时后，锁存该拍实测位置并将两阶导数清零。MIT 控制器每次激活时从测量位置开始保持，速度、加速度参考清零。`~/reference` 订阅和输入缓冲在配置时创建，停用期间保留。每次激活时只采纳此后收到的新点。只有非链式模式会在更新时读取该缓冲。

## 控制律与接口

给定测量位置 $q$、测量速度 $\dot q$ 和期望加速度 $\ddot q_d$，impedance 模式下每轴使用以下模型。符号 $c$ 表示 KDL 计算的科氏和离心广义力，$L_i$ 为该轴前馈限幅，单位 N·m。

$$
f_i = F_{c,i}\tanh(0.1 k_i\dot q_i) + F_{v,i}\dot q_i + F_{o,i}
$$

$$
\tau_{ff,i}=\operatorname{clip}\!\left(s_g g_i(q)+s_c c_i(q,\dot q)+s_f f_i+s_s F_{s,i}\tanh((q_{d,i}-q_i)/e_{s,i})+s_m M_{ii}(q)\ddot q_{d,i},\;-L_i,\;L_i\right)
$$

| 控制律 | 位置与速度命令 | kp / kd | 限幅前的前馈项 |
| --- | --- | --- | --- |
| `impedance` | 当前输入参考 | `stiffness` / `damping` | 上式五项 |
| `gravity`（拖动示教） | 实测位置 / 0 | 0 / `gravity_mode.damping` | 重力与速度摩擦，沿用各自的 scale |

通过 `~/set_control_mode`（`openarm_control_msgs/srv/SetControlMode`）请求模式。控制拍决定是否接受请求，服务最多等待 100 ms。gravity 切回 impedance 时，非链式控制从当拍实测位置、零速度和零加速度开始；链式控制逐轴检查 JTC 参考与实测位置的差，超限则保持 gravity，并返回需要先保持 JTC 的原因。`~/control_mode`（`std_msgs/msg/String`，transient local）在命令写入后发布。[拖动后恢复阻抗的步骤](../openarm_mit_bringup/README.md#拖动示教与恢复阻抗)

| 每轴接口 | 含义 |
| --- | --- |
| `<mit>/<joint>/{position,velocity,acceleration}` | 下游 MIT 导出的期望位置、速度、加速度，单位 rad、rad/s、rad/s² |
| `<joint>/{position,velocity}` 状态 | 来自硬件的测量反馈 |
| `<joint>/{position,velocity,effort,kp,kd}` 命令 | 写入限制在 URDF 行程内的位置、当前控制律选定的速度、限幅前馈力矩及增益。电机固件执行关节阻抗反馈 |

`~/controller_state` 使用 `control_msgs/msg/DynamicJointState`。每个 `joint_names[i]` 对应一组具名的 `interface_values[i]`，一次采样即可对齐三项 reference、两项 feedback，以及本周期成功写入的 `effort`、`kp`、`kd`。`mode` 为 0（impedance）或 1（gravity），三项 `reference/*` 表示本拍采用的目标。`effort` 是限幅后的前馈命令，`gravity` 是在反馈位置计算、未经缩放和限幅的 KDL 重力项，`gravity_scale=0` 时该字段为 0。两者单位均为 N·m。状态通过 `RealtimePublisher` 发布，发布线程忙时可以跳过一个样本。

## 参数与调试

| 参数 | 默认值或用途 |
| --- | --- |
| `joints` | 按 KDL 根到末端的顺序列出七个臂关节，配置时核对名称、顺序和数量 |
| `root_link`、`tip_link` | 双臂根为 `openarm_body_link0`。v2 末端为 `openarm_{left,right}_ee_base_link`，v1 为 `openarm_{left,right}_hand` |
| `stiffness`、`damping` | 七个位置增益和速度增益。默认采用描述包 v1 控制增益，kp 为 `[70, 70, 70, 60, 10, 10, 10]`，kd 为 `[2.75, 2.5, 2, 2, 0.7, 0.6, 0.5]` |
| `gravity_scale`、`coriolis_scale`、`friction_scale`、`inertia_scale` | 分别为 $s_g,s_c,s_f,s_m$，默认 `1, 0, 1, 0`，可在线调整 |
| `friction.fc`、`.k`、`.fv`、`.fo` | 库仑摩擦幅值、tanh 斜率、黏滞系数、常值偏置。默认取 teleop `config/follower.yaml` 的前七项。速度取测量值，静止时摩擦项为 `fo` |
| `friction.breakaway`、`friction.static_error` | 七轴静摩擦幅值 $F_s$（N·m，非负）和误差尺度 $e_s$（rad，正值），均为只读参数。默认分别全 0、全 0.005 |
| `friction_static_scale` | $s_s$，默认 1.0，可在线调节 |
| `direct_reference_timeout` | 只读，默认 0.1 s。从订阅回调收到有效直接参考时按单调时钟计时 |
| `impedance_handoff_tolerance` | 只读，默认 0.01 rad。取现有回零精度，以默认最大 kp=70 计算，交接拍由位置差引入的反馈力矩至多 0.7 N·m |
| `initial_control_mode` | 只读，配置时采用，默认 `impedance`。停用、切换 JTC 链式连接和重新激活保留运行时控制律 |
| `gravity_mode.damping` | 默认 `[0.275, 0.25, 0.2, 0.2, 0.07, 0.06, 0.05]` N·m·s/rad，取 v1 阻抗阻尼的十分之一，给手动拖动保留少量速度阻尼，待真机评估手感 |
| `max_feedforward_effort` | 启动时配置的七个对称限幅，默认 `[10, 10, 4.5, 4.5, 1.5, 1.5, 1.5]` N·m。依次取 DM8009(P)、DM4340、DM4310 额定输出力矩（20、9、3 N·m）的 50%，为阻抗反馈留出余量。该限幅只作用于前馈分量 |

双臂配置在 `openarm_mit_bringup/config/openarm_bimanual_mit_controllers.yaml`。通用增益来自 `src/mit_controller_parameters.yaml`，v1 覆盖在 `openarm_v1_tips.yaml`，每个实例可单独配置。计算参数须为有限值，每个关节数组需要七项。原子更新中任一项无效，整组保留原值。电机规格见 [OpenArm 2.0 电机表](https://docs.openarm.dev/hardware/openarm-2.0/motor)。

标定静摩擦时，先在支撑手臂、低速的条件下逐轴测出正反向刚起动的力矩。用略小于实测静摩擦力矩的 $F_s$，从 `friction_static_scale=0` 缓慢增加，观察保持误差和换向振荡。$e_s$ 越小，零点附近的力矩斜率越陡。若出现极限环，降低有效幅值或增大 $e_s$。v1 右臂 joint2 先取 0.8 N·m，其余轴取零。此项作用于 MIT 控制器激活后的阻抗控制，硬件激活时使用配置增益保持实测位置，启动回零由 bringup 在控制器激活后执行。

可先在假硬件上关闭 `friction_scale`，在两个静止姿态比较 `effort`，单独观察重力项。以小幅轨迹检查 `reference/position` 和 `feedback/position`。在线修改增益时，可从状态消息读回七轴写入值：

```bash
ros2 param set /left_mit_controller stiffness '[65.0, 64.0, 63.0, 55.0, 9.0, 8.0, 7.0]'
ros2 topic echo /left_mit_controller/controller_state --once
```

## 实时性与验证范围

双臂启动包将管理器设为 1 kHz。每侧在配置时创建 KDL 工作区，cleanup 时释放动力学对象和状态发布器。实时线程按当拍的参数快照跳过 scale 为 0 的项。配置阶段确定状态消息中的关节名、接口名和数组长度。控制线程取得 `RealtimePublisher` 的锁后，直接填写数值和时间戳，发布线程负责复制消息并发送。

`test_realtime_allocations` 检查激活回调、两种控制律的链式和非链式更新，以及服务切换和采用在线 `friction_static_scale` 的那一拍。控制线程通过 `try_update_params()` 在原有容量中复制定长参数。`measure_controller_manager` 读取双臂 v2 的控制器 YAML，在 1 kHz 的双侧 GenericSystem 上统计七个控制器同时激活时的周期分配和耗时。历史测量见[实时内核实测表](../../docs/RT_KERNEL.zh-CN.md)。

动力学使用指定根到末端的刚体链。v1、v2 都按零开度固定两根手指，配置时将其质量、质心和转动惯量合并到 `tip_link`。`inertia_scale` 仅缩放质量矩阵对角项，模型不包含轴间加速度耦合，也不随抓取物自动更新负载。科氏项和惯量项尚未经真机标定，默认关闭。GenericSystem 用于验证接口、插值、命令和模型计算，实际负载下的阻抗和温升需另行测量。

假硬件冒烟脚本自行启动和关闭节点，默认使用本地域 188。运行前加载工作区，在仓库根目录执行：

```bash
/usr/bin/python3 -u src/openarm_mit_bringup/test/smoke_fake_hardware.py
```
