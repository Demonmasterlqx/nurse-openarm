<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm MIT 前馈控制器

`openarm_mit_controller/MitController` 为一侧七个臂关节输出 MIT 命令。双臂各运行一个实例，两个夹爪继续使用独立的轨迹控制器。

## 启动与指令

```bash
cd /home/minipc/openarm
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py \
  arm_type:=v2.0 use_fake_hardware:=true
```

默认使用假硬件，RViz 默认关闭，可传 `rviz:=true`。`arm_type:=v1.0` 使用 parallel_link 夹爪对应的链末端。入口也接受 bringup 的 `left_can_interface`、`right_can_interface` 和 `can_fd` 参数。需要 MoveIt 规划与执行时，使用同包的 `openarm_mit_moveit.launch.py`。启动参数、夹爪 action 映射和测试命令见[双臂启动包说明](../openarm_mit_bringup/README.md)。

链式模式下，MoveIt 或其他客户端向 `/{left,right}_joint_trajectory_controller/follow_joint_trajectory` 发送七轴轨迹。标准 JTC 根据时间戳做样条插值，使用物理关节名读取反馈，并把插值结果写入同侧 MIT 控制器的 21 个 reference 接口。MIT 控制器据此写入 35 个硬件命令接口。可用 `ros2 control list_controllers --chained-interfaces` 检查连接。

要在假硬件上让 VR 或策略直接驱动左臂，可在另一个已加载环境的终端执行：

```bash
ros2 control switch_controllers --strict --deactivate left_joint_trajectory_controller
ros2 topic pub --once -w 1 /left_mit_controller/reference trajectory_msgs/msg/JointTrajectoryPoint \
  '{positions: [0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0]}'
ros2 topic echo /left_mit_controller/controller_state --once
ros2 control switch_controllers --strict --activate left_joint_trajectory_controller
```

直接输入按 `joints` 顺序填写，`positions` 需要七个有限值，`velocities` 和 `accelerations` 各自可省略，省略的一组按零处理。每个点在下一次读到时立即生效，随后持续保持；`time_from_start` 不参与调度。MIT 控制器每次激活时从测量位置开始保持，速度、加速度参考清零。`~/reference` 订阅和输入缓冲在配置时创建，停用期间保留。每次激活时控制器用上述保持参考覆盖缓冲中已有的输入。只有非链式模式会在更新时读取该缓冲。

## 控制律与接口

给定测量位置 $q$、测量速度 $\dot q$ 和期望加速度 $\ddot q_d$，每轴使用以下模型。符号 $c$ 表示 KDL 计算的科氏和离心广义力，$L_i$ 为该轴前馈限幅，单位 N·m。

$$
f_i = F_{c,i}\tanh(0.1 k_i\dot q_i) + F_{v,i}\dot q_i + F_{o,i}
$$

$$
\tau_{ff,i}=\operatorname{clip}\!\left(s_g g_i(q)+s_c c_i(q,\dot q)+s_f f_i+s_m M_{ii}(q)\ddot q_{d,i},\;-L_i,\;L_i\right)
$$

| 每轴接口 | 含义 |
| --- | --- |
| `<mit>/<joint>/{position,velocity,acceleration}` | 下游 MIT 导出的期望位置、速度、加速度，单位 rad、rad/s、rad/s² |
| `<joint>/{position,velocity}` 状态 | 来自硬件的测量反馈 |
| `<joint>/{position,velocity,effort,kp,kd}` 命令 | 分别写入 $q_d$、$\dot q_d$、限幅后的 $\tau_{ff}$、stiffness、damping。电机固件执行关节阻抗反馈 |

`~/controller_state` 使用 `control_msgs/msg/DynamicJointState`。每个 `joint_names[i]` 对应一组具名的 `interface_values[i]`，一次采样即可对齐三项 reference、两项 feedback，以及本周期成功写入的 `effort`、`kp`、`kd`。其中 `effort` 是前馈命令，单位 N·m。状态通过 `RealtimePublisher` 发布，发布线程忙时可以跳过一个样本。

## 参数与调试

| 参数 | 默认值或用途 |
| --- | --- |
| `joints` | 按 KDL 根到末端的顺序列出七个臂关节，配置时核对名称、顺序和数量 |
| `root_link`、`tip_link` | 双臂根为 `openarm_body_link0`。v2 末端为 `openarm_{left,right}_ee_base_link`，v1 为 `openarm_{left,right}_hand` |
| `stiffness`、`damping` | 七个位置增益和速度增益。默认采用描述包 v2 控制增益，kp 为 `[70, 70, 70, 60, 10, 10, 10]`，kd 为 `[2.75, 2.5, 2, 2, 0.7, 0.6, 0.5]` |
| `gravity_scale`、`coriolis_scale`、`friction_scale`、`inertia_scale` | 分别为 $s_g,s_c,s_f,s_m$，默认 `1, 0, 1, 0`，可在线调整 |
| `friction.fc`、`.k`、`.fv`、`.fo` | 库仑摩擦幅值、tanh 斜率、黏滞系数、常值偏置。默认取 teleop `config/follower.yaml` 的前七项。速度取测量值，静止时摩擦项为 `fo` |
| `max_feedforward_effort` | 启动时配置的七个对称限幅，默认 `[10, 10, 4.5, 4.5, 1.5, 1.5, 1.5]` N·m。依次取 DM8009(P)、DM4340、DM4310 额定输出力矩（20、9、3 N·m）的 50%，为阻抗反馈留出余量。该限幅只作用于前馈分量 |

双臂配置在 `openarm_mit_bringup/config/openarm_bimanual_mit_controllers.yaml`。两侧共享的参数默认值集中在 `src/mit_controller_parameters.yaml`，每个实例可单独覆盖。参数库验证所有数组长度为七。电机规格见 [OpenArm 2.0 电机表](https://docs.openarm.dev/hardware/openarm-2.0/motor)。

可先在假硬件上关闭 `friction_scale`，在两个静止姿态比较 `effort`，单独观察重力项。以小幅轨迹检查 `reference/position` 和 `feedback/position`。在线修改增益时，可从状态消息读回七轴写入值：

```bash
ros2 param set /left_mit_controller stiffness '[65.0, 64.0, 63.0, 55.0, 9.0, 8.0, 7.0]'
ros2 topic echo /left_mit_controller/controller_state --once
```

## 实时性与验证范围

双臂启动包将管理器设为 1 kHz。每侧的 `Dynamics::Init()` 为重力、科氏力和质量矩阵计算预分配 KDL 工作区。配置阶段确定状态消息中的关节名、接口名和数组长度。控制线程取得 `RealtimePublisher` 的锁后，直接填写数值和时间戳，发布线程负责复制消息并发送。

在 v2 假硬件模型上，`test_realtime_allocations` 测得直接激活回调、1000 拍非链式更新和 1000 拍链式更新的调用线程堆分配均为 0。**在线改参会在控制线程采用新参数的那一拍分配堆内存**，因为 `get_params()` 会复制参数数组。参数未变更时只用 `is_old()` 在互斥锁下检查版本。整条控制链的超时次数见[实时内核实测表](../../docs/RT_KERNEL.zh-CN.md)。

动力学使用指定根到末端的刚体链。`inertia_scale` 仅缩放质量矩阵对角项，模型不包含轴间加速度耦合，也不随抓取物自动更新负载。科氏项和惯量项尚未经真机标定，默认关闭。GenericSystem 用于验证接口、插值、命令和模型计算，实际负载下的阻抗和温升需另行测量。

假硬件冒烟脚本自行启动和关闭节点，默认使用本地域 188。运行前加载工作区，在仓库根目录执行：

```bash
/usr/bin/python3 -u src/openarm_mit_bringup/test/smoke_fake_hardware.py
```
