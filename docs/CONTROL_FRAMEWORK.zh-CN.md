# openarm_ros2 控制框架梳理

工作区的上线入口为 `openarm_mit_bringup`。文末记录的上游调试入口基于 `openarm_ros2` 提交 `5fd1268`，文件路径相对仓库根目录。

## 上线控制链路

`openarm_mit_bringup` 的双臂与 MoveIt 入口都使用每侧 JTC → 链式 MIT → OpenArmHW。VR 和护理播放器直接向 JTC 话题发轨迹，回零和 MoveIt 使用 JTC action。夹爪由各侧专用控制器执行。各来源由操作者协调，进程退出后，JTC 中尚未结束的轨迹可能继续执行。

## 带前馈的 MIT 控制链路

`openarm_mit_bringup/openarm_mit.bimanual.launch.py` 是独立的双臂入口。每侧保留原有 `FollowJointTrajectory` action 名称，由标准 JTC 做样条插值。JTC 的 `joints` 对应物理关节反馈，`command_joints` 依次指向 `<mit_controller>/<joint>`，将期望位置、速度、加速度写给下游 MIT 控制器。每侧另有一个始终 active 的 `openarm_gripper_controller/GripperController`，读取主动指关节的 position，写入 position、kp、kd、effort。`~/controller_state` 的 `goal`、`target`、`command` 分别是行程限幅目标、限速目标和误差限幅后的位置命令。`feedback/position` 为实测位置，`kp`、`kd` 为增益，`allowed_error` 为当拍允许位置误差，`effort` 为关节侧摩擦前馈命令。

每个 MIT 控制器读取七轴测量位置和速度，按当拍非零 scale 用 KDL 计算重力、科氏力和质量矩阵对角项，阻抗模式的摩擦补偿分别使用测量速度和位置误差。v1、v2 的动力学模型都将零开度手指的惯量合并至末端。控制器将各项加权后逐轴限幅，并向 OpenArmHW 写入期望位置、期望速度、前馈力矩、kp、kd。七个臂关节的增益命令缓冲由 URDF 增益初始化，原有 position 控制器可继续直接使用硬件。新的调试话题 `/{left,right}_mit_controller/controller_state` 同时给出参考值、反馈和前馈及增益命令。

`control_mode:=gravity` 在配置时指定两侧 MIT 的初始示教模式。停用和重新激活 MIT 会保留运行时控制律，包括进出 JTC 链式模式。实时回路采用实测位置、零期望速度、零 kp 和示教阻尼，前馈保留重力与速度摩擦。`~/set_control_mode` 仅在 active 时接受请求，支持两种参考来源，`~/control_mode` 发布已生效的控制律。恢复 impedance 会重新跟踪 JTC 的保持点或最后一个直接参考。[切换注意事项](../src/openarm_mit_bringup/README.md#拖动示教与恢复阻抗)

```bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true
ros2 control list_controllers --chained-interfaces
```

在直发调试或摩擦标定时，`openarm_debug_route direct` 停用两个 JTC，MIT 通过各侧 `~/reference` 接收七轴 `JointTrajectoryPoint`。`openarm_debug_route chained` 恢复两侧 JTC。MIT 入口控制频率为 1 kHz，重力和摩擦补偿开启。假硬件已覆盖 v1、v2 的轨迹、直接话题与在线增益切换。公式、限幅、末端参数与调试命令见 [MIT 控制器说明](../src/openarm_mit_controller/README.md)。

`openarm_mit_bringup/openarm_mit_moveit.launch.py` 在同一条控制链上启动 `move_group`，默认开启 RViz。v1、v2 各自的双臂 preset 生成一份 URDF，规划与控制共用该模型。MoveIt 复用上游对应版本的 SRDF、运动学和限位，以 OMPL 规划。左右臂轨迹经 JTC 插值后进入 MIT。MoveIt 将夹爪轨迹的终点通过 `/{left,right}_gripper_controller/gripper_cmd` 交给 `GripperCommand` action。本接口的 `command.position` 采用主动关节单位（v1 为 m，v2 为 rad），正 `max_effort` 限制电机侧位置反馈与摩擦前馈合计力矩（N·m）。标准 `GripperCommand` 使用开口米数和夹力牛顿，接入时需按夹爪模型换算。feedback 和 result 返回实测关节位置，`effort` 固定为 0。到位或持续堵转均成功，结果分别置 `reached_goal` 或 `stalled`。完整参数和验证命令见[双臂启动包说明](../src/openarm_mit_bringup/README.md)。

## VR 双臂遥操作

`vr_teleop/` 通过 WebRTC 接收手柄目标并发布到 `/vr/webxr/{side}/target`。两个上线入口默认都在可选回零完成后启动对应臂型的 `openarm_vr_ik`。`vr_ik:=false` 可关闭它。

IK 在每次双手接管时使用实测关节和夹爪值同步 IK，在 `arm_origin` 坐标系求解双臂目标。限幅后的七轴参考通过轨迹话题发送给两侧 JTC，夹爪参考按当前 URDF 行程换算后发送到 `/{side}_gripper_controller/reference`。ROS 控制循环保持 1 kHz。

JTC 在 MoveIt 和遥操作期间持续 active，MIT 保持链式模式。按 B 键或双手目标均超时后，IK 发出零速度终点并转为空闲，MoveIt 可继续执行。默认 v1 MJCF 的控制点对应 `hand`，两版夹爪的换算见[坐标与接管约定](../vr_teleop/docs/conventions.md)，画圆的误差阈值和运行命令见[假硬件验收](../vr_teleop/docs/validation.md)。

## 上游参考入口（调试）

```mermaid
flowchart TD
    A[应用 / 遥操作] -->|关节轨迹或位置数组| C[ros2_control 控制器]
    B[MoveIt move_group<br/>运动学 / 碰撞检查 / OMPL 规划] -->|FollowJointTrajectory action| C
    C --> D[controller_manager<br/>read → update → write]
    D --> E[OpenArmHW<br/>每只手臂一个 SystemInterface]
    E --> F[libopenarm_can<br/>MIT 参数编码 / SocketCAN]
    F --> G[can1 左臂 / can0 右臂<br/>7 个关节电机 + 1 个夹爪电机]
    G -->|位置 / 速度 / 力矩反馈| E
    E --> H[joint_state_broadcaster]
    H -->|joint_states| I[robot_state_publisher → TF / RViz]
    H --> B
    D -. use_fake_hardware=true .-> J[mock_components/GenericSystem]
```

`controller_manager` 同时管理左右两个硬件系统与各控制器。双臂是两组独立的七关节控制器，另有两个夹爪控制器；并不是一个统一的十四轴轨迹控制器。假硬件替换的是硬件插件，控制器和话题接口仍然存在；它不提供真实电机动力学或接触力仿真。

## 包与入口

| 包 | 职责 | 主要入口 |
| --- | --- | --- |
| `openarm` | 元包，聚合安装依赖 | `src/openarm_ros2/openarm/package.xml` |
| `openarm_bringup` | 生成 URDF，启动状态发布、控制管理器、控制器与 RViz | `src/openarm_ros2/openarm_bringup/launch/openarm.bimanual.launch.py` |
| `openarm_hardware` | 将 ros2_control 状态/命令接口连接到 CAN 库 | `src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp` |
| `openarm_bimanual_moveit_config` | 规划组、运动学、限位、碰撞配置，以及 MoveIt 到控制器的 action 映射 | `src/openarm_ros2/openarm_bimanual_moveit_config/launch/demo.launch.py` |
| `openarm_description` | 独立仓库；模型、关节、ros2_control 声明、硬件插件选择、增益 | `src/openarm_description/assets/common/ros2_control.xacro` |
| `libopenarm-can-dev` | 系统安装的 C++ CAN 驱动库，提供 `OpenArmCAN::openarm_can` | `/usr/include/openarm/` |

普通 bringup 不启动 MoveIt。`demo.launch.py` 自行启动控制管理器、控制器、move_group 和 RViz，因此不要在同一命名空间同时启动两套入口。

## 上游入口的两套控制配置

| 入口 | 默认读取的配置（位于 `openarm_bringup/config/controllers/`） | 管理器频率 | 轨迹插值 |
| --- | --- | --- | --- |
| `openarm.bimanual.launch.py` | `openarm_bimanual_controllers.yaml` | 750 Hz | `none`，`interpolate_from_desired_state: true` |
| `openarm_bimanual_moveit_config/demo.launch.py` | `openarm_bimanual_moveit_controllers.yaml` | 100 Hz | `splines`，`interpolate_from_desired_state: false` |

频率是配置目标，不是本机已达到的实时性能保证。本次假硬件启动日志报告无法启用 FIFO 实时调度，并在 750 Hz 配置下出现 overrun；尚未进行实时权限/内核调优或真机频率验证。`none` 不对稀疏轨迹点生成平滑样条，应用需负责指令连续性；MoveIt 默认使用另一个 YAML。控制器对硬件仅申请 `position` 命令和状态接口，虽然硬件插件还导出 `velocity`、`effort`。

`openarm_bimanual_moveit_config/config/openarm_v*/ros2_controllers.yaml` 也有控制器配置，但上面的 demo 默认并不读取它。这些文件还出现 `left_arm_controller` 等不同名称，不宜据此推断实际运行接口。

## 外部指令与反馈接口

以下为无命名空间时的名称。每只臂的关节顺序是 `openarm_left_joint1` 至 `openarm_left_joint7`，右臂类似。

| 用途 | 接口 | 消息 / action 类型 |
| --- | --- | --- |
| 左臂轨迹执行 | `/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| 右臂轨迹执行 | `/right_joint_trajectory_controller/follow_joint_trajectory` | 同上 |
| 左右臂轨迹话题输入 | `/{left,right}_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` |
| 夹爪轨迹执行（上游 bringup） | `/{left,right}_gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| 直接位置输入（切换控制器后） | `/{left,right}_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray`，七个位置值 |
| 关节状态 | `/joint_states` | `sensor_msgs/msg/JointState` |
| 坐标变换 | `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` |

`robot_controller:=forward_position_controller` 会改为启动左右位置直通控制器。默认只激活轨迹控制器；两者争用相同 position 接口，应通过 controller manager 切换。YAML 声明了速度直通控制器，但 launch 的 choices 只有轨迹与位置直通，且底层固定的非零 Kp 仍会产生位置反馈作用，不能仅切到 velocity 接口就当作纯速度控制。

默认 `allow_partial_joints_goal: false`，手臂轨迹需带齐七个关节。夹爪只有一个主动控制关节 `openarm_{left,right}_finger_joint1`，其余联动由模型表达。

## OpenArmHW 的生命周期与控制周期

源码：`src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp`。

1. `on_init()` 注册七轴和可选夹爪，保存驱动 `MotorLinkStats` 的引用。ros2_control xacro 参数 `feedback_timeout_ms` 默认 20 ms，可在每个系统的 preset 中覆盖。
2. 配置时查询各轴状态，`INACTIVE` 期间以反馈时限的一半为间隔继续查询，间隔最长 10 ms。`on_activate()` 非阻塞地读取已到达的反馈。所有轴的样本均新鲜且状态可用时，锁存实测位置并发送使能。缺轴或反馈过期时当次激活失败，日志列出轴名。
3. 激活后，各轴须在 300 ms 内回报 `ENABLED`。周期 `read()` 按帧的内核接收时间检查逐轴超时。默认 `stop` 在使能确认超时、反馈过期或电机故障时撤销整侧命令权。`warn` 用于诊断，反馈中断后控制器仍可读到旧值。
4. MIT bringup 将真机两侧硬件的初始状态设为 `INACTIVE`。在管理器周期查询反馈后，`activate_hardware` 调用 `set_hardware_component_state`，每 50 ms 重试尚未成功的一侧，激活总预算 2 s。两侧均激活后保持实测姿态，再由 spawner 激活七个控制器。超时则关闭 launch，驱动日志给出缺轴名。GenericSystem 直接启动 spawner。默认 `home:=true` 时，`openarm_home` 从实测关节位置同步回零。`home:=false` 跳过此步。控制器在 `update()` 中计算目标和增益，由硬件 `write()` 发送 MIT 命令。
5. `stop`、停用和关机都先撤销整侧命令权并向各轴发送失能帧。后台每 10 ms 向未确认轴重试，最多 300 ms，逐轴记录 `DISABLED confirmed` 或 `DISABLED unconfirmed`。

MIT 命令包含位置目标、速度目标、前馈力矩和 PD 增益；`write()` 本身不实现机械臂逆动力学或重力补偿，也没有在该函数内计算最终电机力矩。默认位置控制器只更新 `q_des`；其余命令缓冲初始化为零。

硬件头文件 `src/openarm_ros2/openarm_hardware/include/openarm_hardware/openarm_simple_hardware.hpp` 中的默认电机配置：

- 关节 1、2：DM8009；3、4：DM4340；5、6、7：DM4310；夹爪：DM4310。
- 关节发送 ID：`0x01…0x07`；接收 ID：`0x11…0x17`；夹爪：`0x08 / 0x18`。左右臂使用独立 CAN 接口，因此可使用相同 ID。
- 默认 Kp：`[70, 70, 70, 60, 10, 10, 10]`；Kd：`[2.75, 2.5, 2, 2, 0.7, 0.6, 0.5]`。描述包会把 YAML 增益写入 URDF 硬件参数，再由 `parse_config()` 覆盖默认值。
- 当前默认模型为 v1，增益文件为 `src/openarm_description/assets/arm/openarm_v1.0/config/control/control_gains.yaml`；v2 对应 `openarm_v2.0`。

夹爪增益命令以 `kp_hand` 和 `kd_hand` 初始化，`write()` 读取命令值下发 MIT。夹爪转换：`pinch_gripper` 使用关节角与电机角直接对应；`parallel_link` 使用 `joint / 0.044 × (-1.0472)` 的近似映射。硬件将电机的位置和速度除以有符号传动比、将力矩乘以该比值，作为 `/joint_states` 的关节测量。夹爪测量 effort 在 v1 为 N，在 v2 为 N·m。

## MoveIt 的职责与配置位置

`demo.launch.py` 使用 `MoveItConfigsBuilder`，明确加载对应 `config/openarm_v1.0/` 或 `config/openarm_v2.0/`：

- `openarm_bimanual.srdf`：`left_arm`、`right_arm`、`left_gripper`、`right_gripper` 规划组与碰撞排除。
- `kinematics.yaml`：左右臂均采用 KDL 运动学插件。
- `joint_limits.yaml`：规划速度/加速度限制。
- `moveit_controllers.yaml`：MoveItSimpleControllerManager 到 action server 的映射。
- demo 显式启用的规划管线是 `ompl`。读取 Pilz 笛卡尔限位文件不等于启用了 Pilz 规划管线。

MoveIt 生成轨迹并调用 action，ros2_control 负责周期执行，CAN 库负责电机协议。若要增加在线遥操作，可在控制器话题/action 接口接入；若要做完整力矩或阻抗控制，需要同时设计控制器、接口切换和底层增益策略。

## 上游入口需要注意的实际问题

1. **MoveIt 夹爪 action 不匹配。** 两个版本的 `moveit_controllers.yaml` 指向 `GripperCommand` / `gripper_cmd`，但 demo 实际读取的 bringup YAML 将夹爪加载为 `JointTrajectoryController`，提供的是 `FollowJointTrajectory` / `follow_joint_trajectory`。直接发送夹爪轨迹与 MoveIt 夹爪执行不是同一条接口。应统一两侧接口后再验证 MoveIt 夹爪执行。
2. **硬件激活只建立实测保持。** 回零程序等待两侧 JTC 返回，再依次发送左右夹爪目标并等待结果。各 action 返回后，程序按配置切换最终模式，随后报告 `Startup homing complete`。JTC 因容差中止或夹爪堵转时流程继续，等待超时时启动失败。
3. **模型版本不等于电机型号切换。** launch 支持 v1/v2，URDF 也传递 `arm_type`，但当前硬件 `parse_config()` 不读取该参数，始终使用头文件固定的电机型号与 CAN ID；实际硬件需单独核对。
4. **反馈超时的覆盖范围。** 逐轴超时检测只监测回包时效。电机故障码、指尖夹持力和机械到位误差仍需单独检查。
5. **命名空间支持不一致。** 普通 bringup 使用 `arm_prefix` 设置节点命名空间，默认 YAML 用 `/**/` 匹配；它不会改 URDF 的左右关节名或 TF frame ID。MoveIt demo 虽声明 `arm_prefix`，节点和 spawner 仍使用根命名空间。
6. **部分入口参数没有生效。** 普通 bringup 的 `description_file` 被传递但未用于选择实际 xacro，文件名由 `arm_type` 决定。独立 MoveIt 入口默认读取 `config/openarm_v1.0/`，传入 `arm_type:=v2.0` 可加载 v2 配置。

上述为源码审阅结论，安装工作没有自动改动这些控制行为。安装与启动见同目录的 [SETUP.zh-CN.md](SETUP.zh-CN.md) 和 [OPERATION.zh-CN.md](OPERATION.zh-CN.md)。
