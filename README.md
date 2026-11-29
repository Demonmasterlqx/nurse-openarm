<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 MIT 前馈控制与 VR 遥操作

本仓库在 [OpenArm](https://github.com/enactic) 官方 `OpenArmHW` 硬件接口之上，用 ros2_control 实现带前馈的 MIT 关节控制。它支持 MoveIt 轨迹执行，也支持用 Meta Quest 头显（WebXR）做双臂遥操作，并可在头显里显示头部相机画面。

控制主机是一台 Intel N250 小主机（4 核），运行 PREEMPT_RT 内核。`controller_manager` 的控制频率是 1 kHz。仓库根目录既是 git 仓库，也是 colcon 工作区（Ubuntu 24.04，ROS 2 Jazzy）。

## 系统架构

```mermaid
flowchart LR
    camera[头部相机] -->|H264| webxr[WebXR]
    quest[Quest] <--> webxr
    webxr --> pub[vr-ros2-pub]
    pub -->|"/vr/{side}/target"| ik[openarm_vr_ik]
    states["/joint_states"] --> ik
    subgraph bringup [MIT bringup 默认启动]
        ik -->|关节轨迹| jtc[JTC]
        jtc --> mit[MIT]
        ik -->|开度| gripper[夹爪控制器]
    end
    moveit[MoveIt] -->|FollowJointTrajectory| jtc
    mit --> hw[OpenArmHW]
    gripper --> hw
```

双臂的 VR 目标由 ROS 2 包 `openarm_vr_ik` 求解，结果通过轨迹话题发送给 JTC，夹爪开度直接发给夹爪控制器。直接 MoveIt 执行经 action 驱动同一对 JTC，会绕过运动租约。两种输入都使用 1 kHz 的 JTC → MIT 控制链。[控制框架](docs/CONTROL_FRAMEWORK.zh-CN.md) · [VR 遥操作](vr_teleop/README.md)

## 文档

| 文档 | 内容 |
| --- | --- |
| [安装与环境](docs/SETUP.zh-CN.md) | 从全新的 Ubuntu 24.04 开始：硬件连接、RT 内核、ROS 2、VR 环境、相机、TLS 证书 |
| [启动与操作](docs/OPERATION.zh-CN.md) | 假硬件、真机、MoveIt、VR 遥操作、相机预览的完整启动步骤 |
| [故障排查](docs/TROUBLESHOOTING.zh-CN.md) | 实际遇到过的问题、现象和处理办法 |
| [控制框架](docs/CONTROL_FRAMEWORK.zh-CN.md) | 上游控制框架梳理，以及 MIT 前馈控制链的设计 |
| [实时内核](docs/RT_KERNEL.zh-CN.md) | 内核配置、引导、实时权限和延迟实测 |
| [VR 遥操作](vr_teleop/README.md) | dataflow、坐标与夹爪约定、头部相机、验收测试 |
| [护理动作](docs/CARE_MOTIONS.zh-CN.md) | 预置护理动作的回放 |

## 快速开始（假硬件）

先按[安装文档](docs/SETUP.zh-CN.md)构建工作区和 VR 虚拟环境。各终端均从仓库根目录运行。

```bash
# 终端 1 启动控制链和常驻 IK
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
```

```bash
# 终端 2 启动脚本目标。回零完成后，在另一终端请求使能
source setup.bash
ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1 ik:=false scripted:=true
```

```bash
source setup.bash
ros2 topic pub --once /vr/enable_request std_msgs/msg/Bool '{data: true}'
```

## 真机启动

1. 清空双臂的运动空间，再给两臂上电。检查 `can1`、`can0` 均为 UP，并确认每侧 8 个电机都有回包。首次上电或更改参数后，先单臂低增益复测。

   ```bash
   ip -br link | grep can
   openarm-can-health can1 3 8
   openarm-can-health can0 3 8
   ```

2. 在终端 1 启动 v1 控制链和 IK。**`use_fake_hardware` 默认是 `true`，真机必须显式传 `false`。硬件首拍保持实测姿态，七个控制器激活后，默认持启动预留租约向双臂和夹爪发送归零目标。回零程序等待各 action 返回，不判定实际到位，也不检查路径碰撞，先清空双臂运动范围和夹爪。`home:=false` 跳过回零。运行期反馈超时默认停机并失能该侧。**

   ```bash
   source setup.bash
   ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=false
   ```

3. 等 `openarm_home` 输出 `Startup homing complete`，在终端 2 确认 7 个控制器均为 `active`（关节状态广播器、两侧 MIT、两侧 JTC 和两侧夹爪）。结束正在执行的轨迹，保持默认的 trajectory 模式。用 USB 连接头显，转发端口并启动 WebXR。需要头部视频时将 `webxr` 换成 `webxr_camera`，头显须能通过局域网访问主机。

   ```bash
   source setup.bash
   ros2 control list_controllers
   adb reverse tcp:8443 tcp:8443
   vr_teleop/scripts/run.sh v1 webxr
   ```

4. 在头显浏览器打开 `https://localhost:8443/`，唤醒两个手柄并点击 **Start**，再按右手 **B** 请求使能。移动手柄控制同侧手臂，扳机从释放到按到底对应夹爪从全开到全闭。
5. 按一次右手 **B** 暂停遥操作，头显会话和视频继续运行。IK 向两侧 JTC 各发一次零速终点后停止输出，此时可执行 MoveIt 轨迹。结束轨迹后，再按一次 **B**，双手目标新鲜时 IK 从实测位置重新接管。关闭系统时先在终端 2 按 Ctrl+C 结束 dataflow，再关闭 bringup。

需要 MoveIt 时，在第 2 步选用自带控制链和 IK 的 `openarm_mit_moveit.launch.py`，详见[启动与操作](docs/OPERATION.zh-CN.md#加-moveit)。

## 控制律

在 impedance 模式下，每个关节的输出力矩为：

```
τ = kp·(q_d − q) + kd·(q̇_d − q̇) + τ_ff
τ_ff = clamp( g(q)·s_g + C(q,q̇)·s_c + f(q̇)·s_f + s_s·Fs·tanh((q_d−q)/es) + diag(M(q))·q̈_d·s_m , ±τ_max )
```

动力学部分复用 `openarm_teleop` 的 KDL `Dynamics` 类，速度摩擦模型和系数取自 teleop 的 follower 配置。用 `ros2 run openarm_mit_bringup openarm_mode <模式>` 切换模式：

| 模式 | 双臂 | 双夹爪 |
| --- | --- | --- |
| `trajectory`（默认） | MoveIt 和 VR 共用 JTC，经链式接口驱动 MIT | 常驻控制器接收 `~/gripper_cmd` 与 `~/reference` |
| `teleop` | MIT 直接订阅 `/{side}_mit_controller/reference` | 同一个控制器接收 `~/reference` |
| `impedance`（默认控制律） | 跟踪当前参考，开启阻抗和各项前馈 | 不变 |
| `gravity`（拖动示教） | kp=0，小阻尼，只保留重力和速度摩擦前馈 | 不变 |

`trajectory` 和 `teleop` 之间以 `bringup` 持租，用一次 STRICT 请求切换两侧 JTC。`gravity` 和 `impedance` 分别向两侧 MIT 发服务请求。从 gravity 切回 impedance 前，链式 JTC 由 CLI 对齐，独立 MIT 在控制器内对齐实测姿态，并分别报告两侧实际控制律。遥操作期间先暂停参考发布。[切换步骤](src/openarm_mit_bringup/README.md#拖动示教与恢复阻抗)

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/openarm_mit_controller/` | 可链式的 MIT 前馈控制器插件 |
| `src/openarm_control_msgs/` | `ExecuteCareMotion` action、控制权申请与释放、模式切换服务、运动状态与 VR 目标消息 |
| [`src/openarm_vr_ik/`](src/openarm_vr_ik/README.md) | 随 bringup 启动的双臂 IK、模型参数与可单独启动的脚本目标节点 |
| `src/openarm_gripper_controller/` | 单关节夹爪：action、流式参考、限速、力限钳位 |
| `src/openarm_mit_bringup/` | 控制器配置、控制链与 IK 的两个 launch 入口（可加 MoveIt）、`openarm_mode` 模式切换、假硬件冒烟测试 |
| `src/openarm_care_motions/` | 护理动作服务、播放器与离线预览 |
| `src/openarm_command_gateway/` | VR 与护理动作共享的双臂租约 |
| `src/openarm_ros2/` | 上游代码：官方 OpenArmHW 等，加了 `kp`/`kd` 命令接口 |
| `src/openarm_description/` | 上游代码：URDF/xacro，在 ros2_control 中声明 `kp`/`kd` 接口 |
| `src/openarm_mit_controller/third_party/openarm_teleop/` | 上游代码：只用其中的 `Dynamics` 类，补丁改为预分配缓冲区 |
| `vr_teleop/` | VR 遥操作：uv 环境、dora 数据流、ROS 2 桥接、头部相机节点 |
| `vr_teleop/third_party/dora-openarm-webxr/` | 上游代码：官方 WebXR dora 节点 |
| `docs/` | 本仓库的文档 |
| `setup.bash` | 加载 ROS 2 Jazzy 和本工作区 |

`build/`、`install/`、`log/`、`setup_logs/`、`processing/` 不纳入版本控制。其中 `processing/` 存放任务说明和验证记录。

## 上游代码的本地补丁

这四个目录原本是子模块，现在已连同完整历史并入主仓库，由主仓库直接管理，没有 `.gitmodules`。用 `git log` 可以查到上游提交和本地补丁。要同步上游，在主仓库执行 `git fetch <上游 URL> <分支>`，再执行 `git merge -X subtree=<目录> FETCH_HEAD`。

| 目录 | 相对上游的改动 |
| --- | --- |
| `src/openarm_ros2` | 臂和夹爪的增益接口、逐轴反馈超时、激活时保持实测位置 |
| `src/openarm_description` | OpenArmHW 和对应假硬件中，臂与夹爪关节都声明 `kp`/`kd` |
| `.../third_party/openarm_teleop` | `Dynamics` 复用预分配的 KDL 缓冲区 |
| `vr_teleop/third_party/dora-openarm-webxr` | v1 末端执行器映射、Quest Pro 手柄型号 |

## 现状

- **实时性**：v1 真机此前已通过 MIT 保持、单关节运动、MoveIt 执行和脚本遥操作，每路 CAN 约 8k 帧/s。空载 cyclictest 最大延迟 35 µs，`ros2_control_node` 以 SCHED_FIFO 50 运行并锁页。MIT 控制器的 `update` 已验证全程零堆分配。
- **VR**：Quest Pro 已接入，修复了 Quest Pro 手柄型号的识别问题。头部相机在核显上做 H264 硬件编码，在假硬件上开视频遥操作时 reference 约 158 Hz。VR 坐标系已经发布到 TF，可以在 RViz 里查看。在头显里看视频画面、开着视频操作真机，这两项还没实测。
- **待标定**：重力比例、拖动阻尼、右臂 joint2 静摩擦、v1 夹爪的到位力矩和堵转力矩。科氏力和惯量前馈默认关闭。
