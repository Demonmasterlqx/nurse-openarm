<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 MIT 前馈控制与 VR 遥操作

本仓库在 [OpenArm](https://github.com/enactic) 官方 `OpenArmHW` 硬件接口之上，用 ros2_control 实现带前馈的 MIT 关节控制。它支持 MoveIt 轨迹执行，也支持用 Meta Quest 头显（WebXR）做双臂遥操作，并可在头显里显示头部相机画面。

控制主机是一台 Intel N250 小主机（4 核），运行 PREEMPT_RT 内核。`controller_manager` 的控制频率是 1 kHz。仓库根目录既是 git 仓库，也是 colcon 工作区（Ubuntu 24.04，ROS 2 Jazzy）。

## 系统架构

```
                    ┌──────────────── VR 层：dora 数据流（vr_teleop/，uv 虚拟环境）────────────────┐
 Meta Quest 浏览器  │                                                                              │
  WebXR 页面 ◀─HTTPS 8443 / WebRTC─▶ webxr ──手柄目标──▶ ik ──关节目标──▶ ros2-bridge ──┐        │
   ▲ 视频轨          │                    ▲   (mink/MuJoCo)                    │            │        │
   │                 │   Orbbec 335 ─▶ camera (C++) ─H264─┘                    │ 实测关节   │        │
   │                 └──────────────────────────────────────────────────────────┼────────────┼────────┘
   │                                                                ROS 2 话题 │            ▼
   │   ┌───────────────────── 控制层：ROS 2 Jazzy / ros2_control 1 kHz（src/）───┼─────────────────────┐
   │   │  MoveIt ──FollowJointTrajectory──▶ 左/右 JTC ──链式参考──┐               │                     │
   │   │                    /{side}_mit_controller/reference ─────┼─▶ 左/右 MIT 控制器（重力·摩擦·科氏·  │
   │   │  GripperCommand / reference ──▶ 左/右夹爪控制器          │   惯量前馈 + 阻抗）                 │
   │   │                                     └──────────┬──────────┘                                  │
   │   │                                          OpenArmHW ──CAN FD──▶ 达妙电机（MIT 模式）         │
   │   └───────────────────────────────────────────────────────────────────────────────────────────────┘
```

- **控制层**（`src/`）：负责 1 kHz 实时关节控制。默认是 trajectory 模式，由 MoveIt 通过 JTC 驱动；遥操作时切到 teleop 模式，MIT 控制器直接订阅关节参考。[控制框架](docs/CONTROL_FRAMEWORK.zh-CN.md) · [MIT 控制器](src/openarm_mit_controller/README.md)
- **VR 层**（`vr_teleop/`）：在 dora 数据流里把头显位姿换算成手柄目标，求解 IK，再通过 bridge 发到 ROS 2。它不是 colcon 包，使用单独的 uv 虚拟环境。[VR 遥操作](vr_teleop/README.md)

## 文档

| 文档 | 内容 |
| --- | --- |
| [安装与环境](docs/SETUP.zh-CN.md) | 从全新的 Ubuntu 24.04 开始：硬件连接、RT 内核、ROS 2、子模块、VR 环境、相机、TLS 证书 |
| [启动与操作](docs/OPERATION.zh-CN.md) | 假硬件、真机、MoveIt、VR 遥操作、相机预览的完整启动步骤，以及 ROS 域约定 |
| [故障排查](docs/TROUBLESHOOTING.zh-CN.md) | 实际遇到过的问题、现象和处理办法 |
| [控制框架](docs/CONTROL_FRAMEWORK.zh-CN.md) | 上游控制框架梳理，以及 MIT 前馈控制链的设计 |
| [实时内核](docs/RT_KERNEL.zh-CN.md) | 内核配置、引导、实时权限和延迟实测 |
| [VR 遥操作](vr_teleop/README.md) | dataflow、坐标与夹爪约定、头部相机、验收测试 |
| [护理动作](docs/CARE_MOTIONS.zh-CN.md) | 预置护理动作的回放 |

## 快速开始（假硬件）

前提：已按[安装文档](docs/SETUP.zh-CN.md)编译好工作区，并建好 VR 虚拟环境。两个终端都在仓库根目录打开，并使用同一个测试 ROS 域。

```bash
# 终端 1：控制链（1 kHz controller_manager + 双臂 MIT + JTC + 夹爪）
cd /home/minipc/openarm && source setup.bash
export ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
```

```bash
# 终端 2：不接头显，用脚本让双手画圆 28 秒，验证整条遥操作链路
cd /home/minipc/openarm
ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST vr_teleop/scripts/run.sh v1 scripted --stop-after 28s
```

接真机、接头显、显示相机画面的步骤见[启动与操作](docs/OPERATION.zh-CN.md)。

## 控制律

在 impedance 模式下，每个关节的输出力矩为：

```
τ = kp·(q_d − q) + kd·(q̇_d − q̇) + τ_ff
τ_ff = clamp( g(q)·s_g + C(q,q̇)·s_c + f(q̇)·s_f + s_s·Fs·tanh((q_d−q)/es) + diag(M(q))·q̈_d·s_m , ±τ_max )
```

动力学部分复用 `openarm_teleop` 的 KDL `Dynamics` 类，速度摩擦模型和系数取自 teleop 的 follower 配置。用 `ros2 run openarm_mit_bringup openarm_mode <模式>` 切换模式：

| 模式 | 双臂 | 双夹爪 |
| --- | --- | --- |
| `trajectory`（默认） | JTC 经链式参考接口驱动 MIT，供 MoveIt 使用 | 常驻控制器接收 `~/gripper_cmd` |
| `teleop` | MIT 直接订阅 `/{side}_mit_controller/reference` | 同一个控制器接收 `~/reference` |
| `impedance`（默认控制律） | 跟踪当前参考，开启阻抗和各项前馈 | 不变 |
| `gravity`（拖动示教） | kp=0，小阻尼，只保留重力和速度摩擦前馈 | 不变 |

`trajectory` 和 `teleop` 之间用一次 STRICT 请求切换两侧 JTC。`gravity` 和 `impedance` 分别向两侧 MIT 发服务请求。从 gravity 切回 impedance 时，会恢复 JTC 原来的保持点或 `~/reference` 收到的最后一个值，所以拖动之后要先对齐参考；遥操作期间不要切到 gravity。[切换步骤](src/openarm_mit_bringup/README.md#拖动示教与恢复阻抗)

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/openarm_mit_controller/` | 可链式的 MIT 前馈控制器插件 |
| `src/openarm_control_msgs/` | 控制律切换服务 `SetControlMode` |
| `src/openarm_gripper_controller/` | 单关节夹爪：action、流式参考、限速、力限钳位 |
| `src/openarm_mit_bringup/` | 控制器配置、launch（只启动控制链 / 加 MoveIt）、`openarm_mode` 模式切换、假硬件冒烟测试 |
| `src/openarm_care_motions/` | 护理动作回放 |
| `src/openarm_ros2/` | 子模块：官方 OpenArmHW 等，加了 `kp`/`kd` 命令接口 |
| `src/openarm_description/` | 子模块：URDF/xacro，在 ros2_control 中声明 `kp`/`kd` 接口 |
| `src/openarm_mit_controller/third_party/openarm_teleop/` | 子模块：只用其中的 `Dynamics` 类，补丁改为预分配缓冲区 |
| `vr_teleop/` | VR 遥操作：uv 环境、dora 数据流、ROS 2 桥接、头部相机节点 |
| `vr_teleop/third_party/dora-openarm-webxr/` | 子模块：官方 WebXR dora 节点 |
| `docs/` | 本仓库的文档 |
| `setup.bash` | 加载 ROS 2 Jazzy 和本工作区 |

`build/`、`install/`、`log/`、`setup_logs/`、`processing/` 不纳入版本控制。其中 `processing/` 存放任务说明和验证记录。

## 子模块分支

四个子模块都带本地补丁，分支名都是 `doctor-openarm`。它们的 remote 仍指向上游，提交只保存在本机。要推送，先建 fork，再改 `.gitmodules` 里的 URL。

| 子模块 | 改动 |
| --- | --- |
| `src/openarm_ros2` | 臂和夹爪的增益接口、逐轴反馈超时、从实测位置回零 |
| `src/openarm_description` | OpenArmHW 和对应假硬件中，臂与夹爪关节都声明 `kp`/`kd` |
| `.../third_party/openarm_teleop` | `Dynamics` 复用预分配的 KDL 缓冲区 |
| `vr_teleop/third_party/dora-openarm-webxr` | v1 末端执行器映射、Quest Pro 手柄型号 |

## 现状

- **实时性**：v1 真机此前已通过 MIT 保持、单关节运动、MoveIt 执行和脚本遥操作，每路 CAN 约 8k 帧/s。空载 cyclictest 最大延迟 35 µs，`ros2_control_node` 以 SCHED_FIFO 50 运行并锁页。MIT 控制器的 `update` 已验证全程零堆分配。
- **VR**：Quest Pro 已接入，修复了 Quest Pro 手柄型号的识别问题。头部相机在核显上做 H264 硬件编码，在假硬件上开视频遥操作时 reference 约 158 Hz。VR 坐标系已经发布到 TF，可以在 RViz 里查看。在头显里看视频画面、开着视频操作真机，这两项还没实测。
- **待标定**：重力比例、拖动阻尼、右臂 joint2 静摩擦、v1 夹爪的到位力矩和堵转力矩。科氏力和惯量前馈默认关闭。
