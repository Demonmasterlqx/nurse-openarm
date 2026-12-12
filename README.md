<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 MIT 前馈控制与 VR 遥操作

本仓库在 [OpenArm](https://github.com/enactic) 官方 `OpenArmHW` 硬件接口之上，用 ros2_control 实现带前馈的 MIT 关节控制。它支持 MoveIt 轨迹执行，也支持用 Meta Quest 头显（WebXR）做双臂遥操作，并可在头显里显示头部相机画面。

控制主机是一台 Intel N250 小主机（4 核），运行 PREEMPT_RT 内核。`controller_manager` 的控制频率是 1 kHz。仓库根目录既是 git 仓库，也是 colcon 工作区（Ubuntu 24.04，ROS 2 Jazzy）。

## 系统架构

图中“车载”均指主机 `linge-umi-nux-14`。**应用层、ROS 2 功能与感知层、ros2_control 实时与驱动层**都在这台主机上运行。

### 对话与工具派发

```mermaid
---
config:
  flowchart: {nodeSpacing: 20, padding: 8, subGraphTitleMargin: {bottom: 10}}
---
flowchart TB
    mic[车载麦克风] -->|16 kHz PCM| qwen
    cloud[云端 · Qwen 实时语音] <-->|"WSS · 音频、图文、工具调用与结果"| qwen
    qwen -->|24 kHz PCM| speaker[车载扬声器]
    mic -->|本地断句| pipeline
    pipeline <-->|语音识别| asr[腾讯云 ASR]
    pipeline <-->|文字与工具调用| llm[DeepSeek · Chat Completions]
    speech <-->|语音合成| tts[腾讯云 TTS]
    speech -->|播放| speaker
    web["操作员浏览器<br/>WebSocket /ws"] <-->|"发送 text、cancel_motion<br/>接收 event 和 cancel_result"| agent
    subgraph app [车载 · 应用层]
        qwen[后端 qwen] <-->|转写与工具调用| agent["Agent 按 profile 派发<br/>ToolRegistry · TaskManager"]
        pipeline[后端 pipeline] <-->|转写与工具调用| agent
        agent -->|speak| speech[本地播报]
        agent <-->|remember / forget| memory[可选本地记忆]
    end
    agent -.->|call_caregiver| hook[外部 · 已配置的护理员 webhook]
```

### 双臂运动与反馈

```mermaid
---
config:
  flowchart: {nodeSpacing: 20, rankSpacing: 44, padding: 8, wrappingWidth: 300, subGraphTitleMargin: {bottom: 10}}
---
flowchart TB
    agent[车载 · 应用层 TaskManager] -->|"默认 wave、salute<br/>hug 仅限 demo<br/>启动子进程"| care
    care -->|"stdout · JSON 进度与结果"| agent
    agent -.->|"demo 可选 move_arm<br/>/openarm/execute_skill"| skill
    quest[操作员 · Quest WebXR] -->|手柄位姿| bridge
    subgraph ros [车载 · ROS 2 功能层]
        care[care_motion_player --json]
        skill[skill_server] -->|/move_action| move[MoveIt]
        bridge[vr-ros2-pub] -->|"/vr/webxr/{side}/target"| ik[openarm_vr_ik]
    end
    care -->|~/joint_trajectory| jtc
    move -->|~/follow_joint_trajectory| jtc
    ik -->|~/joint_trajectory| jtc
    subgraph rt [车载 · 实时与驱动层]
        jtc[ros2_control 左右臂 JTC] -->|1 kHz 链式参考| mit[左右臂 MIT]
        mit --> hw[OpenArmHW]
        mit -.-> mock["mock · 每侧一个 GenericSystem"]
        hw -->|关节反馈| jsb["joint_state_broadcaster<br/>另发四个被动车轮关节零位供显示"]
        mock -->|模拟反馈| jsb
    end
    hw <-->|"CAN 左 can1、右 can0"| arms["实体双臂 · 每侧七轴<br/>双手固定在腕部"]
    jsb -->|"真机 /openarm/raw_joint_states"| filter["车载 ROS 2 · measured_joint_states<br/>过滤未知关节位置"]
    filter -->|/joint_states| users["动作反馈 · 播放器、IK、MoveIt<br/>应用层 · Agent 机器人状态"]
    jsb -->|"mock 直发 /joint_states"| users
```

图中 `~` 代表 `/{side}_joint_trajectory_controller`，`{side}` 为 `left` 或 `right`。手动回零也走 `~/follow_joint_trajectory`。切换来源前请先结束当前轨迹，发起进程异常退出后，已提交的长轨迹可能继续执行。

Agent 把任务进度作为 `event` 推送给浏览器。收到 `cancel_motion` 时，TaskManager 通过关闭播放器的 stdin 请求停止护理动作。

### 表情与感知

车载 ROS 2 的 `head_camera` 和 `thermal_camera` 分别采集 RGB 和 TI2 数据。网页操作台同屏显示热像、原色 RGB、带逐脸面温的原色 RGB 和 Agent 对话。

```mermaid
---
config:
  flowchart: {nodeSpacing: 20, rankSpacing: 44, padding: 8, wrappingWidth: 330}
---
flowchart TB
    rgb[实体 · 头部 RGB 相机] --> image["车载 ROS 2 感知层<br/>/head_camera/color/image_raw/compressed"]
    ti[实体 · TI2] --> heat["车载 ROS 2 感知层<br/>/thermal/temperature"]
    heat --> fusion[车载 · thermal_fusion]
    image --> fusion
    fusion --> annotated["/thermal_fusion/rgb_faces/compressed"]
    heat -->|热像| ui[车载应用层 · 网页服务]
    image -->|原色 RGB| ui
    annotated -->|逐脸面温 RGB| ui
    ui -->|"三路独立 WebSocket<br/>/media/thermal · /media/rgb · /media/faces"| web["操作员 · 网页操作台<br/>三路画面与 Agent 对话"]
    image --> video["车载 · 视频桥<br/>openarm-ros-camera"]
    video -.->|可选 H.264 / WebRTC| quest[操作员 · Quest]
    image -->|camera 按需取一帧 JPEG| agent[车载 · 应用层 Agent]
    agent -->|"set_face_expression<br/>/openarm/face/set_expression"| face["车载 ROS 2 功能层<br/>openarm_face 节点内独立串口"]
    face -.-> fake["车载 fake<br/>仅记录表情"]
    face -->|"USB 串口 9600 波特<br/>单个 ASCII 字符 0～4"| led["实体 · Arduino Uno<br/>驱动 LED"]
```

网页预览不轮询 HTTP：每路新帧先发 JSON 元数据，再发二进制画面，浏览器处理后回 `ack`。`/sensors/{name}` 仍可用 HTTP 取单帧；对话和操作指令走单独的 `/ws`。

`thermal_fusion` 另发标定叠加图 `/thermal_fusion/image/compressed` 和逐脸数据 `/thermal_fusion/faces`。[无相机样例回放](docs/OPERATION.zh-CN.md#无相机样例回放)

用户说“请让脸部屏幕显示微笑”，Agent 通过 `set_face_expression` 工具向 `/openarm/face/set_expression` 服务请求 `smile`，`openarm_face` 向 Uno 写入字符 `2`。真机的 `submitted` 表示本地串口写入完成，Uno 无回执。fake 在内存中记录表情后返回 `submitted`。

两个 MIT 入口默认启动 VR IK 和表情服务。表情驱动沿用 `use_fake_hardware`，串口 `face_serial_port` 默认 `/dev/ttyOpnenArmFacePort`。独立运行表情驱动时传 `face:=false`。[控制框架](docs/CONTROL_FRAMEWORK.zh-CN.md) · [VR 遥操作](vr_teleop/README.md) · [表情服务](src/openarm_face/README.md)

## 文档

| 文档 | 内容 |
| --- | --- |
| [安装与环境](docs/SETUP.zh-CN.md) | 从全新的 Ubuntu 24.04 开始：硬件连接、RT 内核、ROS 2、VR 环境、相机、TLS 证书 |
| [启动与操作](docs/OPERATION.zh-CN.md) | 假硬件、真机、MoveIt、VR 遥操作、相机预览的完整启动步骤 |
| [故障排查](docs/TROUBLESHOOTING.zh-CN.md) | 实际遇到过的问题、现象和处理办法 |
| [控制框架](docs/CONTROL_FRAMEWORK.zh-CN.md) | 上游控制框架梳理，以及 MIT 前馈控制链的设计 |
| [实时内核](docs/RT_KERNEL.zh-CN.md) | 内核配置、引导、实时权限和延迟实测 |
| [VR 遥操作](vr_teleop/README.md) | dataflow、坐标与接管约定、头部相机、验收测试 |
| [RGB / TI2 融合](src/openarm_thermal_fusion/README.md) | 头部相机共享、模型来源、配对回放；[启动与手动标定](docs/OPERATION.zh-CN.md#3-头部相机预览) |
| [护理动作](docs/CARE_MOTIONS.zh-CN.md) | 预置护理动作的回放 |
| [养老院双臂舞会](docs/DANCE_SHOW.zh-CN.md) | 十支舞、原创配乐、连演与录像 |

## 启动护理对话

语音后端二选一：

- `--backend qwen`：通过 Qwen 实时 WebSocket 在同一会话中完成转写、语音回复和工具调用。
- `--backend pipeline`：腾讯云识别用户语音，DeepSeek 决定如何回复、是否调用工具。需要说话时，DeepSeek 调用 `speak`，经腾讯云合成后播放，不直接朗读模型输出。

启动 DeepSeek / 腾讯云护理语音前，按 `conversation_app/.env.example` 配置 `conversation_app/.env` 中的 `CHAT_*` 和 `TENCENT_*`。若所选角色启用了 `call_caregiver`，启动前还须设置 `CAREGIVER_WEBHOOK_URL`。只有让 `pipeline` 用 `camera` 解读画面时，才需配置已开通 `qwen3-vl-plus` 的 Qwen 工作空间；语音对话和网页预览不需要它。

在控制主机上从仓库根目录运行：

```bash
source setup.bash
cd conversation_app
uv run --extra audio nurse-conversation --backend pipeline --profile nurse --ui-port 2321
```

麦克风和扬声器都接在控制主机上，浏览器不采音。在同一可信局域网的操作员电脑上，打开启动日志 `Web UI` 行中的局域网地址（不是 `127.0.0.1`），即可输入文字、查看对话和画面。

仅对话不必启动真机控制链；需要双臂动作、表情或相机画面时，再启动对应的 ROS 节点。语言、角色、对话日志总大小和操作台控件见[护理对话应用说明](conversation_app/Readme.md)。

## 快速开始（假硬件）

首次安装请按[安装文档](docs/SETUP.zh-CN.md)构建工作区和 VR 环境；已有工作区拉取整车模型后请按[已有工作区迁移](docs/SETUP.zh-CN.md#已有工作区迁移)刷新安装。各终端均从仓库根目录运行。

```bash
# 终端 1 启动假硬件控制链、常驻 IK 和模拟表情服务
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true input_source:=scripted camera:=false
```

```bash
# 终端 2 验证模拟表情服务，再启动脚本目标
source setup.bash
ros2 service call /openarm/face/set_expression openarm_control_msgs/srv/SetFaceExpression '{expression: smile}'
ros2 launch openarm_vr_ik vr_ik.launch.py ik:=false scripted:=true
```

```bash
# 终端 3 请求 VR 接管
source setup.bash
ros2 topic pub --once /vr/enable_request std_msgs/msg/Bool '{data: true}'
```

## 真机启动

1. 清空双臂的运动空间，再给两臂上电。检查 `can1`、`can0` 均为 UP，并确认每侧 7 个电机都有回包。首次上电或更改参数后，先单臂低增益复测。

   ```bash
   ip -br link | grep can
   openarm-can-health can1 3 7
   openarm-can-health can0 3 7
   ```

2. 在终端 1 启动护理车控制链、IK 和头部相机。真机须显式传入 `use_fake_hardware:=false`。不需要相机或已独立启动时加 `camera:=false`。启动时电机失能，承托好双臂。运行期反馈超时默认失能该侧。

   ```bash
   source setup.bash
   ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=false
   ```

3. 在终端 2 请求电机使能，确认左右反馈均为 `enabled`，再确认 5 个控制器均为 `active`（关节状态广播器、两侧 MIT、两侧 JTC）。结束正在执行的轨迹，确认两侧 MIT 均为链式。用 USB 连接头显，转发端口并启动 WebXR。需要头部视频时将 `webxr` 换成 `webxr_camera`，头显须能通过局域网访问主机。

   ```bash
   source setup.bash
   ros2 run openarm_mit_bringup openarm_enable enable
   ros2 control list_controllers
   adb reverse tcp:8443 tcp:8443
   vr_teleop/scripts/run.sh webxr
   ```

4. 在头显浏览器打开 `https://localhost:8443/`，唤醒两个手柄并点击 **Start**，再按右手 **B** 请求使能。平移、旋转手柄控制同侧腕部的位置和姿态。
5. 按一次右手 **B** 暂停遥操作，头显会话和视频继续运行。IK 向两侧 JTC 各发一次零速终点后停止输出，此时可执行 MoveIt 轨迹。结束轨迹后，再按一次 **B**，双手目标新鲜时 IK 从实测位置重新接管。关闭系统时先结束 dataflow，承托双臂，执行 `ros2 run openarm_mit_bringup openarm_enable disable` 后再关闭 bringup。

需要 MoveIt 时，在第 2 步选用自带控制链和 IK 的 `openarm_mit_moveit.launch.py`，详见[启动与操作](docs/OPERATION.zh-CN.md#加-moveit)。

## 控制律

在 impedance 模式下，每个关节的输出力矩为：

```
τ = kp·(q_d − q) + kd·(q̇_d − q̇) + τ_ff
τ_ff = clamp( g(q)·s_g + C(q,q̇)·s_c + f(q̇)·s_f + s_s·Fs·tanh((q_d−q)/es) + diag(M(q))·q̈_d·s_m , ±τ_max )
```

动力学部分参考 `openarm_teleop` 的 KDL `Dynamics` 类，速度摩擦模型和系数取自 teleop 的 follower 配置。用 `ros2 run openarm_mit_bringup openarm_mode <模式>` 切换模式：

| 模式 | 双臂 |
| --- | --- |
| `impedance`（默认控制律） | 跟踪当前参考，开启阻抗和各项前馈 |
| `gravity`（拖动示教） | kp=0，小阻尼，只保留重力和速度摩擦前馈 |

从 gravity 切回 impedance 时，CLI 将链式 JTC 对齐到实测姿态。直发 MIT 只供调试和标定使用。[调试入口与示教](src/openarm_mit_bringup/README.md#调试用-mit-直发)

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/openarm_mit_controller/` | 可链式的 MIT 前馈控制器插件 |
| `src/openarm_control_msgs/` | `ExecuteSkill` action、模式切换服务、运动状态与 VR 目标消息 |
| [`src/openarm_face/`](src/openarm_face/README.md) | Arduino Uno 表情服务与模拟后端 |
| [`src/openarm_vr_ik/`](src/openarm_vr_ik/README.md) | 随 bringup 启动的双臂 IK、模型参数与可单独启动的脚本目标节点 |
| `src/openarm_gripper_controller/` | 供配有活动夹爪的其他机型使用的通用控制器 |
| `src/openarm_mit_bringup/` | 控制器配置、控制链与 IK 的两个 launch 入口（可加 MoveIt）、`openarm_mode` 模式切换、假硬件冒烟测试 |
| `src/openarm_care_motions/` | 护理动作 topic 播放器与离线预览 |
| `src/openarm_ros2/` | 上游代码：官方 OpenArmHW 等，加了 `kp`/`kd` 命令接口 |
| [护理车模型](src/nursing_openarm_model/README.md) | `urdf/nursing_openarm.urdf` 提供整车几何。运行 `ros2 launch nursing_openarm_model display.launch.py` 可单独预览 |
| `src/openarm_mit_controller/third_party/openarm_teleop/` | 上游代码：保留 KDL 动力学实现和 follower 摩擦系数供参考 |
| `vr_teleop/` | VR 遥操作：uv 环境、dora 数据流、ROS 2 桥接、头部相机节点 |
| `vr_teleop/third_party/dora-openarm-webxr/` | 上游代码：官方 WebXR dora 节点 |
| `docs/` | 本仓库的文档 |
| `setup.bash` | 加载 ROS 2 Jazzy 和本工作区 |

`build/`、`install/`、`log/`、`setup_logs/`、`processing/` 不纳入版本控制。其中 `processing/` 存放任务说明和验证记录。

## 上游代码的本地补丁

以下目录的上游历史和本地补丁由主仓库管理，可用 `git log -- <目录>` 查看。护理车 CAD 与双臂网格的来源和许可见[模型说明](src/nursing_openarm_model/README.md#资源来源)。

| 目录 | 相对上游的改动 |
| --- | --- |
| `src/openarm_ros2` | 手臂增益接口、逐轴反馈超时、激活时保持实测位置 |
| `.../third_party/openarm_teleop` | `Dynamics` 复用预分配的 KDL 缓冲区 |
| `vr_teleop/third_party/dora-openarm-webxr` | 固定手腕部位姿映射、Quest Pro 手柄型号 |

## 现状

- **实时性**：迁移前的真机已通过 MIT 保持、单关节运动、MoveIt 执行和脚本遥操作，每路 CAN 约 8k 帧/s。空载 cyclictest 最大延迟 35 µs，`ros2_control_node` 以 SCHED_FIFO 50 运行并锁页。MIT 控制器的 `update` 已验证全程零堆分配。
- **VR**：Quest Pro 已接入，修复了 Quest Pro 手柄型号的识别问题。头部相机在核显上做 H264 硬件编码，迁移前在假硬件上开视频遥操作时 reference 约 158 Hz。VR 坐标系已经发布到 TF，可以在 RViz 里查看。在头显里看视频画面、开着视频操作真机，这两项还没实测。
- **待标定**：重力比例、拖动阻尼、右臂 joint2 静摩擦。科氏力和惯量前馈默认关闭。
