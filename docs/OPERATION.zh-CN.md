<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 启动与操作

所有命令都在仓库根目录 `/home/minipc/openarm` 下执行。首次安装见[安装与环境](SETUP.zh-CN.md)。从旧工作区拉取护理车模型后，先完成[已有工作区迁移](SETUP.zh-CN.md#已有工作区迁移)。

## 1. 控制链

### 假硬件

```bash
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true camera:=false
```

### 真机

**注意：`use_fake_hardware` 的默认值是 `true`。接真机必须显式写成 `false`。**

启动前确认：

1. `ip -br link | grep can`：`can1`、`can0` 都是 UP。
2. 清空双臂运动空间，承托双臂，再给驱动器上电。可用 `openarm-can-health can1 3 7` 和对应的 `can0` 命令核对两侧各 7 个电机。缺轴时可以启动控制管理器并读取在线轴的反馈。
3. 第一次上电或改过参数后，先用单臂、低增益复测。

```bash
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=false
```

启动时只有关节状态广播器 active，双臂保持失能。在另一终端显式发起使能，等待左右侧分别回报，再检查两侧 MIT、手臂 JTC 均为 active。

```bash
source setup.bash
ros2 run openarm_mit_bringup openarm_enable enable
ros2 control list_controllers --chained-interfaces
```

运行中断联默认会使该侧失能。补接后再次执行 `openarm_enable enable`，从实测姿态接管。结束操作时先承托双臂，再执行 `ros2 run openarm_mit_bringup openarm_enable disable`。两条命令都会列出未确认的侧和关节。

常用参数如下，完整说明见 [bringup README](../src/openarm_mit_bringup/README.md)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_fake_hardware` | `true` | 真机设为 `false` |
| `left_can_interface` / `right_can_interface` | `can1` / `can0` | 左右参数须为不同接口 |
| `control_mode` | `impedance` | MIT 初始控制律，可设为 `gravity` 进入拖动示教 |
| `feedback_timeout_action` | `stop` | 某个关节超过 `feedback_timeout_ms`（默认 20 ms）没有反馈时：`warn` 仅用于诊断，广播器仍可用新时间戳发布旧轴值。回零、护理和 VR 的反馈时效判断依赖默认 `stop`；`stop` 停用这一侧整臂，电机失能后手臂会变软 |
| `vr_ik` | `true` | 随控制链启动双臂 IK |
| `rviz` | `false` | 设为 `true` 时打开 RViz |

### 加 MoveIt

MoveIt 入口自带控制链，不要和上面的 launch 同时启动。运动控制器完成配置后启动 `move_group` 和 VR IK。真机运动前按上节显式使能。各来源直接提交轨迹。操作者负责协调 VR、护理动作和 MoveIt 的执行时间。启动初期 `/move_action` 可能先于 MoveIt 到 JTC 的连接可用。若首个目标报告 `Action client not connected to action server`，该段轨迹尚未下发。确认对应 JTC 为 active 并核对实测姿态后再发送。

```bash
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py use_fake_hardware:=false
# 没有显示器时追加 rviz:=false
```

### 切换模式

```bash
ros2 run openarm_mit_bringup openarm_mode gravity      # 拖动示教
ros2 run openarm_mit_bringup openarm_mode impedance    # 恢复阻抗
```

使能后两个上线入口默认保持双臂 JTC 激活。`openarm_mode` 只切换控制律，恢复 impedance 前会把 JTC 参考对齐到实测位置。标定和单独写 MIT 的命令见[调试入口](../src/openarm_mit_bringup/README.md#调试用-mit-直发)。

## 2. VR 遥操作

在终端 1 按第 1 节启动控制链。两个入口默认都启动双臂 `openarm_vr_ik`。真机完成电机使能后，结束正在执行的轨迹，保持两侧 JTC 激活。在终端 2 启动头显 dataflow。

```bash
vr_teleop/scripts/run.sh webxr
```

| dataflow | 用途 |
| --- | --- |
| `webxr` | 头显遥操作，不显示视频 |
| `webxr_camera` | 头显遥操作，同时在头显里显示头部相机画面 |
| `camera_preview` | 只有相机和 WebXR，不接机械臂，用来单独检查画面 |

`run.sh` 后面的参数传给 `dora run`。假硬件上先在终端 1 的 bringup 命令加入 `input_source:=scripted`，再在终端 2 加载 `setup.bash`，执行 `ros2 launch openarm_vr_ik vr_ik.launch.py ik:=false scripted:=true` 画圆，见[验收步骤](../vr_teleop/docs/validation.md)。

### 头显操作

1. **转发端口**：头显用 USB 线连主机，执行：

   ```bash
   adb reverse tcp:8443 tcp:8443
   ```

   也可以不用 adb，直接在局域网里访问 `https://<主机名>.local:8443/`。
2. **打开页面**：在头显的 Meta Quest Browser 里打开 `https://localhost:8443/`。第一次打开会提示证书不受信任，选择继续访问。
3. **进入 VR**：唤醒两个手柄，点击页面上的 **Start**，再按右手 **B** 请求使能。
4. **控制方式**：

   | 操作 | 效果 |
   | --- | --- |
   | 移动手柄 | 对应的手臂跟着走。目标位置是相对头显计算的 |
   | 单手失去追踪 | 超过 `target_timeout` 后失联侧保持最后的七轴参考，另一侧继续跟踪。超时前仍可能向上一目标运动 |
   | 右手 **B** 键 | 按当前使能状态切换，长按只触发一次。头显会话和视频继续运行 |
   | 右手 **A** 键 | 经 `/openarm/enable` 切换双臂电机上电。任一侧已使能或正在使能时失能双臂，否则使能双臂。失能后手臂变软，先承托手臂。重新使能后按 **B** 重新接管 |
   | 左摇杆按下 | 在机器人图传和头显自身透视画面之间切换，摇操不受影响。每次进入 VR 默认显示图传 |

5. **纯 USB**：视频、手柄位姿和按键都通过 WebRTC 传输。使用 ADB 且头显没有局域网连接时，唤醒头显，在另一个终端运行 `vr_teleop/scripts/usb_webxr.sh`，在头显刷新 `https://localhost:8443/` 并点击 **Start**。该终端负责 TURN/TCP 中继，需保持运行。

### 停止与恢复

IK 默认暂停。右手 **B** 通过 `/vr/webxr/toggle` 切换使能。两侧 JTC active、MIT 链式且为 `impedance`，双手目标和反馈新鲜时，IK 用实测位置初始化求解器，从 JTC 当前参考限速输出，并发布 `/vr/active=true`。

暂停或双侧目标超过 `target_timeout`（默认 0.5 s）时，IK 向两侧 JTC 各发一个七轴保持点，然后停止发布。若仍使能，双手恢复跟踪后可重新接管。要切到其他来源，先暂停 VR 并确认 `/vr/active=false`。动作客户端应在主动退出前取消仍在执行的目标并确认终态。若客户端异常退出，控制器可能继续执行已提交的轨迹，切换来源前须核对实测运动状态。

### VR 话题

`{side}` 为 `left` 或 `right`，`{source}` 为 `webxr` 或 `scripted`。

| 话题 | 消息类型 | 含义 | QoS |
| --- | --- | --- | --- |
| `/vr/{source}/{side}/target` | `openarm_control_msgs/EndEffectorTarget` | 每侧腕部目标位姿 | BEST_EFFORT |
| `/vr/right/a`、`/vr/right/b`、`/vr/left/x`、`/vr/left/y` | `std_msgs/Bool` | 对应按键是否按下 | BEST_EFFORT |
| `/vr/{side}/joystick_x`、`/vr/{side}/joystick_y` | `std_msgs/Float32` | 摇杆两轴 | BEST_EFFORT |
| `/vr/{side}/grip` | `std_msgs/Float32` | 手柄侧握值 | BEST_EFFORT |
| `/vr/enable_request` | `std_msgs/Bool` | 终端向 IK 请求使能或暂停 | RELIABLE、VOLATILE |
| `/vr/enable` | `std_msgs/Bool` | IK 发布实际使能状态 | RELIABLE、TRANSIENT_LOCAL |
| `/vr/active` | `std_msgs/Bool` | IK 发布当前跟踪状态 | RELIABLE、TRANSIENT_LOCAL |
| `/vr/status` | `std_msgs/String` | 桥仅在状态改变时发布 `waiting`、`ready`、`tracking`、`lost`、`ended` | RELIABLE、TRANSIENT_LOCAL |

从终端暂停 IK 可执行 `ros2 topic pub --once /vr/enable_request std_msgs/msg/Bool '{data: false}'`。将 `false` 改为 `true` 可重新启用。

## 3. 头部相机预览

`openarm_mit.bimanual.launch.py` 默认启动 RGB、热成像相机和测温融合，带视频的两个 dataflow 和对话工具共用这套 ROS 驱动，无需重复启动。若要独立运行相机，给双臂启动命令加 `camera:=false`，再在独立终端运行：

```bash
source setup.bash
ros2 launch openarm_thermal_fusion head_sensors.launch.py
```

默认 Gemini MJPG 为 1280×720@30；若 USB 2.0 下 SDK 只列出 720p15，显式加 `fps:=15`，或换 USB 3.x 端口和线缆。`fusion:=false` 只关融合，两台相机继续发布。`setup.bash` 按其所在工作区导出 `OPENARM_FUSION_PYTHON`；另装 venv 时传 `fusion_python:=/绝对路径/.venv/bin/python`。

N250 上 `openarm_bimanual_mit_controllers.yaml` 的 `cpu_affinity: 3` 只绑定 1 kHz 控制线程；`fusion_cpus:=0-2` 绑定整个融合进程，不改变两台相机的亲和性。换核布局时同时调整这两个不相交的集合。用 `ps -L -C ros2_control_no -o tid,psr,cls,rtprio,comm` 找 FIFO 50 的 TID，再用 `taskset -pc <TID>` 查允许集合；单次 PSR 不是亲和性。再开终端预览：

```bash
vr_teleop/scripts/run.sh camera_preview
```

在主机上检查 HTTPS 服务是否可用：

```bash
curl --cacert vr_teleop/config/tls/root.crt -fsS -o /dev/null -w '%{http_code}\n' https://localhost:8443/   # 200
```

### 无相机样例回放

在仓库根目录开三个终端，各执行 `source setup.bash` 和 `export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`（选空闲的 mock 域）。分别运行以下三组命令，跳过双相机启动步骤。

```bash
# 终端 1：循环发布 RGB JPEG、CameraInfo 和 TI2 原始温度
python3 src/openarm_thermal_fusion/test/publish_camera_pair.py

# 终端 2：由融合节点识别人脸并计算面温
ros2 run --prefix "$OPENARM_FUSION_PYTHON" openarm_thermal_fusion thermal_fusion --ros-args -p device:=CPU

# 终端 3：在网页操作台标明回放来源
cd conversation_app
UI_SENSOR_SOURCE_LABEL='样例回放 · 合成温度' uv run nurse-conversation --profile basic --backend scripted --text --ui-port 7861
```

打开 `http://localhost:7861` 查看三路画面和 Agent。发布器默认按 3 Hz 回放 `test/data/camera-pair.zip`（Matplotlib 示例肖像和合成温度），也可在脚本名后传入同格式 ZIP 路径。`UI_SENSOR_SOURCE_LABEL` 只设置页面标识。

### 手动粗标定

1. 在实际工作距离放置两台相机都能看到的静止目标，例如带三个不对称温热标记的平板。两镜头 +Z 朝向场景，+X 向右、+Y 向上；`tx_mm/ty_mm/tz_mm` 为 TI2 光心在 RGB 坐标系中的位置。`distance_mm` 是 TI2 至与传感器平行的工作平面的距离。
2. 分别运行 `ros2 run rqt_reconfigure rqt_reconfigure` 和 `ros2 run rqt_image_view rqt_image_view`。选择 `/thermal_fusion` 节点和 `/thermal_fusion/image/compressed` 画面（transport 为 compressed）。看到目标后设 `freeze=true`，调 `alpha` 约 0.5。
3. 填入测得的位移与工作距离；用 `angle_deg` 对齐方向（正值使热像逆时针转），用 X/Y 对齐中心，再用 Z 调整尺度，检查边缘的第三个标记。定格期间重绘同一帧，不重新推理。
4. `ros2 service call /thermal_fusion/save_calibration std_srvs/srv/Trigger '{}'` 将五个参数原子写回启动时的 YAML，随后设 `freeze=false`。只读安装需先复制 YAML，再用 `calibration_file:=/可写路径/thermal_calibration.yaml` 启动。

配对容差 100 ms，默认 3 Hz 处理最新配对。`/thermal/temperature` 是 0.1 °C 单位的 `16SC1` 原始矩阵；`/thermal_fusion/faces` 包含接收时差、原图坐标框和测温结果。平面粗标定不能消除其他深度的视差，估计口温不用于诊断。

## 4. 在 RViz 中查看 VR 坐标系

`vr-ros2-pub` 在每条手柄目标到达时立即转发，并以最高 90 Hz 使用 ROS 时间发布动态 TF。

| 坐标系 | 父坐标系 | 含义 |
| --- | --- | --- |
| `vr_arm_origin` | `base_footprint` | 静态变换，与 IK 模型的 `arm_origin` 重合（两肩中点，由 URDF 安装变换计算） |
| `vr_world` | `vr_arm_origin` | 把 WebXR 本地参考空间换成 REP-103 的轴向（x 前、y 左、z 上）。它会随头显位置变化 |
| `vr_head` | `vr_world` | 头显 |
| `vr_{left,right}_controller` | `vr_world` | 手柄的原始瞄准位姿 |
| `vr_{left,right}_target` | `vr_arm_origin` | 经过滤波和限速、实际送进 IK 的目标 |

运动时，`controller` 和 `target` 之间会有短暂的偏差，这是 target 经过滤波和限速造成的。静止时，两者只差一个固定的末端旋转。脚本画圆时可从 `/vr/scripted/{side}/target` 读取末端目标。

在另一个终端打开 RViz：

```bash
source setup.bash
rviz2 -d vr_teleop/config/rviz/vr_teleop.rviz
```

这个 RViz 配置的 Fixed Frame 是 `base_footprint`，里面有 RobotModel 和 TF 两个显示项。末端坐标系是 `openarm_*_hand`。

查看单个变换：

```bash
ros2 run tf2_ros tf2_echo base_footprint vr_right_target
```

## 5. 护理动作

阻抗模式下运行 `ros2 run openarm_care_motions care_motion_player wave`。语音应用调用同一播放器，向两侧 JTC发布指令。参数、进场与取消见[护理动作说明](CARE_MOTIONS.zh-CN.md#假硬件播放与预览)。

## 6. 运行时检查

```bash
ros2 control list_controllers                        # 5 个 active
ros2 control list_controllers --chained-interfaces   # 查看 JTC 到 MIT 的链式接口
ros2 topic hz /left_joint_trajectory_controller/joint_trajectory         # 遥操作时的参考频率
ros2 topic echo /left_mit_controller/controller_state --once
```
