<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 启动与操作

所有命令都在仓库根目录 `/home/minipc/openarm` 下执行。安装步骤见 [SETUP.zh-CN.md](SETUP.zh-CN.md)。

## 1. 控制链

### 假硬件

```bash
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
```

### 真机

**注意：`use_fake_hardware` 的默认值是 `true`。接真机必须显式写成 `false`。**

启动前确认：

1. `ip -br link | grep can`：`can1`、`can0` 都是 UP。
2. 清空双臂运动空间和夹爪后上电。用 `openarm-can-health can1 3 8` 和对应的 `can0` 命令核对两侧各 8 个电机。真机双侧硬件先以 `INACTIVE` 查询各轴反馈。启动程序在 2 s 内重试尚未激活的一侧，双侧均成功后才启动控制器。缺少新鲜反馈时驱动立即拒绝当次激活，日志列出缺轴名。激活成功时首拍保持实测姿态。激活后各轴有 300 ms 回报已使能。默认 `home:=true`，七个控制器激活后 `bringup` 取得租约，双臂从实测关节位置同步执行归零轨迹。两侧 action 均返回后，程序依次向左右夹爪发送闭合目标并等待各自返回。启动回零不检查路径碰撞，也不要求手臂或夹爪静止。运行中默认 `stop`，反馈超时会使该侧整臂失能，须能承托手臂。
3. 第一次上电或改过参数后，先用单臂、低增益复测。

```bash
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=false
```

`Startup homing complete` 表示回零程序已收到各 action 的结果并释放租约。即使 JTC 报容差中止或夹爪报堵转，也会继续启动。此时 `ros2 control list_controllers` 显示 7 个控制器都是 active，分别是 joint_state_broadcaster、两侧 MIT、两侧手臂 JTC、两侧夹爪。

常用参数如下，完整说明见 [bringup README](../src/openarm_mit_bringup/README.md)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `arm_type` | `v1.0` | `v1.0` 或 `v2.0` |
| `use_fake_hardware` | `true` | 真机设为 `false` |
| `left_can_interface` / `right_can_interface` | `can1` / `can0` | 左右参数须为不同接口 |
| `home` | `true` | 启动后回零。`false` 跳过回零，保留实测姿态 |
| `control_mode` | `impedance` | 最终控制律。`home:=true` 配 `gravity` 时先以阻抗回零，再进入拖动示教 |
| `feedback_timeout_action` | `stop` | 某个关节超过 `feedback_timeout_ms`（默认 20 ms）没有反馈时：`warn` 仅用于诊断，广播器仍可用新时间戳发布旧轴值。回零、护理和 VR 的反馈时效判断依赖默认 `stop`；`stop` 停用这一侧整臂，电机失能后手臂会变软 |
| `vr_ik` | `true` | 随控制链启动对应臂型的 IK |
| `rviz` | `false` | 设为 `true` 时打开 RViz |

### 加 MoveIt

MoveIt 入口自带控制链，不要和上面的 launch 同时启动。 默认等待回零成功后启动 `move_group` 和 VR IK。`home:=false` 时等待控制器全部激活。直接 MoveIt 执行绕过租约，执行前须确认 VR 已暂停且护理已结束。启动初期 `/move_action` 可能先于 MoveIt 到 JTC 的连接可用。若首个目标报告 `Action client not connected to action server`，该段轨迹尚未下发。确认对应 JTC 为 active 并核对实测姿态后再发送。

```bash
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py arm_type:=v1.0 use_fake_hardware:=false
# 没有显示器时追加 rviz:=false
```

### 切换模式

```bash
ros2 run openarm_mit_bringup openarm_mode trajectory   # 默认：JTC / MoveIt
ros2 run openarm_mit_bringup openarm_mode teleop       # MIT 直接接收 reference
ros2 run openarm_mit_bringup openarm_mode gravity      # 拖动示教
ros2 run openarm_mit_bringup openarm_mode impedance    # 恢复阻抗
```

重复设置相同模式成功返回。切换 JTC 链路须取得 `bringup` 租约。切至 `teleop` 后，网关向该侧独立 MIT 发送实测位置和零导数，停车完成后允许重新持租切回 `trajectory`。恢复 impedance 时，链式 JTC 先确认实测保持点，独立 MIT 在切换控制律的周期对齐实测。VR 和 MoveIt 都使用默认的 trajectory 模式，JTC 全程 active。拖动示教的注意事项见[这里](../src/openarm_mit_bringup/README.md#拖动示教与恢复阻抗)。

## 2. VR 遥操作

在终端 1 按第 1 节启动控制链。两个入口默认都启动对应臂型的 `openarm_vr_ik`。等默认回零完成，结束正在执行的轨迹，保持默认的 trajectory 模式。在终端 2 启动头显 dataflow。

```bash
vr_teleop/scripts/run.sh v1 webxr
```

| dataflow | 用途 |
| --- | --- |
| `v1 webxr` | 头显遥操作，不显示视频 |
| `v1 webxr_camera` | 头显遥操作，同时在头显里显示头部相机画面 |
| `v1 camera_preview` | 只有相机和 WebXR，不接机械臂，用来单独检查画面 |
| `v2 webxr` | v2 臂，此时控制链要用 `arm_type:=v2.0` |

`run.sh` 后面的参数传给 `dora run`。假硬件上可在终端 2 加载 `setup.bash`，执行 `ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1 ik:=false scripted:=true` 画圆，见[验收步骤](../vr_teleop/docs/validation.md)。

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
   | 扳机 | 从释放到按到底，夹爪从全开到全闭 |
   | 单手失去追踪 | 超过 `target_timeout` 后失联侧锁存实测关节与夹爪位置，另一侧继续跟踪。超时前仍可能向上一目标运动 |
   | 右手 **B** 键 | 按当前使能状态切换，长按只触发一次。头显会话和视频继续运行 |

5. **视频**：视频走 WebRTC 的 UDP，`adb reverse` 不会转发，所以头显必须能通过局域网直接访问主机。

### 停止与恢复

IK 默认暂停。桥读取 `/vr/enable`，按右手 **B** 时通过 `/vr/enable_request` 请求切换。两侧 MIT 均为 `impedance`、双手目标有效、关节测量新鲜并取得 `vr` 租约后，IK 从实测位置接管并发布 `/vr/active=true`。`bringup` 回零或护理动作持租期间，VR 等待交权。

暂停或两侧目标均超过 `target_timeout`（默认 0.1 s）时，IK 停止发送运动指令并释放租约。网关在释放、过期及自身启动时进入 `parking`，向两臂和两爪发送实测保持，并取消两侧 JTC action。使能仍为 `true` 时，双手恢复追踪可重新接管。操作 MoveIt 前先暂停 VR 并确认 `/vr/active=false`。关闭时先用 Ctrl+C 结束 dataflow，让桥请求暂停，再关闭 bringup。

### VR 话题

`{side}` 为 `left` 或 `right`。下表队列深度均为 1。

| 话题 | 消息类型 | 含义 | QoS |
| --- | --- | --- | --- |
| `/vr/{side}/target` | `openarm_control_msgs/EndEffectorTarget` | 每侧末端位姿和夹爪目标 | BEST_EFFORT |
| `/vr/right/a`、`/vr/right/b`、`/vr/left/x`、`/vr/left/y` | `std_msgs/Bool` | 对应按键是否按下 | BEST_EFFORT |
| `/vr/{side}/joystick_x`、`/vr/{side}/joystick_y` | `std_msgs/Float32` | 摇杆两轴 | BEST_EFFORT |
| `/vr/{side}/grip` | `std_msgs/Float32` | 手柄侧握值，夹爪由扳机控制 | BEST_EFFORT |
| `/vr/enable_request` | `std_msgs/Bool` | 桥、脚本或终端向 IK 请求使能或暂停 | RELIABLE、VOLATILE |
| `/vr/enable` | `std_msgs/Bool` | IK 发布实际使能状态 | RELIABLE、TRANSIENT_LOCAL |
| `/vr/active` | `std_msgs/Bool` | IK 发布已持租接管状态 | RELIABLE、TRANSIENT_LOCAL |
| `/vr/status` | `std_msgs/String` | 桥仅在状态改变时发布 `waiting`、`ready`、`tracking`、`lost`、`ended` | RELIABLE、TRANSIENT_LOCAL |

从终端暂停 IK 可执行 `ros2 topic pub --once /vr/enable_request std_msgs/msg/Bool '{data: false}'`。将 `false` 改为 `true` 可重新启用。

## 3. 头部相机预览

这个 dataflow 不需要启动控制链。

```bash
vr_teleop/scripts/run.sh v1 camera_preview
```

在主机上检查 HTTPS 服务是否可用：

```bash
curl --cacert vr_teleop/config/tls/root.crt -fsS -o /dev/null -w '%{http_code}\n' https://localhost:8443/   # 200
```

**同一时刻只能有一个进程打开相机。** 启动前先用 `pgrep -af openarm-orbbec-camera` 确认相机没有被别的进程占用。

## 4. 在 RViz 中查看 VR 坐标系

`vr-ros2-pub` 在每条手柄目标到达时立即转发，并以最高 90 Hz 使用 ROS 时间发布动态 TF。

| 坐标系 | 父坐标系 | 含义 |
| --- | --- | --- |
| `vr_arm_origin` | `openarm_body_link0` | 静态变换，与 IK 模型的 `arm_origin` 重合（两肩中点，v1、v2 都是 `(0, 0, 0.697) m`） |
| `vr_world` | `vr_arm_origin` | 把 WebXR 本地参考空间换成 REP-103 的轴向（x 前、y 左、z 上）。它会随头显位置变化 |
| `vr_head` | `vr_world` | 头显 |
| `vr_{left,right}_controller` | `vr_world` | 手柄的原始瞄准位姿 |
| `vr_{left,right}_target` | `vr_arm_origin` | 经过滤波和限速、实际送进 IK 的目标 |

运动时，`controller` 和 `target` 之间会有短暂的偏差，这是 target 经过滤波和限速造成的。静止时，两者只差一个固定的末端旋转。脚本画圆时可从 `/vr/{side}/target` 读取末端目标。

在另一个终端打开 RViz：

```bash
source setup.bash
rviz2 -d vr_teleop/config/rviz/vr_teleop.rviz
```

这个 RViz 配置的 Fixed Frame 是 `openarm_body_link0`，里面有 RobotModel 和 TF 两个显示项。末端坐标系在 v1 上是 `openarm_*_hand`，在 v2 上是 `openarm_*_ee_base_link`。

查看单个变换：

```bash
ros2 run tf2_ros tf2_echo openarm_body_link0 vr_right_target
```

## 5. 护理动作

v1 阻抗模式下运行 `ros2 launch openarm_care_motions care_motion_server.launch.py`。播放器与语音客户端共用 `/openarm/execute_care_motion`；参数、取消与递物到位条件见[护理动作说明](CARE_MOTIONS.zh-CN.md#假硬件播放与预览)。

## 6. 运行时检查

```bash
ros2 control list_controllers                        # 7 个 active
ros2 control list_controllers --chained-interfaces   # 查看 JTC 到 MIT 的链式接口
ros2 topic hz /left_joint_trajectory_controller/joint_trajectory         # 遥操作时的参考频率
ros2 topic echo /left_mit_controller/controller_state --once
```
