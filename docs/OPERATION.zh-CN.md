<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 启动与操作

所有命令都在仓库根目录 `/home/minipc/openarm` 下执行。安装步骤见 [SETUP.zh-CN.md](SETUP.zh-CN.md)。

## ROS 域约定

主机上会同时跑好几套 ROS 图，各自用自己的 `ROS_DOMAIN_ID` 隔开。每个终端都还要设置 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`，把发现范围限制在本机。

| 域 | 用途 |
| --- | --- |
| **192** | 真机 |
| 197 / 198 / 199 | 假硬件测试和自动化验收 |
| 240 | 护理动作（care_motions） |

**同一套系统的所有终端必须用同一个域。** 控制链（bringup）、VR 桥接、`openarm_mode` 和 `ros2` 命令行，只要有一个设错，桥接就收不到 `/joint_states`，表现是一直在等就绪、机械臂不动。`vr_teleop/scripts/run.sh` 直接沿用当前终端的 `ROS_DOMAIN_ID`；没设时按 ROS 2 默认用 domain 0，所以 bringup 终端没设、`run.sh` 也没设时，两边同在 0，照样能连上。

## 1. 控制链

### 假硬件

```bash
source setup.bash
export ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
```

### 真机

**注意：`use_fake_hardware` 的默认值是 `true`。接真机必须显式写成 `false`。**

启动前确认：

1. `ip -br link | grep can`：`can_left`、`can_right` 都是 UP。
2. 两臂已上电，周围留出足够空间。**激活时会自动回零**：使能后从各关节最近一次的实测位置开始，用 2 s 回到零位。激活时不检查每个关节是否回包，某个关节不回包时照样激活，该关节按位置 0 起步，运行中会持续打印 `no feedback` 告警，所以上电后先用 `openarm-can-health can_left 3 8`（右臂换成 `can_right`）确认 8 个电机都在回包。控制中若有电机掉使能（状态帧报 DISABLED），硬件接口会自动给它补发使能帧，日志出现 `reported disabled, re-enabling`。重新使能后电机立刻按当前参考出力，掉电期间手臂若已下垂，会被拉回参考位置。
3. 第一次上电或改过参数后，先用单臂、低增益复测。

```bash
source setup.bash
export ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=false
```

启动完成的标志：spawner 进程退出，并且 `ros2 control list_controllers` 显示 7 个控制器都是 active，分别是 joint_state_broadcaster、两侧 MIT、两侧手臂 JTC、两侧夹爪。

常用参数如下，完整说明见 [bringup README](../src/openarm_mit_bringup/README.md)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `arm_type` | `v1.0` | `v1.0` 或 `v2.0` |
| `use_fake_hardware` | `true` | 真机设为 `false` |
| `left_can_interface` / `right_can_interface` | `can_left` / `can_right` | 一般不用改 |
| `control_mode` | `impedance` | 设为 `gravity` 时，启动后直接进入拖动示教 |
| `feedback_timeout_action` | `warn` | 某个关节超过 `feedback_timeout_ms`（默认 20 ms）没有反馈时：`warn` 只告警，继续用旧反馈控制；`stop` 停用这一侧整臂，电机失能后手臂会变软 |
| `rviz` | `false` | 设为 `true` 时打开 RViz |

### 加 MoveIt

MoveIt 入口自带控制链，不要和上面的 launch 同时启动。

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

VR 桥接会自己切换 teleop 和 trajectory，平时不需要手动切。拖动示教的注意事项见[这里](../src/openarm_mit_bringup/README.md#拖动示教与恢复阻抗)。

## 2. VR 遥操作

先按第 1 节在终端 1 启动控制链，等 7 个控制器都 active。接管之前，先结束正在执行的轨迹，让系统保持在默认的 trajectory 模式。

然后在终端 2 选一个 dataflow 启动。`run.sh` 会做这些事：加载 ROS 和 venv，把证书路径传给 WebXR 节点，然后执行 `dora run vr_teleop/dataflows/<版本>/<名字>.yaml`。

```bash
ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST vr_teleop/scripts/run.sh v1 webxr
```

| dataflow | 用途 |
| --- | --- |
| `v1 webxr` | 头显遥操作，不显示视频 |
| `v1 webxr_camera` | 头显遥操作，同时在头显里显示头部相机画面 |
| `v1 camera_preview` | 只有相机和 WebXR，不接机械臂，用来单独检查画面 |
| `v1 scripted` | 不用头显，双手按脚本画圆，用来验证整条链路。加 `--stop-after 28s` 可以定时结束 |
| `v2 webxr` / `v2 scripted` | v2 臂，此时控制链要用 `arm_type:=v2.0` |

`run.sh` 后面多出的参数会原样传给 `dora run`。

### 头显操作

1. **转发端口**：头显用 USB 线连主机，执行：

   ```bash
   adb reverse tcp:8443 tcp:8443
   ```

   也可以不用 adb，直接在局域网里访问 `https://<主机名>.local:8443/`。
2. **打开页面**：在头显的 Meta Quest Browser 里打开 `https://localhost:8443/`。第一次打开会提示证书不受信任，选择继续访问。
3. **进入 VR**：唤醒两个手柄，点击页面上的 **Start**。
4. **控制方式**：

   | 操作 | 效果 |
   | --- | --- |
   | 移动手柄 | 对应的手臂跟着走。目标位置是相对头显计算的 |
   | 扳机 | 从释放到按到底，夹爪从全开到全闭 |
   | 松开手柄或手柄失去追踪 | 这只手停止发布目标，手臂保持在原位 |
   | 右手 **B** 键 | 结束遥操作 |

5. **视频**：视频走 WebRTC 的 UDP，`adb reverse` 不会转发，所以头显必须能通过局域网直接访问主机。

### 停止与恢复

正常的结束方式有三种：按右手 **B**、在终端 2 按 Ctrl+C、dataflow 的上游输入关闭。这几种都会走退出清理流程，桥接会把系统切回 trajectory 模式，JTC 从实测位置重新开始，MoveIt 可以接着用。

如果桥接进程是被强制杀掉的（SIGKILL），或者和 controller_manager 失去了联系，清理流程就不会执行。这时先查看控制器的状态，再手动切回 trajectory：

```bash
ros2 control list_controllers
ros2 run openarm_mit_bringup openarm_mode trajectory
```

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

遥操作的 dataflow 里有一个独立的 `vr-tf` 节点（可执行文件 `openarm-ros2-tf`），负责把 VR 相关的坐标系发布到 ROS 2 TF。它和控制桥是分开的两个进程，nice 值加了 5，所以 CPU 吃紧时会先让出给 IK 和控制桥。动态 TF 的发布频率最高 90 Hz，时间戳用 ROS 时钟。

| 坐标系 | 父坐标系 | 含义 |
| --- | --- | --- |
| `vr_arm_origin` | `openarm_body_link0` | 静态变换，与 IK 模型的 `arm_origin` 重合（两肩中点，v1、v2 都是 `(0, 0, 0.697) m`） |
| `vr_world` | `vr_arm_origin` | 把 WebXR 本地参考空间换成 REP-103 的轴向（x 前、y 左、z 上）。它会随头显位置变化 |
| `vr_head` | `vr_world` | 头显 |
| `vr_{left,right}_controller` | `vr_world` | 手柄的原始瞄准位姿 |
| `vr_{left,right}_target` | `vr_arm_origin` | 经过滤波和限速、实际送进 IK 的目标 |

运动时，`controller` 和 `target` 之间会有短暂的偏差，这是 target 经过滤波和限速造成的。静止时，两者只差一个固定的末端旋转。脚本画圆的 dataflow 没有头显，所以只发布 `vr_arm_origin` 和两个 `target`。

在第三个终端打开 RViz：

```bash
source setup.bash
export ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # 与控制链一致
rviz2 -d vr_teleop/config/rviz/vr_teleop.rviz
```

这个 RViz 配置的 Fixed Frame 是 `openarm_body_link0`，里面有 RobotModel 和 TF 两个显示项。末端坐标系在 v1 上是 `openarm_*_hand`，在 v2 上是 `openarm_*_ee_base_link`。

假硬件上实测，`vr_*_target` 和 IK 解出来的末端之间的位置误差：v1 RMS 约 0.27 mm，v2 约 1.1 mm。v2 的这 1 mm 左右来自 MJCF 和 URDF 两个模型之间本来就有的差异。

查看单个变换：

```bash
ros2 run tf2_ros tf2_echo openarm_body_link0 vr_right_target
```

## 5. 护理动作

见 [CARE_MOTIONS.zh-CN.md](CARE_MOTIONS.zh-CN.md)。

## 6. 运行时检查

```bash
ros2 control list_controllers                        # 7 个 active
ros2 control list_controllers --chained-interfaces   # 查看 JTC 到 MIT 的链式接口
ros2 topic hz /left_mit_controller/reference         # 遥操作时的参考频率
ros2 topic echo /left_mit_controller/controller_state --once
```
