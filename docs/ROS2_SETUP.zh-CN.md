# 本机 ROS 2 / OpenArm 环境

安装日期：2026-11-26；工作区：`/home/minipc/openarm`；系统：Ubuntu 24.04 amd64；ROS 2：Jazzy。

## 使用环境

```bash
source /home/minipc/openarm/setup.bash
```

该文件加载 `/opt/ros/jazzy/setup.bash` 和当前工作区的 `install/local_setup.bash`。已写入 `~/.bashrc`，新开的交互式 Bash 会自动加载；原文件备份为 `~/.bashrc.before-openarm-20261126`。

普通双臂控制入口（假硬件）：

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true
```

MoveIt 入口（包含控制管理器和控制器，无需先运行上面的 bringup）：

```bash
ros2 launch openarm_bimanual_moveit_config demo.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true
```

位置直通模式：

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  use_fake_hardware:=true robot_controller:=forward_position_controller
```

在另一个已加载环境的终端查看：

```bash
ros2 control list_controllers
ros2 control list_hardware_components
ros2 action list -t
ros2 topic echo /joint_states --once
```

当前真机插件在激活时会启用电机并自动回零；本次只用假硬件做运行验证。详细控制行为及 MoveIt 夹爪接口不匹配等现有问题见 `CONTROL_FRAMEWORK.zh-CN.md`。

## 安装内容与来源

- ROS Jazzy desktop、RViz、ros-dev-tools（colcon / rosdep / vcstool）。
- ros2_control、ros2_controllers、MoveIt。
- 模型依赖 ros_gz、zed_description，以及包清单中的其余构建/运行/测试依赖。
- 使用已有 `libopenarm-can-dev`、`openarm-can-utils`；CAN 库版本为 `1.4.1-1.ubuntu24.04.1`。
- 保留现有 `openarm_ros2` 提交 `5fd1268`；新增同级模型仓库 `openarm_description`，提交 `920660aae1a75b2a1612c24113becbbd20033d17`。

ROS 软件源由官方 `ros2-apt-source` 1.3.0 配置，使用清华 ROS 2 镜像和官方签名密钥，架构限定为 amd64。Ubuntu 原有阿里云源从 HTTP 调整为 HTTPS。原始源配置备份在 `setup_logs/ros2.sources.original` 和 `setup_logs/ubuntu-sources.list.original`。ROS 源文件是指向 `/usr/share/ros-apt-source/ros2.sources` 的符号链接，未来升级源管理包时可能恢复官方 URI。

`openarm_ros2` 的 `package.xml` 使用 `openarm_can` 作为依赖名，系统库的 apt 包名为 `libopenarm-can-dev`。已在 `/etc/ros/rosdep/openarm-local.yaml` 和 `sources.list.d/10-openarm-local.list` 注册映射，无需跳过此依赖或重复编译 CAN 库。

## 重新检查依赖与构建

```bash
cd /home/minipc/openarm
source /opt/ros/jazzy/setup.bash
rosdep update --rosdistro jazzy
rosdep install --from-paths src \
  --ignore-src --rosdistro jazzy -y
rosdep check --from-paths src \
  --ignore-src --rosdistro jazzy
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --base-paths src \
  --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
```

本机另有 `/home/minipc/.local/bin/python3.12`，CMake 默认可能优先选择它，导致缺少系统安装的 `catkin_pkg`。构建时显式指定 `/usr/bin/python3`，无需改动其他项目的 Python 环境。

构建产物在工作区根目录的 `build/`、`install/`、`log/`。安装与验证日志在 `setup_logs/`，不包含 sudo 密码。

## 验证记录

| 检查 | 结果 | 记录 |
| --- | --- | --- |
| rosdep install / check | 全部依赖满足，无跳过键 | `setup_logs/rosdep-install.log`、`rosdep-check.log` |
| colcon build | 五个包全部成功，包括真机硬件插件 | `setup_logs/colcon-build.log` |
| 硬件插件动态库依赖 | 无 `not found` | `setup_logs/hardware-ldd.log` |
| v1 / v2 xacro | 均生成两个 GenericSystem，每侧 8 个受控关节 | `setup_logs/v10-fake.urdf`、`v20-fake.urdf` |
| v2 轨迹入口 | 五个控制器 active；左臂及夹爪 action 成功；目标和 joint_states 一致 | `setup_logs/smoke-trajectory-v2.0.log` |
| 位置直通入口 | 以持续位置消息验证左臂反馈到达目标，夹爪轨迹成功 | `setup_logs/smoke-forward-v2.0.log` |
| MoveIt demo | 控制器与直接轨迹 action 可用；move_group 返回包含 18 个关节的规划场景 | `setup_logs/smoke-suite.log`、`moveit-service-list.log` |

验证使用隔离的 ROS domain 187 和假硬件，RViz 在 Xvfb 虚拟显示器中启动。测试节点和该 domain 的 CLI daemon 已停止；未操作真实电机。

这些检查没有覆盖真实 CAN 电机运行、完整 MoveIt 规划后执行或 MoveIt 夹爪执行。MoveIt 的夹爪映射问题仍然存在：配置期望 `gripper_cmd`，实测 action server 是 `follow_joint_trajectory`。缺少 Octomap 传感器和物体识别 action 的日志不影响此次控制与规划场景服务检查。

750 Hz 配置出现非实时调度和 overrun 警告；安装完成不代表达成实时性能。硬件插件编译时存在 `on_init(HardwareInfo)` API 弃用警告，当前 Jazzy 版本可编译。部分节点退出时记录了统计线程/虚拟显示器关闭相关日志，检查成功发生在正常关闭之前。

保留了首次 CMake 误选 Python 的日志，以及首次位置直通单次发布未观测到目标反馈的日志；后续指定系统 Python、采用持续位置指令后验证通过。两个源码仓库均保持干净，没有修改其控制行为。
