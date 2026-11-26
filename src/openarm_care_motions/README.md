# OpenArm v1 双臂关怀动作

`care_motion_player` 从 `/joint_states` 接入 `rest`，再同步播放 `hug`、`handover`、`salute` 或 `wave`。播放器要求 `v1/default_bimanual`、两个 active `mock_components/GenericSystem` 和 trajectory 模式。默认速度为 1，递物与敬礼默认使用右臂。

在工作区根目录构建。域 240 使用包内的 Fast DDS 端口配置，启动端与播放端均需设置相同环境。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
export ROS_DOMAIN_ID=240 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/openarm_care_motions/config/fastdds_domain240.xml"
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
```

在第二个终端加载同一工作区和域配置，待两侧控制器激活后运行。

```bash
ros2 run openarm_care_motions care_motion_player hug --speed-scale 0.8
ros2 run openarm_care_motions care_motion_player handover --side left --reach 0.47 --height 0.68
ros2 run openarm_care_motions care_motion_player salute
ros2 run openarm_care_motions care_motion_player wave --amplitude 0.27 --cycles 3
```

`--reach` 和 `--height` 是底座系下的 TCP 前伸距离和高度（m），`--amplitude` 是腕关节的单侧摆幅（rad）。自定义递交点会重算 IK。播放器在发送目标前检查实际起点、整条样条和碰撞网格。退出时 JSON 给出左右臂 action 状态、结果码及逐轴最大实测误差（左 J1–7、右 J1–7 单位 rad，左右主动指关节单位 m）。

## 复现设计与检查

默认动作按关节空间保存在 `config/motions/*.yaml`。`time` 是从休息位起算的秒数，`stop` 标记静止边界，`grippers` 是左右主动指关节的绝对位置（m）。纯函数 `trajectory.generate(frames, speed_scale, current)` 返回可在任意轨迹时刻求位置、速度与加速度的双臂和夹爪样条。

```bash
pkg=src/openarm_care_motions
/usr/bin/python3 "$pkg/scripts/design_motions.py" "$pkg/config/motions"
/usr/bin/python3 "$pkg/scripts/preview.py" processing/care_motions/preview
colcon test --base-paths src --packages-select openarm_care_motions --return-code-on-test-failure
colcon test-result --test-result-base build/openarm_care_motions --verbose
teleop/.venv/bin/ruff check "$pkg"
```

预览每个动作各输出一张三视图关键帧拼图和一个 GIF。设计坐标、数值关键帧、安全限值及后续接入说明见[双臂关怀动作设计](../../docs/CARE_MOTIONS.zh-CN.md)。
