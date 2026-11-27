# OpenArm v1 双臂关怀动作

`care_motion_player` 从 `/joint_states` 接入 `rest`，再同步播放 `hug`、`handover`、`salute` 或 `wave`。播放器核对 `/robot_description` 的关节树是否与 `v1/default_bimanual` 一致，播放需要左右两侧的关节轨迹控制器（JTC）和夹爪 action server 均可用。拥抱和递物使用 `near_person` 限值，敬礼和挥手使用 `gesture` 限值。

标称时长从到达 `rest` 起算，拥抱 20.0 s、递物 21.8 s、敬礼 8.8 s、挥手 12.56 s。

在工作区根目录构建。域 240 使用包内 Fast DDS 端口配置，启动端与播放端均需设置相同环境。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
export ROS_DOMAIN_ID=240 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/openarm_care_motions/config/fastdds_domain240.xml"
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
```

```bash
ros2 run openarm_care_motions care_motion_player hug --speed-scale 0.8
ros2 run openarm_care_motions care_motion_player handover --side left --reach 0.47 --height 0.68
ros2 run openarm_care_motions care_motion_player salute
ros2 run openarm_care_motions care_motion_player wave --amplitude 0.16 --cycles 3
```

`--reach` 和 `--height` 是底座系下 TCP 前伸距离和高度，单位为 m。`--amplitude` 是 J4 前臂主摆动的单侧半幅，单位为 rad，J3 等幅反向旋转，J6 同向摆动 0.7 倍半幅。`--cycles` 是往返次数。

动作数据在 `config/motions/*.yaml`，夹爪值是主动指关节位置，单位为 m。纯函数 `trajectory.generate(frames, speed_scale, current, profile)` 返回双臂和夹爪的时间参数化样条。限值集中在 `trajectory.py` 的 `LIMITS`，动作到档位的映射在 `ACTION_PROFILES`。

```bash
pkg=src/openarm_care_motions
source install/setup.bash
PYTHONPATH="$pkg:$PYTHONPATH" /usr/bin/python3 "$pkg/scripts/design_motions.py" "$pkg/config/motions"
PYTHONPATH="$pkg:$PYTHONPATH" /usr/bin/python3 "$pkg/scripts/preview.py" processing/care_motions/preview
colcon test --base-paths src --packages-select openarm_care_motions --return-code-on-test-failure
colcon test-result --test-result-base build/openarm_care_motions --verbose
vr_teleop/.venv/bin/ruff check "$pkg"
```

启动假硬件后，可用 `/usr/bin/python3 "$pkg/scripts/smoke_motion.py" wave` 运行同一播放流程。脚本独立订阅 `/joint_states`，播放器本身只输出动作成功或失败。设计、关键帧、安全结果和上机注意事项见[双臂关怀动作设计](../../docs/CARE_MOTIONS.zh-CN.md)。
