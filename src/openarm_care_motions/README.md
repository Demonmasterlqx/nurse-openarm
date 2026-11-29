# OpenArm v1 双臂关怀动作

`care_motion_player` 将 `hug`、`handover`、`salute`、`wave`、`overstep` 请求发给 `/openarm/execute_care_motion`。`care_motion_server` 持有租约后，从实测姿态规划入口，经双臂 JTC 和夹爪 action 执行。两侧 MIT 均须处于阻抗模式。

标称时长从到达 `rest` 起算，拥抱 20.0 s、递物 21.8 s、敬礼 8.8 s、挥手 12.56 s、以下犯上 13.9 s。

在工作区根目录构建并启动假硬件。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
```

在另一终端运行 `ros2 launch openarm_care_motions care_motion_server.launch.py`，再从客户端请求动作。按 Ctrl+C 取消。

```bash
ros2 run openarm_care_motions care_motion_player hug --speed-scale 0.8
ros2 run openarm_care_motions care_motion_player handover --side left
ros2 run openarm_care_motions care_motion_player salute
ros2 run openarm_care_motions care_motion_player wave
ros2 run openarm_care_motions care_motion_player overstep --side left
```

动作参数和 action 示例见[护理动作操作说明](../../docs/CARE_MOTIONS.zh-CN.md#假硬件播放与预览)。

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

启动假硬件后，可用 `/usr/bin/python3 "$pkg/scripts/smoke_motion.py" wave` 运行同一播放流程。脚本独立订阅 `/joint_states`，播放器本身只输出动作成功或失败。在空闲的测试域内，`/usr/bin/python3 "$pkg/test/smoke_server.py" --domain "$ROS_DOMAIN_ID"` 自行启动假硬件，验证重力模式拒绝、递物和准备阶段取消。设计、关键帧、安全结果和上机注意事项见[双臂关怀动作设计](../../docs/CARE_MOTIONS.zh-CN.md)。
