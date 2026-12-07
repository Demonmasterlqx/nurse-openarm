# 护理车 OpenArm 双臂关怀动作

十支舞的节目单、同步播放、停止和录像见[养老院双臂舞会](../../docs/DANCE_SHOW.zh-CN.md)。

`care_motion_player` 直接向两侧 JTC 发布手臂轨迹，向夹爪控制器发布开度。节点从实测姿态移动到动作首帧。进场结束后，两臂全部 14 个关节与首帧的误差均 ≤ 0.1 rad、速度绝对值均 ≤ 0.1 rad/s 才发布动作正文。等待宽限为 1 s。

标称时长从到达 `rest` 起算，拥抱 22.8 s、递物 24.6 s、敬礼 9.6 s、挥手 12.56 s、以下犯上 21.4 s。

在工作区根目录构建并启动假硬件。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true
```

在另一终端加载 `source setup.bash` 后运行播放器。按 Ctrl+C 请求减速停止。

```bash
ros2 run openarm_care_motions care_motion_player hug --speed-scale 0.8
ros2 run openarm_care_motions care_motion_player handover --side left
ros2 run openarm_care_motions care_motion_player salute
ros2 run openarm_care_motions care_motion_player wave
ros2 run openarm_care_motions care_motion_player overstep --side left
```

动作参数和 topic 说明见[护理动作操作说明](../../docs/CARE_MOTIONS.zh-CN.md#假硬件播放与预览)。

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

启动假硬件后，可用 `/usr/bin/python3 "$pkg/scripts/smoke_motion.py" wave` 运行同一播放流程。脚本独立订阅 `/joint_states`，播放器本身只输出动作成功或失败。在空闲的测试域内，`/usr/bin/python3 "$pkg/test/smoke_player.py" --domain "$ROS_DOMAIN_ID"` 自行启动假硬件，验证双臂实测到位后才发布递物正文。设计、关键帧、安全结果和上机注意事项见[双臂关怀动作设计](../../docs/CARE_MOTIONS.zh-CN.md)。
