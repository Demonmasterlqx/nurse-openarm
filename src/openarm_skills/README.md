# openarm_skills

语音 Agent 通过 `/openarm/execute_skill`（`openarm_control_msgs/action/ExecuteSkill`）执行 MoveIt 规划的关节动作。目标由 `/move_group` 的 `robot_description_semantic` 参数提供，服务启动时读取一次。

| `skill_name` | MoveIt 组 | SRDF 状态 |
| --- | --- | --- |
| `pose_home` | `{side}_arm` | `home` |
| `pose_hands_up` | `{side}_arm` | `hands_up` |

`side` 支持 `left`、`right`、`both`。`both` 先左后右依次执行。`speed_scale` 取值 `(0, 1]`，同时缩放 MoveIt 规划的速度和加速度。

在空闲的 ROS 域中执行 `python3 src/openarm_skills/test/smoke_skills.py`，可自动启动假硬件和 MoveIt，验证无效目标、运动中取消及再次回零。

## 在护理车假硬件上启动

在两个终端中分别载入工作区并设置本地域。

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=58 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

第一个终端启动控制器和 MoveIt。

```bash
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py use_fake_hardware:=true rviz:=false
```

第二个终端启动技能服务。

```bash
ros2 launch openarm_skills skill_server.launch.py
```

技能服务每次执行一个请求，同时到达的其他技能返回 `BUSY`。取消时只撤销本请求的 MoveGroup 目标。5 秒内无法确认接受或停止时返回 `TIMEOUT`。最后一组已经完成时返回 `SUCCESS`。`/openarm/skill_server/state` 发布当前技能、请求 ID、进度和执行状态。
