# openarm_skills

语音 Agent 通过 `/openarm/execute_skill`（`openarm_control_msgs/action/ExecuteSkill`）执行 MoveIt 规划的关节动作。目标由 `/move_group` 的 `robot_description_semantic` 参数提供，服务启动时读取一次。

| `skill_name` | MoveIt 组 | SRDF 状态 |
| --- | --- | --- |
| `pose_home` | `{side}_arm` | `home` |
| `pose_hands_up` | `{side}_arm` | `hands_up` |
| `gripper_open` | `{side}_gripper` | `open` |
| `gripper_close` | `{side}_gripper` | `closed` |

`side` 支持 `left`、`right`、`both`。`both` 在同一份租约内先左后右依次执行。`speed_scale` 取值 `(0, 1]`，同时缩放 MoveIt 规划的速度和加速度。

## 在 v1.0 假硬件上启动

在两个终端中分别载入工作区并设置本地域。

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=58 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

第一个终端启动控制器、网关和 MoveIt。

```bash
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py arm_type:=v1.0 use_fake_hardware:=true rviz:=false
```

第二个终端启动技能服务。

```bash
ros2 launch openarm_skills skill_server.launch.py
```

技能服务每次只执行一个请求，通过网关以 `moveit` 身份获取、续约和释放控制权。并发请求返回 `BUSY`，其他控制方持有租约时返回 `NOT_OWNER`。网关停车期间若控制方为空，服务最多等待 6 秒，再申请一次。取消或失去租约时，服务取消当前 MoveGroup 目标。若在 5 秒内无法确认目标是否已接受或停止，服务返回 `TIMEOUT` 并停止续约，由网关在租约过期后停车。完成最后一组后收到取消仍返回 `SUCCESS`。`/openarm/skill_server/state` 发布当前技能、请求 ID、执行状态和控制方。

租约依赖命令发起方主动参与，直接在 RViz 点击 **Plan & Execute** 会绕过租约。当前 v2.0 SRDF 缺少夹爪的 `open` 和 `closed` 状态，服务启动时会报告缺项。
