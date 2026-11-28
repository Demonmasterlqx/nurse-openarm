# OpenArm 单关节夹爪控制器

`openarm_gripper_controller/GripperController` 在激活时保持实测位置。MoveIt 与遥操作共用一个目标，后收到的有效输入生效。`GripperCommand` 在此使用主动关节位置（v1 为 m，v2 为 rad）和电机侧力矩（N·m）。标准 action 使用开口宽度（m）和夹力（N），通用客户端接入时需换算。

| 接口 | 行为 |
| --- | --- |
| `~/gripper_cmd` · `control_msgs/action/GripperCommand` | `command.position` 指定目标。新 action 抢占旧 action，旧目标返回 `ABORTED`。接受取消后，控制拍采样实测位置并限速回到该保持命令，随后返回 `CANCELED`。期间的新目标在保持提交后接管；提前停用则返回 `ABORTED`。 |
| `~/reference` · `std_msgs/msg/Float64` | 流式位置参考。有效参考中止当前 action，并使用默认允许误差。非有限值丢弃并告警。 |
| `~/controller_state` · `control_msgs/msg/DynamicJointState` | 单关节字段依次为 `goal`、`target`、`command`、`feedback/position`、`kp`、`kd`、`allowed_error`、`effort`。`feedback/position` 为实测关节位置，`effort` 为写入 `<joint>/effort` 的摩擦前馈命令，v1 为 N，v2 为 N·m。 |

控制器将输入限幅至 URDF 上下限得到 `goal`。每拍 `target` 最多向 `goal` 移动 `max_velocity × dt`。已有超前量时，若新目标退回超前量以内、回到实测位置或要求反向运动，限速从实测位置重新起步。控制器先按 `q ± allowed_error` 和 URDF 行程限制目标，再以上一拍提交的位置为起点，按 URDF 速度限制最终 `command`。每步取实际周期与配置周期中的较短者，与 Jazzy 位置接口的周期限速一致。`command` 和 `kp` 遥测分别为回读的提交位置和本拍实际使用的刚度。

`max_position_error` 是默认允许误差和上限。在相同刚度下，减小它会降低受阻时的最大位置偏差和夹持力，增大它则允许更大的夹持力。action 的 `max_effort` 为 0 时使用默认值，正值使用 `min(max_effort / (stiffness × motor_per_joint_unit), max_position_error)`。`motor_per_joint_unit` 是每个关节单位对应的电机弧度，v1 为 `1.0472 / 0.044 = 23.8 rad/m`，v2 为 `1.0 rad/rad`。正 `max_effort` 是位置反馈与摩擦前馈共用的电机侧力矩上限。每拍按提交位置与实测位置的差分配预算。抢占时若限速使位置无法一拍退回预算允许的误差内，就降低本拍 `kp`，摩擦前馈使用剩余额度。固件另施加速度阻尼，实际指尖夹持力需要标定。

| 启动参数 | v1 | v2 |
| --- | --- | --- |
| `joint` | `openarm_{side}_finger_joint1` | 同左 |
| `stiffness`、`damping` | 15.0、0.1 | 5.0、0.1 |
| `motor_per_joint_unit` | 23.8 rad/m | 1 rad/rad |
| `max_velocity` | 0.15 m/s | 2.62 rad/s |
| `max_position_error` | 0.0036 m | 0.19635 rad |
| `goal_tolerance` | 0.003 m | 0.005 rad |
| `stall_velocity_threshold` | 0.0005 m/s | 0.005 rad/s |
| `stall_timeout` | 0.2 s | 0.2 s |

两版全行程分别为 0.044 m 和 0.7854 rad，按表中速率走完全程约需 0.29 s 和 0.30 s。v1 的误差上限对应电机侧位置反馈力矩 1.2852 N·m。所有只读数值参数均须为有限值。`friction_breakaway`（电机侧 N·m）和 `friction_error_scale`（主动关节单位）为只读参数，修改配置后重载控制器生效。[双臂配置](../openarm_mit_bringup/config/openarm_bimanual_mit_controllers.yaml) · [v1 覆盖](../openarm_mit_bringup/config/openarm_v1_tips.yaml)

当 `q` 和本拍写入的位置命令与 `goal` 之差均小于 `goal_tolerance` 时，action 成功并返回 `reached_goal=true`。目标尚未到达时，控制器以当前实测位置为锚点，在 `stall_velocity_threshold × stall_timeout` 的位移窗口内累计时间。锚点位移超过窗口就重新计时，累计时间达到 `stall_timeout` 时 action 成功并返回 `stalled=true`。完成后继续保持力限位置命令。10 ms 非实时定时器发布反馈并按目标接收顺序交付终态。feedback 和 result 的 `position` 是实测关节位置，`effort` 固定为 0。执行中 feedback 的 `reached_goal` 和 `stalled` 均为 false。`/joint_states` 的速度和 effort 来自硬件测量，effort 已换算成关节广义力（v1 为 N，v2 为 N·m）。

在 v1 假硬件上向左夹爪发送目标：

```bash
ros2 action send_goal /left_gripper_controller/gripper_cmd control_msgs/action/GripperCommand \
  '{command: {position: 0.025, max_effort: 0.0}}'
ros2 topic pub --once /left_gripper_controller/reference std_msgs/msg/Float64 '{data: 0.0}'
```
