# 真机验证清单

conversation_app 与技能服务首次上真机的逐项检查。全部步骤都已在假硬件上通过；本清单只验证真机上的差异：实际力矩、跟踪误差、夹爪行程、停车和声卡。

## 前提

- 两人在场：一人操作终端，一人站在急停旁，整个过程手不离急停。
- 双臂运动范围内无人、无障碍物；夹爪内无物体。拥抱与递物（`demo` Profile）本轮不测。
- 每一步前操作员口头告知将发生的动作，急停员确认后再执行。
- 任何一项出现异常（抖动、异响、未预期方向、停不下来）：按急停，记录现象，停止后续步骤。

## 1. 启动控制链

```bash
cd /home/minipc/openarm && source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=false
```

- [ ] 硬件激活后双臂保持当前姿态不下落。
- [ ] 启动回零（`bringup` 租约）平稳完成；期间 `/openarm/control/owner` 为 `bringup`，完成后为空。
- [ ] `ros2 topic echo /openarm/control/owner --once` 中 `parking` 为 false。

## 2. 护理动作服务（低速）

另开终端，先把 `conversation_app/profiles/basic/profile.md` 的 `speed_scale` 临时改为 `0.3`（验证后改回 `0.8`）。

```bash
ros2 launch openarm_care_motions care_motion_server.launch.py
cd conversation_app && uv run nurse-conversation --backend scripted --profile basic --text
```

依次输入，每条执行完再输入下一条：

- [ ] `/wave`：返回 `accepted`；双臂进入休息位后挥手，结束回休息位；终端出现完成通知。
- [ ] `/salute side=right`：右手敬礼，左臂不动。
- [ ] `/salute side=left`：左手敬礼。
- [ ] `/wave`，挥手中途输入 `/cancel_motion`：手臂减速停住并保持，不下落；返回 `canceled`。
- [ ] 停住后再输入 `/wave`：正常执行（停车间隙内会自动等待，不报 `not_owner`）。
- [ ] 执行中再输入 `/salute side=right`：返回 `rejected: busy`。

## 3. 技能服务（MoveIt）

结束上面全部进程，改用 MoveIt 入口：

```bash
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py arm_type:=v1.0 use_fake_hardware:=false rviz:=false
ros2 launch openarm_skills skill_server.launch.py
ros2 launch openarm_care_motions care_motion_server.launch.py
cd conversation_app && uv run nurse-conversation --backend scripted --profile demo --text
```

`demo` 的 `speed_scale` 同样临时改为 `0.3`。不要在 RViz 中直接执行规划。

- [ ] `/move_arm pose=hands_up side=right`：右臂规划并举起，左臂不动。
- [ ] `/move_arm pose=home side=right`：回到休息姿态。
- [ ] `/gripper action=open side=both`、`/gripper action=close side=both`：两爪张合到位。
- [ ] `/move_arm pose=hands_up side=both`，中途 `/cancel_motion`：停住并保持，返回 `canceled`。
- [ ] `/move_arm pose=home side=both`：双臂归位。

## 4. 真实模型对话

`conversation_app/.env` 已配置 `CHAT_*`。在第 2 步的护理动作服务运行时：

```bash
cd conversation_app && uv run nurse-conversation --backend chat --profile basic --text
```

- [ ] “跟我打个招呼” → 调用 `wave` 并开始挥手。
- [ ] “用左手敬个礼”，执行中说“停一下” → 调用 `cancel_motion`，手臂停住。
- [ ] “机械臂现在在做什么” → 回答空闲。

## 5. 语音（需要 Realtime 或 pipeline 服务时再做）

```bash
PA_ALSA_PLUGHW=1 AUDIO_INPUT_DEVICE=0 AUDIO_OUTPUT_DEVICE=0 uv run nurse-conversation --backend realtime --profile basic
```

- [ ] 机器人说话时不会把自己的声音当作用户输入（回声消除）。
- [ ] 机器人说话时插话能打断它，但不会让正在执行的动作停下。

## 6. 收尾

- [ ] 两个 Profile 的 `speed_scale` 改回 `0.8`。
- [ ] 先停 App 与动作服务，再 Ctrl+C 停 bringup；确认关停时手臂不下落。
- [ ] 把每项结果（通过／异常及现象）记在本文件末尾或另附记录。
