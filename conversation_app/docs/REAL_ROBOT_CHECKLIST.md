# 真机验证清单

conversation_app 与技能服务首次上真机的逐项检查。在现场记录实际力矩、跟踪误差、夹爪行程、停车和语音打断的结果。

## 前提

- 两人在场：一人操作终端，一人站在急停旁，整个过程手不离急停。
- 双臂运动范围内无人、无障碍物；夹爪内无物体。拥抱与递物（`demo` Profile）本轮不测。
- 每一步前操作员口头告知将发生的动作，急停员确认后再执行。
- 任何一项出现异常（抖动、异响、未预期方向、停不下来）：按急停，记录现象，停止后续步骤。

## 1. 启动控制链

```bash
cd /home/minipc/openarm && source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=false
```

- [ ] 承托双臂，确认启动时电机失能，双臂与夹爪无主动运动。
- [ ] 执行 `ros2 run openarm_mit_bringup openarm_enable enable`，确认两侧报告 `enabled` 且从当前姿态保持。
- [ ] `ros2 control list_controllers --chained-interfaces` 显示两侧 JTC active，且各自占用同侧 MIT 的参考接口。

## 2. 护理动作播放器（低速）

另开终端，先把 `conversation_app/profiles/basic/profile.md` 的 `speed_scale` 临时改为 `0.3`（验证后改回 `0.8`）。

```bash
cd conversation_app && uv run nurse-conversation --backend scripted --profile basic --text
```

依次输入，每条执行完再输入下一条：

- [ ] `/wave`：返回 `accepted`；双臂进入休息位后挥手，结束回休息位；终端出现完成通知。
- [ ] `/salute side=right`：右手敬礼，左臂不动。
- [ ] `/salute side=left`：左手敬礼。
- [ ] `/wave`，挥手中途输入 `/cancel_motion`：手臂减速停住并保持，不下落；返回 `canceled`。
- [ ] 停住后再输入 `/wave`，验证下一动作正常执行。

## 3. 技能服务（MoveIt）

结束上面全部进程，改用 MoveIt 入口：

```bash
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py use_fake_hardware:=false rviz:=false
# 在另一个已加载工作区环境的终端
ros2 run openarm_mit_bringup openarm_enable enable
ros2 launch openarm_skills skill_server.launch.py
cd conversation_app && uv run nurse-conversation --backend scripted --profile demo --text
```

`demo` 的 `speed_scale` 同样临时改为 `0.3`。不要在 RViz 中直接执行规划。

- [ ] `/move_arm pose=hands_up side=right`：右臂规划并举起，左臂不动。
- [ ] `/move_arm pose=home side=right`：回到休息姿态。
- [ ] `/gripper action=open side=both`、`/gripper action=close side=both`：两爪张合到位。
- [ ] `/move_arm pose=hands_up side=both`，中途 `/cancel_motion`：停住并保持，返回 `canceled`。
- [ ] `/move_arm pose=home side=both`：双臂归位。

## 4. 真实模型对话

`conversation_app/.env` 已配置 `CHAT_*`。在第 1 步的控制链运行时：

```bash
cd conversation_app && uv run nurse-conversation --backend chat --profile basic --text
```

- [ ] “跟我打个招呼” → 调用 `wave` 并开始挥手。
- [ ] “用左手敬个礼”，执行中说“停一下” → 调用 `cancel_motion`，手臂停住。
- [ ] “机械臂现在在做什么” → 回答空闲。

## 5. 语音（腾讯云识别与合成）

```bash
cd /home/minipc/openarm && source setup.bash
cd conversation_app && uv run nurse-conversation --backend pipeline --profile basic
```

- [ ] 分别用普通话、英语、粤语请求同一句问候，听每种语言的默认女声和指定男声；再请求小声重复，核对音量变化。
- [ ] 机器人说话时不会把自己的声音当作用户输入（回声消除）。
- [ ] 切到 `nurse` 角色（或将 `basic` 的 `wake_words` 设为 `["护士", "護士", "nurse"]`）并重启。先用 `INTERRUPT_MODE=shadow`，分别用普通话、粤语、英语各直接呼叫 30 次，每种至少 29 次成功。覆盖单叫称呼后再问、称呼和请求连说、连续两句播报时打断；每个请求只处理一次，机械臂继续原动作。
- [ ] 机器人连续播报时，混入 30 分钟电视、人群闲聊、转述「护士刚刚来过」、咳嗽和机器人自身回放。要求误停和意外工具调用均为 0。机器人空闲后直接提问，无需先叫称呼。
- [ ] 用同一时钟的录音标记可区分呼叫的短语末尾与扬声器实际停声，规则路径 P95 目标小于 1 秒。单列模型请求的耗时、超时及漏判，对照 `wake_intent` 日志。验收时记录麦克风、距离、噪声、模型和角色配置。
- [ ] 在受控场景切到 `active`，用同一批输入重复上述计数并核对模型实际造成的停播。需要回退时改回 `shadow` 或 `rules` 并重启。

## 6. 收尾

- [ ] 两个 Profile 的 `speed_scale` 改回 `0.8`。
- [ ] 先停 App 与动作服务，承托双臂，执行 `openarm_enable disable` 并确认两侧均已失能，再关闭 bringup。
- [ ] 把每项结果（通过／异常及现象）记在本文件末尾或另附记录。
