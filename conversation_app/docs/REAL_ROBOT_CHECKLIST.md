# 真机验证清单

conversation_app 与技能服务首次上真机的逐项检查。在现场记录实际力矩、跟踪误差、停车和语音打断的结果。

## 前提

- 两人在场：一人操作终端，一人站在急停旁，整个过程手不离急停。
- 双臂运动范围内无人、无障碍物。本轮跳过 `demo` 的拥抱演示。
- 每一步前操作员口头告知将发生的动作，急停员确认后再执行。
- 任何一项出现异常（抖动、异响、未预期方向、停不下来）：按急停，记录现象，停止后续步骤。

## 1. 启动控制链

```bash
cd /home/minipc/openarm && source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=false
```

- [ ] 承托双臂，确认启动时电机失能，双臂无主动运动。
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
- [ ] `/move_arm pose=hands_up side=both`，中途 `/cancel_motion`：停住并保持，返回 `canceled`。
- [ ] `/move_arm pose=home side=both`：双臂归位。

## 4. 真实模型对话

`conversation_app/.env` 已配置 `CHAT_*`。在第 1 步的控制链运行时：

```bash
cd conversation_app && uv run nurse-conversation --backend chat --profile basic --text
```

- [ ] “跟我打个招呼” → 调用 `wave` 并开始挥手。
- [ ] 输入“用左手敬个礼”，执行中输入“停一下” → 调用 `cancel_motion`，手臂停住。
- [ ] “机械臂现在在做什么” → 回答空闲。

## 5. Qwen 实时语音

配置 Qwen 工作空间、音色及输入输出设备。结束上一步的文本会话后启动语音会话。

```bash
cd /home/minipc/openarm && source setup.bash
cd conversation_app && uv run nurse-conversation --backend qwen --profile basic
```

- [ ] 在新会话的 Web UI 输入“你好”，核对第一轮语音回复和字幕，然后用麦克风连续对话。检查扬声器回声不会触发下一轮。
- [ ] 分别用粤语、普通话和英语提问，再说“请用粤语回答”和“Please answer in Mandarin”。核对回复语言、发音和字幕。
- [ ] 在较长回复中插话，确认旧音频立即停播，界面显示用户正在说话，下一轮只回应新问题。
- [ ] 说“请挥挥手”，确认只启动一次动作。插话不会自行取消手臂动作。说“停止手臂动作”，核对停止结果和页面状态。
- [ ] 说“请让脸部屏幕显示微笑”，核对屏幕和 Web UI 中 `set_face_expression` 的提交结果。下一轮输入同一句话，每轮应各提交一次。
- [ ] 切到已配置相机和呼叫服务的 `nurse` 角色。确认启动问候直接播出，能耐心重复没听清的内容，旁人闲聊、电视和转述不会触发动作或呼叫。
- [ ] 询问眼前物品颜色，核对 `camera` 缩略图、观察结果和语音回答。再次询问后插话换题，确认迟到的观察不会进入新回复。
- [ ] 使用 `--backend qwen --profile basic --text` 重新启动，核对第一轮文字问答和工具反馈，确认麦克风与扬声器空闲。

## 6. 收尾

- [ ] 两个 Profile 的 `speed_scale` 改回 `0.8`。
- [ ] 先停 App 与动作服务，承托双臂，执行 `openarm_enable disable` 并确认两侧均已失能，再关闭 bringup。
- [ ] 把每项结果（通过／异常及现象）记在本文件末尾或另附记录。
