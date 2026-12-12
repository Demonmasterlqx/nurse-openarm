# 养老院双臂舞会

`dance_player` 可播放单支舞或按 01–10 连演。除 02 外每支正文 30 秒，02 太极云手正文 20 秒，从护理休息位起步并回到同一姿态。只指挥双臂，底盘停驻，全程隔空表演。

| 编号 | 节目 | 拍号 · BPM | 动作与原创配器 | 三个对拍点（从第 0 拍起算） |
|---|---|---|---|---|
| 01 | 开门迎客 | 4/4 · 80 | 展臂，右手招两次、左手答两次，再展臂收势。扬琴和琵琶分句问答。 | 10 右手招呼，24 左手答礼，34 双臂展迎 |
| 02 | 太极云手 | 4/4 · 96 | 一掌走上弧、另一掌走下弧，交替换层后沉手。缩小关节行程以在 20 秒内保持护理动作速度余量。箫长音配古琴疏弦。 | 8 右掌云顶，16 左掌云顶，24 再次换层 |
| 03 | 彩蝶双飞 | 4/4 · 80 | 低处开合，再升高展翅并落下。笛子短句配连续拨弦。 | 8 低翅张开，20 高翅张开，28 双蝶展翼 |
| 04 | 轻舟摇桨 | 2/4 · 80 | 两桨前伸、下压、后拉、抬起，中段错桨，再次合桨。阮和手鼓应和。 | 8 双桨下压，18 错桨回拉，32 同桨下压 |
| 05 | 秧歌摆袖 | 2/4 · 88 | 一袖斜上、另一袖斜下，定格换向，最后双袖高举。民乐弓弦配轻击节。 | 8 右袖上扬，16 左袖上扬，36 双袖高举 |
| 06 | 小小指挥家 | 3/4 · 72 | 一手画下、外、上的三角，另一手给提示，左右换班后一起收拍。钢琴与弦乐在第 30 拍收束，余音消退后双臂静默落下。 | 9 右手外拍，22 左手外拍，30 合奏收拍 |
| 07 | 湖面起浪 | 4/4 · 72 | 左臂先起浪，右臂晚一拍。后半右臂领浪，最后一同下沉。古筝与笛音回响。 | 8 左浪峰，9 右浪峰，22 右手领浪 |
| 08 | 欢乐对鼓 | 2/4 · 96 | 交替隔空下击、回弹，再合击并定住最后重音。木鱼类木块音和鼓音分声部。 | 8 右鼓落点，14 左鼓落点，40 双鼓重音 |
| 09 | 月下圆舞 | 3/4 · 84 | 高手画圆，低手托月，交换层次后双手合托。手风琴旋律、钢琴圆舞伴奏。 | 9 右手绕月，24 左手绕月，36 双手托月 |
| 10 | 花开送福 | 4/4 · 80 | 双前臂留隙结苞，花瓣依次打开，花冠定格后向外放下。二胡、扬琴与弦乐。 | 8 双手结苞，19 左瓣舒展，28 花冠盛开 |

## 会话点播太极

确认双臂活动范围无人、无障碍后，可直接说“给我打一套太极，配上音乐”。Qwen 和 DeepSeek/Tencent（`--backend pipeline`）选用 `--profile nurse` 时只开放无参数的 `perform_taiji()`，不开放其他舞号。`--profile pipeline` 仍用 `dance(number="02")`，不重复提供 `perform_taiji`。若配置了 `QWEN_ACTION_ALLOWLIST`，须允许对应角色的工具名；`QWEN_ACTIONS_ENABLED=0` 时不执行。

两种入口都只提交一个 `dance_02` 任务：完整播放本目录的《太极云手》，由 `dance_player` 按原谱生成箫和古琴配乐，与双臂共用起点和速度。正常会话的 02 固定使用 1.0 倍演出时钟，正文从共同首拍到末关键帧和音频 EOS 均为 20 秒。护理档案的 0.8 倍通用动作档位不会把这支曲目舍入到 0.5 倍，其他舞蹈仍按原有档位执行。显式使用 `dance_player 02 --speed-scale 0.5` 是 40 秒慢排练。不是另一个拳术套路，也不另播录音或用语音合成配乐。聊天提到太极、询问动作含义或仅要求听音乐都不启动表演。受理不等于完成；用 `get_task_status` 查询，`cancel_motion` 同时停止配乐并让双臂减速，返回 `canceled` 才确认停稳。

播放器日志把准备、进场和正文分开记录。`prepared` 只表示谱面、音频和轨迹已经准备好，`approach` 是从当前实测姿态到休息位的进场段，`scheduled` 是双臂正文和音频共享的首拍，`audio_eos` 是音频实际结束，`arm_stop_sent` 和 `canceled` 是中断后的减速停稳过程。正常演出从 `scheduled` 计时，准备和进场不计入 20 秒正文。

## 假硬件播放

在工作区根目录执行。以下以域 83 为例，先确认本机该域空闲。每个终端均加载同一环境。测试机无需 CAN、相机、显示器或网络音乐服务。

```bash
source setup.bash
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list --no-daemon --spin-time 2
colcon build --base-paths src --packages-up-to openarm_care_motions --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py \
  use_fake_hardware:=true vr_ik:=false rviz:=false
```

另一终端选择一条播放命令。默认通过 ALSA `default` 发声，`--device` 可指定 `aplay -L` 列出的输出设备。同一台 Linux 主机、同一 ROS 域只允许一个舞蹈播放器。第二次启动会报告占用，原播放器继续受停止服务管理。其他命令源需在演出前暂停。在会话 UI 执行 `/cancel_motion` 并关闭会话程序，结束正在运行的 `care_motion_player`、MoveIt 目标或脚本，在启动 WebXR 遥操作的终端按 Ctrl+C。保留控制器和 `/joint_states` 运行。

```bash
source setup.bash
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run openarm_care_motions dance_player 01
ros2 run openarm_care_motions dance_player 07 --device default
ros2 run openarm_care_motions dance_player all
```

半速排练使用同一谱面与舞姿。除 02 外单曲用时 60 秒，02 用时 40 秒，轨迹、音符和重音同步放慢，音高保持，停演不随速度倍率延长。默认倍率 1.0。默认整场正文为 290 秒，半速整场为 580 秒。有声排练用下列命令。本机验证时在末尾加 `--headless-audio`。

```bash
ros2 run openarm_care_motions dance_player 07 --speed-scale 0.5
```

无声验证用 `--headless-audio`。它将同一 WAV 的 PCM 缓冲按演出时钟送入 GStreamer `fakesink`。`--scores` 保留本轮预生成的十首 32 kHz 双声道 WAV。播放器向标准输出写入 JSON 行，`scheduled.start_ns` 是两侧正文轨迹和 WAV 第一个样本的共同 ROS 起点，`audio_eos` 是曲终，`complete` 表示双臂到位且本曲播完。

```bash
ros2 run openarm_care_motions dance_player all --headless-audio \
  --scores processing/dance_show/replay/scores
```

**停止**可在播放终端按 Ctrl+C，也可在相同 ROS 域的另一终端执行下列命令。`stop_requested` 是停止请求回执。原播放终端的 `canceled` 表示已完成实测停止。音频设备故障返回 `failed`。正文中途发生音频错误时也会关闭音频并给两侧 JTC 下发减速段。`stop sent; measured stop unconfirmed` 表示已发停止命令、未收到满足阈值的停稳反馈。

```bash
ros2 run openarm_care_motions dance_player stop
```

## 时间与几何

程序先从谱面离线合成所选全部 WAV 并解算舞姿。每曲根据 `/joint_states` 的 14 轴实测位置校验正文样条和需要的进场段，复核反馈后发送手臂命令。收到新鲜 `/joint_states`，确认双臂首姿误差和臂速分别 ≤ 0.1 rad、0.1 rad/s 后，才打开音频设备并预缓冲。音频预缓冲完成后取共同的未来起点，并将其映射到 GStreamer 系统时钟。双侧 JTC 消息带相同的 ROS 起点，发送前逐侧检查至少还剩 100 ms。正文、入场和停止均复用护理动作的执行器。运行时使用正常流逝的 ROS 系统时间。

几何以护理车 URDF 为准，逐 20 ms 加全部关键帧检查 SRDF 允许接触对之外的整车自碰撞，包含双臂、固定手、车架和轮子。采用 `gesture` 档，关节余量 ≥ 0.05 rad，J1–4 速度 ≤ 1 rad/s，J5–7 ≤ 2 rad/s，关节加速度 ≤ 4 rad/s²。TCP 线速度 ≤ 0.5 m/s，线加速度 ≤ 2 m/s²。数值为采样校验，外部人员和环境物体需单独评估。

## 记录、复现与实拍

从启动连演前连续记录至最后一首 `complete` 之后。在同一环境的独立终端运行记录器。它保存 ROS 采样时间、双臂关节位置与速度，以及观察到的双侧 JTC 命令。已有演出可直接从 `processing/dance_show/final/run` 复现输出。

```bash
pkg=src/openarm_care_motions/scripts
run=processing/dance_show/replay
mkdir -p "$run"
/usr/bin/python3 "$pkg/record_dance.py" "$run/feedback.npz" > "$run/recorder.log" &
recorder=$!
# 在录制开始后播放，总谱提前合成到本次目录。
ros2 run openarm_care_motions dance_player all --headless-audio --scores "$run/scores" > "$run/events.jsonl"
kill -TERM "$recorder"
wait "$recorder"
/usr/bin/python3 "$pkg/measure_dance.py" "$run" > "$run/measurements.json"
vr_teleop/.venv/bin/python "$pkg/render_dance.py" "$run" "$run/videos" all
```

渲染脚本使用 PyOpenGL、Mesa EGL、FFmpeg 和 Noto CJK 字体，直接加载整车视觉网格。上例使用本机已有的 Python 环境。在安装了 `python3-opengl`、`libegl-mesa0`、`libglu1-mesa`、`ffmpeg`、`fonts-noto-cjk` 的 Ubuntu 工作区也可用 `/usr/bin/python3` 执行。整场按实测关节插值到 24 fps，保留入场和曲间段，并按实际轨迹起点放置配乐。单曲从整场截取。`measure_dance.py` 逐拍计算实测姿态拟合时刻减去软件音频采样交付时刻的有符号误差，并检验绝对值 ≤ 0.2 s。无声测试中的音频时间只涵盖文件和软件输出端，扬声器与观众之间的延迟需现场测量。

实拍时将相机固定在观众侧略偏的位置，画面容纳轮底、双手最高点及最宽展臂。先在空场核查活动空间与急停，使用获准的真机操作流程。机内麦克风连续录取扬声器声音，保留原始连续视频、原声和同场 `/joint_states`。在画面中记录可见、可听的同步板，逐曲比较上表三个动作落点与原声重音。报告分列摄影帧率、设备输出延迟及关节反馈。仿真渲染和现场实拍分别标注来源。
