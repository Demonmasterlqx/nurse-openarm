# SETUP-GUIDE FOR OUR HARDWARE

旧工作区拉取护理车模型后，先按[已有工作区迁移](docs/SETUP.zh-CN.md#已有工作区迁移)更新 ROS 包和 IK 环境，再执行下面的真机步骤。

1. 用 USB 3.0 连接头显和 minipc。
2. 使用如下命令开启 adb 以及端口穿透
    ```bash
    adb kill-server
    adb start-server
    adb devices
    adb reverse tcp:8443 tcp:8443 
    ```
    需要进入 vr 头显中点击同意
3. 打开机械臂底层控制系统
    ```bash
    source setup.bash
    ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=false
    ```
4. 电机使能
    ```bash
    source setup.bash
    ros2 run openarm_mit_bringup openarm_enable enable
    ```
5. 开启 vr + 串流（可选）
    ```bash
    vr_teleop/scripts/run.sh webxr_camera
    ```
    只用 USB 时，唤醒头显，在另一个终端启动 WebRTC 中继，并保持两个终端运行：
    ```bash
    vr_teleop/scripts/usb_webxr.sh
    ```
    在头显打开或刷新 `https://localhost:8443/`，点击 **Start**，唤醒两个手柄。右手 **B** 切换机械臂遥操作。
6. 执行动作（可选）
    ```bash
    source setup.bash
    ros2 run openarm_care_motions care_motion_player overstep
    ```
