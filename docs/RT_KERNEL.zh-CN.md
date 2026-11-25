# PREEMPT_RT 实时内核

控制主机（Intel N250，4 核，Ubuntu 24.04）默认引导自编译的主线 PREEMPT_RT 内核 `6.18.65-rt-openarm`。主线 6.12 起已内置 PREEMPT_RT，无需额外补丁。

## 内核配置

以 `/boot/config-7.0.0-43-generic` 为基础，经 `scripts/config` 修改：

- `PREEMPT_RT=y`，关闭 `PREEMPT_DYNAMIC` / `PREEMPT_VOLUNTARY` / `PREEMPT_LAZY` / `PREEMPT`
- `HZ=1000`，保留 `NO_HZ_FULL=y`
- 清空 `SYSTEM_TRUSTED_KEYS`、`SYSTEM_REVOCATION_KEYS`，关闭调试信息，`LOCALVERSION=-rt-openarm`
- CAN 适配器驱动 `CAN_GS_USB=m` 保持开启

源码与构建产物位于 `~/rt-kernel/`，用 `make -j4 bindeb-pkg` 生成 `linux-image-6.18.65-rt-openarm` 和 `linux-headers-6.18.65-rt-openarm` 两个 deb 并以 `dpkg -i` 安装。Secure Boot 已关闭，自签内核可直接引导。

## 引导

`/etc/default/grub` 设为 `GRUB_DEFAULT=saved`，内核参数追加 `panic=10`。默认项通过 GRUB 菜单 ID 固定，不受新 generic 内核排序影响：

```bash
sudo grub-set-default "gnulinux-advanced-<root-uuid>>gnulinux-6.18.65-rt-openarm-advanced-<root-uuid>"
sudo grub-editenv list
```

回退到 generic 内核：`sudo grub-set-default 0 && sudo reboot`。试验新内核时用 `sudo grub-reboot "<菜单项>"` 一次性引导，引导失败会 panic 后重启回到已保存的默认项。

## 实时权限

`/etc/security/limits.d/90-openarm-realtime.conf`：

```
@realtime - rtprio 98
@realtime - memlock unlimited
```

`minipc` 已加入 `realtime` 组。`ros2_control_node` 启动时日志应出现 `Successful set up FIFO RT scheduling policy with priority 50`。

## 实测结果（2026-11-26，空载）

| 项目 | 结果 |
| --- | --- |
| `cyclictest -m -S -p 95 -i 1000 -D 60` | 4 核最大延迟 26–35 µs，平均 2 µs |
| 1 kHz 假硬件控制冒烟 (v2) | 通过，1 次 overrun（控制器激活期间） |
| MoveIt 冒烟 (v2) | 通过，1 次 overrun（控制器激活期间） |
| 遥操作脚本圆周 (v2) | 左/右 RMS 1.033 / 1.050 mm，切回 trajectory 正常 |
| `gs_usb`、`can0`/`can1` | 驱动加载，接口存在 |

非实时 7.0 generic 内核下同样测试每次 7–14 次 overrun。剩余 overrun 出现在控制器激活时（KDL 初始化与内存分配），稳态循环未见超时。

## 后续可选

- `isolcpus=3 nohz_full=3 rcu_nocbs=3` 隔离一个核给 `ros2_control_node`，并以 `cpu_affinity` 参数绑定
- 在负载（`stress-ng`、相机、MoveIt 规划）下复测 `cyclictest`
- 实机 CAN 下复测 overrun 与 `read`/`write` 耗时
