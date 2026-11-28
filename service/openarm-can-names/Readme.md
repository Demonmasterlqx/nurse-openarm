
按 USB2CANFD（gs_usb 固件）的序列号固定 CAN 接口名：`can_right` 右臂，`can_left` 左臂。内核只分配 `canN`，与这两个名字不会冲突。

适配器插入时 udev 启动 `openarm-can-names.service`，按序列号改名。序列号和目标名各自唯一。目标名由映射外设备占用时中止；由映射内 CAN 设备占用时先把它挪到空闲临时名，避免开机枚举顺序相反时两次改名都失败、左右静默互换。改名后接口为 down，`openarm-can-setup` 会按 CAN FD 1M/5M 重新拉起。

安装（默认映射）

```bash
sudo ./service/openarm-can-names/install.sh
```

自定义映射

```bash
sudo ./service/openarm-can-names/install.sh 14AA044B241402B10DDBDAFE448040BB=can_right FCF3D16BD38FE455EB86E866F078A6D1=can_left
```

查看适配器序列号

```bash
for n in /sys/class/net/can*; do echo "${n##*/} $(cat $(readlink -f $n/device)/../serial)"; done
```

卸载

```bash
sudo ./service/openarm-can-names/uninstall.sh
```

查看日志

```bash
journalctl -u openarm-can-names.service
```
