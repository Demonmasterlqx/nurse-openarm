
以每1秒一次的频率检查 can 口

```bash
sudo ./service/openarm-can-setup/install.sh --interval 1 can_left can_right
```

卸载

```bash
sudo ./service/openarm-can-setup/uninstall.sh
```

查看日志

```bash
journalctl -u openarm-can-setup.service -f
```