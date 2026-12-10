# Serval Linux / Jetson 端

以下命令在视觉工程根目录执行；路径按实际位置调整。

Linux/Jetson 端只启动视觉程序并由 C++ `SerialRecorder` 直发二进制 UDP，不做协议解算或绘图。

```bash
cd ~/sim_ws/JNU_vision_26_OrinNX
cmake --build build --target standard_mpc -j2
python3 tools/serval/linux/aim_bridge.py --config configs/balance1.yaml \
    --binary standard_mpc --target <Windows-IP> --port 9871
```

- 加 `--record` 可同时在 Jetson 保存原始 `.bin`；加 `--no-fps` 可关闭日志 FPS 转发。
- 详细参数、后台运行与停止命令见[实时解算](../docs/实时解算.md)与[功能与原理说明](../docs/功能与原理说明.md)。
