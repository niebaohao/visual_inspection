# Serval 串口工具

Serval 只保留两个主体功能：

1. **低延迟实时解算与双图比对**：Jetson 通过二进制 UDP 直发原始串口帧，Windows 端完成协议解算并绘制 Yaw / Pitch 两幅对比图（含精准单位、主次网格、联动十字光标与框选缩放）。
2. **离线记录保存与深度解算**：实时保存/录制原始 `.bin`，支持交互式回放及离线批量生成 CSV、量化评估报告与波形图。

## 快速开始

- **Windows 启动实时接收**（主窗口 / 零 JSON 直连窗口二选一）：

  ```powershell
  py -3 tools/serval/windows/windows_gui.py --port 9871
  # 或零 JSON 直连 PyQtGraph 双图窗口：
  py -3 tools/serval/windows/native_scope.py --port 9871
  ```

- **Jetson 启动视觉并直发 UDP**（将 `192.168.1.100` 替换为 Windows IP）：

  ```bash
  python3 tools/serval/linux/aim_bridge.py --config configs/balance1.yaml \
      --binary standard_mpc --target 192.168.1.100 --port 9871
  ```

- **离线解算 `.bin`**（命令行或独立窗口）：

  ```powershell
  py -3 tools/serval/save/decode_serial_log.py 你的记录.bin --plot
  py -3 tools/serval/save/offline_decode.py
  ```

## 文档导航

| 文档                                                             | 内容                                                  |
| ---------------------------------------------------------------- | ----------------------------------------------------- |
| [实时解算](docs/实时解算.md)                                     | Windows 接收、Jetson UDP 发送、零 JSON 经典窗口与排错 |
| [录制与离线解码](docs/录制与离线解码.md)                         | 保存 `.bin`、录制、交互回放、离线报告与图像输出       |
| [功能与原理说明](docs/功能与原理说明.md)                         | 架构、二进制格式、时间轴精度、延迟预算与验证命令      |
| [Linux / Jetson](linux/README.md) · [Windows](windows/README.md) | 各平台入口速查                                        |

## 目录结构

| 路径                  | 职责                                                                              |
| --------------------- | --------------------------------------------------------------------------------- |
| `linux/aim_bridge.py` | Jetson 启动自瞄并直发原始 UDP（不做协议解析）                                     |
| `windows/`            | `windows_gui.py`（桌面双图）、`native_scope.py`（零 JSON 直连）、`start_gui.bat`  |
| `save/`               | `decode_serial_log.py`（离线解码/量化报告/绘图）、`offline_decode.py`（离线 GUI） |
| `lib/`                | 协议 CRC、RMSE 录制回放、UDP 接收、桌面宿主与误差/滞后分析                        |
| `web/`                | 精简双波形界面与本地工具交互                                                      |
| `monitor.py`          | 实时 UDP 解算后端与离线回放/解码调度                                              |
| `tests/`              | 核心单测、GUI 冒烟与链路延迟基准                                                  |
