# Serval Windows 端

Windows 端承担全部协议解算、双图波形绘制与离线录制解码。

```powershell
# 首次安装依赖
py -3 -m pip install -r tools/serval/requirements_native.txt

# 方式 A：QtWebEngine 桌面双图界面（支持交互回放与本地工具）
py -3 tools/serval/windows/windows_gui.py --port 9871
# 或双击 tools\serval\windows\start_gui.bat

# 方式 B：零 JSON 直连 PyQtGraph 双图窗口（极低开销）
py -3 tools/serval/windows/native_scope.py --port 9871
```

- 详细操作、防火墙规则及离线工具见[实时解算](../docs/实时解算.md)和[录制与离线解码](../docs/录制与离线解码.md)。
