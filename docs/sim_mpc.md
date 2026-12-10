# sim_mpc 编译与控制

`sim_mpc` 通过仿真相机和 IPC 接入检测、跟踪与瞄准流程，不需要物理相机或电控板。

## 一键启动

```bash
cd ~/sim_ws
FIRE=0 bash rm_aim_sim/run_ubuntu.sh
```

需要算法自动发射时改用 `FIRE=1`。窗口内的手动发射、瞄准开关和发射模式见 [工作区控制表](https://github.com/19260817nbh-commits/simulate#窗口控制)。

## 只编译

```bash
bash ~/sim_ws/rm_aim_sim/tools/linux/build_sim.sh
```

输出为 `~/sim_ws/JNU_vision_26_OrinNX/build_sim/sim_mpc`。
脚本自动加载 `.deps` 中的依赖并重新配置 CMake，随后执行增量编译。

## 双终端调试

终端一：只启动图形仿真，打开外部控制。

```bash
cd ~/sim_ws
source rm_aim_sim/tools/linux/env.sh
bash rm_aim_sim/run.sh -- --remote
```

终端二：启动视觉并显示检测角点。

```bash
cd ~/sim_ws
source rm_aim_sim/tools/linux/env.sh
cd JNU_vision_26_OrinNX
./build_sim/sim_mpc configs/sim.yaml --no-fire --debug-draw
```

同通道只能运行一个视觉客户端。手动启动时，不要同时打开仿真中的“连接程序”。

## 程序参数

| 参数                  | 用途                                                                |
| --------------------- | ------------------------------------------------------------------- |
| `--no-fire`           | 初始关闭自动发射；运行中仍以仿真控制台的模式为准                    |
| `--debug-draw`        | 打开检测图像窗口，按 **Q** 或 **Esc** 退出                          |
| `--channel=team1`     | 指定 IPC 通道，两端必须一致                                         |
| `--duration=10`       | 模型加载后运行 10 秒，再退出                                        |
| `--send-period-ms=20` | 设置控制发送周期                                                    |
| `--max-obs-age=0.5`   | 设置观测过期阈值；配置中的 `sim.max_observation_age` 存在时覆盖此值 |
| `--help`              | 显示参数说明                                                        |

## 停止与日志

- 一键启动：终端按 **Ctrl+C** 或关闭仿真窗口。
- 只停止 UI 启动的视觉程序：关闭“连接程序”。
- 手动启动：视觉终端按 **Ctrl+C**；图像窗口也可按 **Q** 或 **Esc**。
- UI 启动日志：`/tmp/sim_mpc_<channel>.log`，默认通道为 `default`。

```bash
tail -f /tmp/sim_mpc_default.log
```

按 **Ctrl+C** 结束日志查看，不会停止视觉程序。

依赖安装、权限与启动错误处理见 [Ubuntu 指南](https://github.com/19260817nbh-commits/simulate/blob/main/LINUX-SETUP.md)。
