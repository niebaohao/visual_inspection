# 用 rm_aim_sim 跑自瞄（sim_mpc）

`sim_mpc` 是给本仓库新增的仿真适配器：**只做 detect + 瞄准 + 射击**，不接相机、电控、CAN、串口、ROS。

## 数据流

```text
rm_aim_sim (Linux, 图形模式, --remote)
   │  /dev/shm/rm_aim_sim_<channel>/state.json + frame-*.raw + frame.json
   ▼
sim::LocalSimClient           读状态/同帧图像，写 command.json
   ▼
auto_aim::YOLO (TensorRT)     detect -> std::list<Armor>
   ▼
auto_aim::Tracker             EKF 跟踪 -> std::list<Target>
   ▼
auto_aim::Planner             tinyMPC -> Plan{control, fire, yaw, pitch, ...}
   ▼
command.json                  control/fire/yaw/pitch，20 ms 重发
```

- 时间：用 `frame.sim_time` 建合成 `steady_clock::time_point`，Tracker/Target 只做相对 dt。
- 姿态：用**同帧** `gimbal.quaternion_wxyz`（w,x,y,z）；不用最新 state 覆盖图像姿态。
- 阵营：每帧按 `appearance.team` 设置 `Tracker::set_enemy_color`。
- 标定：`configs/sim.yaml` 与仿真默认相机一致（1440×1080、fx=fy=1303.6753、零畸变、`R_camera2gimbal`/`t_camera2gimbal` 见配置）。
- 弹速：运行时取 `state.weapon.speed`（默认 23 m/s），Planner 会 clamp 到 [10, 30]。
- `fire` 是持续许可：`auto_fire && plan.control && plan.fire` 才置 true；无目标/暂停/断流/外控关闭都发 `control=false, fire=false`。

## 新增文件

| 文件 | 作用 |
|---|---|
| `src/sim_client.hpp` / `.cpp` | rm_aim_sim v2 协议客户端（原子写、flock、UID/0700、帧校验） |
| `src/sim_mpc.cpp` | 适配器主程序 |
| `configs/sim.yaml` | 仿真配置：TRT yolov5、仿真标定、0 偏角、`auto_fire` |
| `CMakeLists.txt` | 新增 `sim_mpc` 目标 |

## 平台要求

- Linux x86_64 或 aarch64，NVIDIA GPU。
- CUDA 12.8、TensorRT 10.x。**Orin 上编的 `.engine` 不能拿到 x86 用**：`sim.yaml` 指向 `assets/0526.onnx`，首次运行会生成同目录 `assets/0526.engine`；删掉该 engine 会重新生成。
- OpenVINO 2024.6（工程 CMake 仍强制要求，路径 `/opt/intel/openvino_2024.6.0`）。
- OpenCV、Eigen、yaml-cpp、fmt、spdlog、nlohmann-json、Ceres（auto_buff 配置阶段需要）。

## 编译

```bash
cd JNU_vision_26_OrinNX
cmake -S . -B build_sim -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CUDA_COMPILER=/usr/local/cuda-12.8/bin/nvcc \
  -DCUDA_INCLUDE_DIR=/usr/local/cuda-12.8/include \
  -DCUDA_CUDART_LIBRARY=/usr/local/cuda-12.8/lib64/libcudart.so \
  -DCMAKE_LIBRARY_PATH=/opt/tensorrt/lib \
  -DCMAKE_INCLUDE_PATH=/opt/tensorrt/include
cmake --build build_sim --target sim_mpc -j"$(nproc)"
```

首次运行构建 engine 需要几十秒到几分钟，取决于 GPU。

## 运行

```bash
# 终端一：仿真，图形模式，打开外部控制
./run.sh -- --remote            # 在 rm_aim_sim 仓库根目录

# 终端二：自瞄
cd JNU_vision_26_OrinNX
./build_sim/sim_mpc configs/sim.yaml            # 开火
./build_sim/sim_mpc configs/sim.yaml --no-fire # 只检测/瞄准，不开火
```

可选参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `--channel=default` | `default` | 必须与仿真 `[ipc].channel` 一致 |
| `--no-fire` | 关 | 只控制不开火，用于先验证检测/跟踪 |
| `--max-obs-age=0.2` | 0.2 s | 目标/图像过期阈值，超过就停火 |
| `--send-period-ms=20` | 20 | 指令重发周期；须远小于 250 ms 看门狗 |
| `--duration=0` | 0 | 运行秒数，0 为无限 |
| `--debug-draw` | 关 | 画检测角点并显示窗口 |

## 验收顺序

1. `--no-fire` 跑 10 s：日志里 `frames`、`detections` 增长，`tracker` 进入 `tracking`。
2. 静止靶：`plan.yaw/pitch` 接近仿真反馈的实际姿态，`gimbal` 变化方向与目标一致。
3. 平移/自转靶（`configs/translate.cfg` / `spin.cfg`）：看目标是否稳定、是否频繁 lost。
4. 开火：看仿真 UI 的发射数、命中数、血量；`stats.hit` 应增长。
5. 关掉仿真或 Ctrl+C 客户端：仿真应停火（看门狗 250 ms），不残留出膛指令。

## 已知差异

- 仿真枪口沿瞄准方向前移 `barrel_length=0.22 m` 出膛，本工程按云台中心算弹道，存在约 0.22 m 系统偏差；先验证命中趋势，需要时再补偿。
- 仿真目标只有四块装甲，没有车体碰撞；装甲倾角、灯条尺寸与实车不同。
- 曝光/发光表现是仿真近似，检测模型可能存在域差异；先调仿真曝光增益和 `min_confidence`，不要改算法阈值掩盖识别问题。
- `Tracker` 内部按 1440×1080 图像中心排序；换分辨率必须同步改配置并重启。

## 常见问题

| 现象 | 检查 |
|---|---|
| 启动报 `IPC directory must belong...` / `Start the simulator first` | 仿真必须图形模式且 `--remote`，同用户同 channel |
| `Frame timeout` | 仿真不能 `--headless`，也不能只有 `--no-ipc` |
| engine 反序列化失败 | 删 `assets/0526.engine`，确认 `sim.yaml` 指向 `assets/0526.onnx`，用本机 GPU 重新生成 |
| CMake 找不到 `nvinfer` | 配置时加 `-DCMAKE_LIBRARY_PATH=/opt/tensorrt/lib` 和 `-DCMAKE_INCLUDE_PATH=/opt/tensorrt/include` |
| CMake 找不到 OpenVINO | 安装到 `/opt/intel/openvino_2024.6.0`，或改三处 CMakeLists 里的 `OpenVINO_DIR` |
| 一直 `detections=0` | 看仿真曝光增益、目标距离/朝向；用 `--debug-draw` 看模型输出；确认 `enemy_color` 与 `appearance.team` 一致 |
| 云台转反 / 俯仰反 | 检查 `R_camera2gimbal`、`R_gimbal2imubody=单位阵`、`yaw_offset/pitch_offset=0` |
