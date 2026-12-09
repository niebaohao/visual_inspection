# sim_mpc 编译与控制指令

```bash
# 编译 sim_mpc
SIM_ROOT=~/sim_ws bash ~/sim_ws/tools/linux/build_sim.sh

# 一键启动（仿真 + UI 自瞄控制台）
bash ~/sim_ws/run_ubuntu_sim.sh

# 手动命令行运行 sim_mpc（需先以 --remote 启动 rm_aim_sim）
cd ~/sim_ws/JNU_vision_26_OrinNX
./build_sim/sim_mpc configs/sim.yaml                 # 默认：按仿真 UI 面板设置控制瞄准与开火
./build_sim/sim_mpc configs/sim.yaml --no-fire       # 初始禁射（可在仿真 UI 随时切换）
./build_sim/sim_mpc configs/sim.yaml --debug-draw    # 打开 OpenCV 检测角点窗口（按 q 退出）
./build_sim/sim_mpc configs/sim.yaml --channel=team1 # 指定 IPC 通道（对应 /dev/shm/rm_aim_sim_team1）
```
