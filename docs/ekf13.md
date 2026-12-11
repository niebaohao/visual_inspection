# 13 维自旋 EKF 与解析预测

状态顺序为 `[xc, vx, yc, vy, zc, vz, theta, omega, r, dr, dh, alpha, mean_omega]`。
前 11 维索引保持不变，新增角加速度 `alpha` 和平均角速度 `mean_omega`。

周期由原有观测拟合器识别，频率 `k = 2*pi/period` 仍是外部模型参数，不是新增状态。
周期可信时，旋转连续模型为：

```
theta' = omega
omega' = alpha
alpha' = -k*k*(omega - mean_omega)
mean_omega' = 0
```

`spin_transition.hpp` 给出该线性子系统的解析转移矩阵，包括负时间步。
滤波与 MPC 使用同一矩阵传播状态和协方差；旧的 0.15 秒局部二次拟合、
`fast_dw`/`fast_acc`、指数衰减外挂相位修正已移除。
原装甲板观测几何保留，观测雅可比扩展到 13 列；两个新增状态通过交叉协方差获得观测更新。

新周期首次锁定或周期相对变化超过 25% 时，拟合结果仅初始化新增状态及其协方差。
常规拟合刷新不覆盖 EKF 后验。周期失锁时退回原恒角速度预测，避免没有周期证据时强行外推角加速度。
前哨站仍使用原有恒角速度逻辑，但状态、协方差和多装甲板观测矩阵统一支持 13 维。

平移及角速度原过程噪声保持原尺度。周期模型新增角加速度、平均角速度过程噪声对角项分别为
`25*abs(dt)`、`0.25*abs(dt)`。这些是初始工程参数，需要通过独立实测验证。

## 编译和验证

在本机已配置的构建目录中：

```bash
source /home/qian/sim_ws/tools/linux/env.sh
cmake -S . -B build_fit -DBUILD_TESTING=ON
cmake --build build_fit --target sim_mpc target_analytic_test -j2
ctest --test-dir build_fit --output-on-failure
```

`target_analytic_test` 验证解析正弦解、正反向传播、时间拆分一致性、实际 Target 的 MPC
回退往返、13 维后验协方差、隐状态观测更新、失锁回退以及前哨站多装甲板更新。
仿真遥测增加 `model=ekf13_analytic` 和 `state_dim=13`，可检查实际运行的二进制版本。

本次测试的旧二进制、运行脚本、构建日志和原始逐发数据保存于
`/home/qian/sim_ws/.logs/13d-20261211/`，旧二进制为 `sim_mpc_11d`。

后续可选优化及默认保留原版的决策见 [优化说明](ekf13_optimization.md) 和 [独立成对回归结果](ekf13_optimization_evaluation.md)。
