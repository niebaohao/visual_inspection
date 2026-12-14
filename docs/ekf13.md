# 13 维自旋 EKF 与解析预测

## 1. 状态定义与解析转移

状态向量为 13 维（前 11 维与历史 11 维模型完全兼容）：

```text
[xc, vx, yc, vy, zc, vz, theta, omega, r, dr, dh, alpha, mean_omega]
```

其中新增 `alpha`（角加速度，`x[11]`）与 `mean_omega`（平均角速度，`x[12]`）。

当观测拟合器识别到可信周期 `period > 0.2 s`（角频率 `k = 2*pi / period`）时，旋转子空间满足连续谐振动力学：

```text
theta'      = omega
omega'      = alpha
alpha'      = -k^2 * (omega - mean_omega)
mean_omega' = 0
```

- `tasks/auto_aim/spin_transition.hpp` 给出该线性系统的闭式 13×13 状态转移矩阵 `F(dt, period)`，含小相位级数展开及**负时间步精确逆**（`F(-dt) * F(dt) = I`）。
- 滤波更新与 MPC 参考轨迹采样共用同一解析转移矩阵；周期未锁定或失锁（`period == 0`）以及前哨站目标自动退回恒角速度模型。
- 观测雅可比扩展至 13 列（新增两列为 0），`alpha` 与 `mean_omega` 通过交叉协方差接受装甲板观测修正。

## 2. 周期识别、相关观测融合与抗退化保护

- **观测周期识别（`tasks/auto_aim/spin_fitter.hpp`）**：
  - 搜索周期范围 `0.3 ~ 4.0 s`（覆盖高频变速与常规正弦变速），采用留出集直线对比、频率 Fisher 信息不确定度门限以及**自旋准入门槛**（要求显著平均转速或累计转角跨度，防止纯平移视角漂移与静态噪声误锁）。
  - 锁定时若单频谐波跟踪残差升高（如多正弦复合变速 `custom` 或转速突变），自动输出模型失配度，动态退火角速度过程噪声并加快解锁回退。
- **协方差交集融合（`Target::fuse_spin_motion`）**：
  - 拟合器与 EKF 共用历史相位，仅在新 generation 产出时按保守先验权重做协方差交集（Covariance Intersection）融合（支持 2 维 `{mean_omega, alpha}` 或 3 维 `{omega, mean_omega, alpha}`），绝不逐帧硬覆盖后验。
- **平移机动增强**：
  - 非切板帧只用纯横向/俯仰角新息判定平移机动（剔除 4–6 m 下单目 PnP 测距噪声），触发门槛随距离放宽为 `0.025 + 0.006 * d`，且连续 2 帧越限才抬升平移过程噪声（上限 5×）；
- **火控与弹道**：
  - `Planner` 执行两步弹道飞行时间迭代，选板为纯最近水平距离（不再叠加自旋方向相位偏置）；
  - `Planner` 与 `sim_mpc` 的开火门限按小装甲板物理半宽随目标水平距离缩放 `atan(0.068 / d) + 0.003 rad`，并受配置门限封顶；`Planner` 高速放大由 2.5× 收到 1.3×。`sim_mpc` 同时要求真实目标瞄准角与 `plan.fire` 满足条件，避免切板过渡空档误射。

## 3. 配置契约（默认即完整态）

- 13 维优化自旋模型已固化为 `Tracker` 的内置默认：提前锁定（`min_cycles: 0.85`，双次确认）、瞬时角速度 3 维融合、Simpson 积分谐波过程噪声与失配退火对 `configs/sim.yaml` 及实车配置（如 `balance1.yaml`）开箱生效（遥测标识 `model = ekf13_opt`）。
- 不再保留 `configs/sim_optimized.yaml`；`configs/sim.yaml` 显式列出当前默认 `spin_model` 参数以便覆盖。如确需回到保守基线，可在配置中显式写入 `min_cycles: 1.2`、`search_interval: 0.25`、`max_relative_uncertainty: 0`、`minimum_amplitude: 0.3`、`fusion_weight: 1.0`、`fuse_omega: false`、`harmonic_omega_q_scale: 1.0`、`integrated_alpha_q: false`。

```yaml
spin_model:
  min_cycles: 0.85
  search_interval: 0.2
  max_relative_uncertainty: 0.25
  minimum_amplitude: 0.5
  fusion_weight: 0.95
  fuse_omega: true
  lock_fusion_weight: 0.8
  harmonic_omega_q_scale: 0.15
  integrated_alpha_q: true
  alpha_q: 25.0
  mean_q: 0.25
  holdout_fraction: 0.25
  single_confirm_uncertainty: 0.0
```

## 4. 编译与单元测试

```bash
source /home/qian/sim_ws/rm_aim_sim/tools/linux/env.sh
cmake -S . -B build_fit -DBUILD_TESTING=ON
cmake --build build_fit --target sim_mpc target_analytic_test -j2
ctest --test-dir build_fit --output-on-failure
```

`tests/target_analytic_test.cpp` 覆盖正反向解析转移、时间细分一致性、MPC 往返无漂移、13 维协方差正定性、2 维/3 维协方差交集信息形式、快周期识别、恒速/静态/平移伪漂移零误锁、谐波失配退火以及前哨站多板观测更新。
