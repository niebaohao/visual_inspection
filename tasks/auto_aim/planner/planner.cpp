#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

Plan Planner::plan(Target target, double bullet_speed)
{
  const double fire_thresh =
    std::abs(target.ekf_x()[7]) > decision_speed_ ? fire_thresh_ * 2.5 : fire_thresh_;

  //  Check bullet speed
  if (bullet_speed < 10 || bullet_speed > 30) {
    bullet_speed = 22;
  }
  // bullet_speed =12.0;
  // 1. Predict fly_time (two-step fixed-point iteration for moving/spinning targets)
  const Eigen::Vector4d xyza0 = select_armor(target);
  auto bullet_traj = tools::Trajectory(bullet_speed, xyza0.head<2>().norm(), xyza0.z());
  if (bullet_traj.unsolvable) {
    tools::logger()->warn("Unsolvable target {:.2f}: initial trajectory", bullet_speed);
    return {false};
  }
  const double fly_time0 = bullet_traj.fly_time;
  target.predict(fly_time0);
  const Eigen::Vector4d xyza1 = select_armor(target);
  const auto refined_traj = tools::Trajectory(bullet_speed, xyza1.head<2>().norm(), xyza1.z());
  if (!refined_traj.unsolvable) {
    target.predict(refined_traj.fly_time - fly_time0);
  }

  // 2. Get trajectory
  double yaw0;
  Trajectory traj;
  // aim() 在这里记录的 debug_xyza 就是“弹丸命中时刻”的瞄准装甲板位姿；
  // get_trajectory() 为了让 MPC 有半个预测窗的前瞻，会继续把目标预测到命中时刻之后
  // HALF_HORIZON * DT（0.5 s）并不断覆盖 debug_xyza。若不恢复，调试图里的红框
  // （预测瞄准点）就会比真实瞄准点超前 0.5 s 的目标位移，看上去“预测框超前”。
  std::optional<Eigen::Vector4d> impact_xyza;
  try {
    yaw0 = aim(target, bullet_speed)(0);
    impact_xyza = debug_xyza;
    traj = get_trajectory(target, yaw0, bullet_speed);
  } catch (const std::exception & e) {
    if (impact_xyza.has_value()) debug_xyza = impact_xyza.value();
    tools::logger()->warn("Unsolvable target {:.2f}: {}", bullet_speed, e.what());
    return {false};
  }
  debug_xyza = impact_xyza.value();

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  auto shoot_offset_ = 2;
  plan.fire =
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh;
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) return {false};

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

Eigen::Vector4d Planner::select_armor(const Target & target) const
{
  const auto armor_list = target.armor_xyza_list();
  const auto & x = target.ekf_x();
  const double omega = x[7];
  // Lead plate switching by the ~15 ms firing delay along the spin direction so
  // shots do not chase an outgoing plate past +45 deg.
  const bool apply_bias = target.name != ArmorName::outpost && std::abs(omega) > 1.5;
  const double phase_bias = apply_bias ? std::clamp(omega * 0.015, -0.15, 0.15) : 0.0;
  const double center_dist = std::hypot(x[0], x[2]);
  const double center_yaw = std::atan2(x[2], x[0]);

  Eigen::Vector4d best_xyza = Eigen::Vector4d::Zero();
  double min_score = 1e10;
  for (const auto & xyza : armor_list) {
    double score = xyza.head<2>().norm();
    if (phase_bias != 0.0 && center_dist > 1e-3) {
      const double r = std::hypot(x[0] - xyza[0], x[2] - xyza[1]);
      const double delta = tools::limit_rad(xyza[3] - center_yaw);
      score = std::sqrt(
        std::max(0.0, center_dist * center_dist + r * r -
                        2.0 * center_dist * r * std::cos(delta + phase_bias)));
    }
    if (score < min_score) {
      min_score = score;
      best_xyza = xyza;
    }
  }
  return best_xyza;
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  const Eigen::Vector4d xyza = select_armor(target);
  debug_xyza = xyza;

  const double min_dist = xyza.head<2>().norm();
  const auto azim = std::atan2(xyza.y(), xyza.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyza.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

Trajectory Planner::get_trajectory(Target & target, double yaw0, double bullet_speed)
{
  Trajectory traj;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = aim(target, bullet_speed);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HALF_HORIZON] = 0
  auto yaw_pitch = aim(target, bullet_speed);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto yaw_pitch_next = aim(target, bullet_speed);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}
}  // namespace auto_aim
