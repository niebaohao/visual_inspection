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
namespace
{
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

// Linear speed factor in [0, 1] over |omega| in [0.5, 8.0] rad/s.
double spin_speed_factor(double omega)
{
  return std::clamp((std::abs(omega) - 0.5) / 7.5, 0.0, 1.0);
}
}  // namespace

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
  return plan_impl(std::move(target), bullet_speed, std::nullopt);
}

Plan Planner::plan(Target target, double bullet_speed, double gimbal_yaw, double gimbal_pitch)
{
  return plan_impl(std::move(target), bullet_speed, std::make_pair(gimbal_yaw, gimbal_pitch));
}

Plan Planner::plan_impl(
  Target target, double bullet_speed, std::optional<std::pair<double, double>> gimbal_yp)
{
  const Eigen::VectorXd x = target.ekf_x();
  const double speed_factor = std::abs(x[7]) > decision_speed_ ? 1.3 : 1.0;
  const double mpc_thresh = fire_thresh_ * speed_factor;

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
  const double impact_omega = target.ekf_x()[7];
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

  // 5. Fire control gates:
  // (1) MPC trajectory tracking (suppresses firing during plate-switch slews)
  constexpr int shoot_offset = 2;
  const double mpc_err_now = std::hypot(
    traj(0, HALF_HORIZON) - yaw_solver_->work->x(0, HALF_HORIZON),
    traj(2, HALF_HORIZON) - pitch_solver_->work->x(0, HALF_HORIZON));
  const double mpc_err_future = std::hypot(
    traj(0, HALF_HORIZON + shoot_offset) -
      yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset),
    traj(2, HALF_HORIZON + shoot_offset) -
      pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset));
  const bool mpc_ready = (mpc_err_now < mpc_thresh) && (mpc_err_future < mpc_thresh);

  // (2) Asymmetric incidence-angle gate linearly scheduled by |omega|
  const Eigen::Vector4d hit_xyza = impact_xyza.value();
  const double hit_dist = std::max(0.5, hit_xyza.head<2>().norm());
  const double los_yaw = std::atan2(hit_xyza.y(), hit_xyza.x());
  const double delta_hit = tools::limit_rad(hit_xyza[3] - los_yaw);
  bool angle_ok = true;
  if (target.name == ArmorName::outpost) {
    angle_ok = std::abs(delta_hit) <= 55.0 * kDeg2Rad;
  } else {
    const double s = spin_speed_factor(impact_omega);
    const double leaving_delta = (impact_omega >= 0.0) ? delta_hit : -delta_hit;
    const double max_leaving = (45.0 - 20.0 * s) * kDeg2Rad;
    const double max_coming = (45.0 + 10.0 * s) * kDeg2Rad;
    angle_ok = (leaving_delta <= max_leaving) && (-leaving_delta <= max_coming);
  }

  // (3) Pitch velocity stability gate
  const bool pitch_calm = std::abs(plan.pitch_vel) < 1.5;

  // (4) Closed-loop physical gimbal alignment & target convergence gate
  bool gimbal_ready = true;
  bool target_ok = !target.diverged();
  if (gimbal_yp.has_value()) {
    const double eff_half_w = (target.armor_type == ArmorType::big) ? 0.095 : 0.055;
    const double eff_half_h = 0.045;
    const double cos_factor = std::max(0.35, std::cos(delta_hit));
    const double yaw_tol = std::atan((eff_half_w * cos_factor) / hit_dist);
    const double pitch_tol = std::atan(eff_half_h / hit_dist);
    const double yaw_err = std::abs(tools::limit_rad(plan.target_yaw - gimbal_yp->first));
    const double pitch_err = std::abs(plan.target_pitch - gimbal_yp->second);
    gimbal_ready = (yaw_err < yaw_tol) && (pitch_err < pitch_tol);
    target_ok = target.convergened();
  }

  plan.fire = mpc_ready && gimbal_ready && angle_ok && pitch_calm && target_ok;
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) return {false};

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan_impl(std::move(*target), bullet_speed, std::nullopt);
}

Plan Planner::plan(
  std::optional<Target> target, double bullet_speed, double gimbal_yaw, double gimbal_pitch)
{
  if (!target.has_value()) return {false};

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan_impl(std::move(*target), bullet_speed, std::make_pair(gimbal_yaw, gimbal_pitch));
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
  auto max_pitch_acc = std::clamp(tools::read<double>(yaml, "max_pitch_acc"), 5.0, 25.0);
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");
  if (Q_pitch.size() >= 2 && Q_pitch[1] <= 0.0) {
    Q_pitch[1] = 2e3;
  }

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
  if (armor_list.empty()) return Eigen::Vector4d::Zero();

  if (target.name == ArmorName::outpost) {
    Eigen::Vector4d best_xyza = armor_list.front();
    double min_dist = 1e10;
    for (const auto & xyza : armor_list) {
      const double dist = xyza.head<2>().norm();
      if (dist < min_dist) {
        min_dist = dist;
        best_xyza = xyza;
      }
    }
    return best_xyza;
  }

  const Eigen::VectorXd x = target.ekf_x();
  const double center_yaw = std::atan2(x[2], x[0]);
  const double omega = x[7];
  const double bias = spin_speed_factor(omega) * (18.0 * kDeg2Rad);
  const double preferred_delta = (omega >= 0.0) ? -bias : bias;

  Eigen::Vector4d best_xyza = armor_list.front();
  double best_err = 1e10;
  for (const auto & xyza : armor_list) {
    const double delta = tools::limit_rad(xyza[3] - center_yaw);
    const double err = std::abs(tools::limit_rad(delta - preferred_delta));
    if (err < best_err) {
      best_err = err;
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
