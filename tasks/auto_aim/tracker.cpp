#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <tuple>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
// A small observation-only fit, independent of MPC Target copies. No extra EKF.
struct Tracker::SpinFit
{
  struct Sample { double time, angle; };
  std::array<Sample, 96> samples{};
  int count = 0, bad = 0, confirmations = 0;
  double last_seen = -1, last_fit = -1, phase = 0, pending = 0;
  double period = 0, reference = 0, origin = 0;
  Eigen::Vector4d coefficients = Eigen::Vector4d::Zero();

  std::array<double, 3> estimate(double now) const
  {
    if (period == 0) return {0, 0, 0};
    const double k = 2 * CV_PI / period, t = now - reference;
    return {period, coefficients[1],
            -k * k * (coefficients[2] * std::sin(k * t) + coefficients[3] * std::cos(k * t))};
  }

  std::array<double, 3> update(double now, double measured_phase)
  {
    if (last_seen >= 0 && (now < last_seen || now - last_seen > 0.3)) *this = SpinFit{};
    if (now == last_seen) return estimate(now);
    phase = last_seen < 0 ? measured_phase : phase + tools::limit_rad(measured_phase - phase);
    last_seen = now;
    if (period > 0) {
      const double t = now - reference, k = 2 * CV_PI / period;
      const double predicted = origin + coefficients[0] + coefficients[1] * t +
                               coefficients[2] * std::sin(k * t) + coefficients[3] * std::cos(k * t);
      bad = std::abs(phase - predicted) > 0.15 ? bad + 1 : 0;
      if (bad >= 3) { period = 0; confirmations = 0; last_fit = -1; bad = 0; }
    }
    // At most 20 history samples/s and four frequency searches/s, regardless of camera FPS.
    if (count > 0 && now - samples[count - 1].time < 0.05) return estimate(now);
    if (count == static_cast<int>(samples.size())) {
      std::move(samples.begin() + 1, samples.end(), samples.begin());
      --count;
    }
    samples[count++] = {now, phase};
    if (count < 16 || (last_fit >= 0 && now - last_fit < 0.25)) return estimate(now);
    last_fit = now;

    double best_period = 0, best_score = 0.5;
    Eigen::Vector4d best_coefficients = Eigen::Vector4d::Zero();
    auto candidate = [&](double trial_period) {
      if (trial_period < 0.5 || trial_period > 4.0) return;
      int first = 0;
      while (first < count - 1 && now - samples[first].time > 1.6 * trial_period) ++first;
      const int n = count - first, train = n * 3 / 4;
      if (n < 16 || now - samples[first].time < 1.2 * trial_period) return;
      const double k = 2 * CV_PI / trial_period;
      Eigen::Matrix4d normal = Eigen::Matrix4d::Zero();
      Eigen::Vector4d rhs = Eigen::Vector4d::Zero();
      // Fit angular position: offset + mean*t + b*sin(k*t) + c*cos(k*t).
      // Held-out recent observations must improve on a straight line, not just training error.
      for (int j = 0; j < train; ++j) {
        const auto & sample = samples[first + j];
        const double t = sample.time - now;
        const Eigen::Vector4d row{1, t, std::sin(k * t), std::cos(k * t)};
        normal.noalias() += row * row.transpose();
        rhs.noalias() += row * (sample.angle - phase);
      }
      Eigen::LDLT<Eigen::Matrix4d> factor(normal);
      if (factor.info() != Eigen::Success || !factor.isPositive()) return;
      Eigen::Vector4d fit = factor.solve(rhs);
      const Eigen::Vector2d line = normal.topLeftCorner<2, 2>().ldlt().solve(rhs.head<2>());
      if (!fit.allFinite() || !line.allFinite()) return;
      double harmonic_error = 0, line_error = 0;
      for (int j = train; j < n; ++j) {
        const auto & sample = samples[first + j];
        const double t = sample.time - now, y = sample.angle - phase;
        const double predicted = fit[0] + fit[1] * t + fit[2] * std::sin(k * t) + fit[3] * std::cos(k * t);
        harmonic_error += (predicted - y) * (predicted - y);
        line_error += (line[0] + line[1] * t - y) * (line[0] + line[1] * t - y);
        const Eigen::Vector4d row{1, t, std::sin(k * t), std::cos(k * t)};
        normal.noalias() += row * row.transpose();
        rhs.noalias() += row * y;
      }
      if (line_error < 0.0009 * (n - train) || harmonic_error > 0.01 * (n - train)) return;
      const double score = 1 - harmonic_error / line_error;
      if (score <= best_score) return;
      fit = normal.ldlt().solve(rhs);
      const double amplitude = k * std::hypot(fit[2], fit[3]);
      if (!fit.allFinite() || amplitude < 0.3 || amplitude > 30 || std::abs(fit[1]) > 50) return;
      best_period = trial_period;
      best_score = score;
      best_coefficients = fit;
    };
    for (int i = 0; i < 15; ++i) candidate(0.5 + 0.25 * i);
    for (double step : {0.125, 0.0625, 0.015625}) {
      const double center = best_period;
      if (center > 0) { candidate(center - step); candidate(center + step); }
    }
    if (best_period == 0) {
      // A brief near-linear part of a sine is not evidence that periodic motion stopped.
      // Keep a recent fit while new observations still agree; the residual guard above
      // abandons it immediately when motion changes.
      if (period > 0 && bad == 0 && now - reference < std::min(period, 1.0)) return estimate(now);
      period = 0; confirmations = 0; return {0, 0, 0};
    }
    confirmations = pending > 0 && std::abs(best_period - pending) < 0.2 * pending ? confirmations + 1 : 1;
    pending = best_period;
    if (confirmations >= 2) {
      period = best_period;
      coefficients = best_coefficients;
      reference = now;
      origin = phase;
    }
    return estimate(now);
  }
};

Tracker::Tracker(
  const std::string & config_path, Solver & solver, bool use_configured_nis_soft_gate)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_rank_{static_cast<int>(ArmorPriority::fifth)}
{
  spin_fit_ = std::make_shared<SpinFit>();
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;
  if (yaml["max_track_dt"]) {
    max_track_dt_ = yaml["max_track_dt"].as<double>();
  }

  const auto gate = yaml["nis_soft_gate"];
  if (use_configured_nis_soft_gate && gate) {
    if (gate["enabled"]) {
      nis_soft_gate_config_.enabled = gate["enabled"].as<bool>();
    }
    if (gate["threshold_4d"]) {
      nis_soft_gate_config_.threshold_4d = gate["threshold_4d"].as<double>();
    }
    if (gate["max_r_scale"]) {
      nis_soft_gate_config_.max_r_scale = gate["max_r_scale"].as<double>();
    }
  }
}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;
  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > max_track_dt_) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // 过滤掉非我方装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 过滤前哨站顶部装甲板：顶板倾角约27.5°，侧板约-15°，若顶板模型重投影误差更小则剔除
  armors.remove_if([this](const auto_aim::Armor & a) {
    return a.name == ArmorName::outpost &&
           solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
             solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  });

  sort_armors(armors);

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else if (state_ == "tracking" && !armors.empty() && is_higher_priority(armors.front(), target_)) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  double threshold = 0.4;

  int recent_failures = std::accumulate(
    target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0);

  if (recent_failures >= (threshold * target_.ekf().window_size)) {
    tools::logger()->warn(
      "[Target] Bad Converge Found! Name: {} Failures: {}/{}", ARMOR_NAMES[target_.name],
      recent_failures, target_.ekf().window_size);
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > max_track_dt_) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  sort_armors(armors);
  sort_armors(temp_target.armors);

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && is_higher_priority(armors.front(), target_)) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    is_higher_priority(temp_target.armors.front(), target_) && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_rank_ = static_cast<int>(temp_target.armors.front().priority);
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && static_cast<int>(armors.front().priority) == omni_target_rank_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<Target> targets = {target_};
  return {switch_target, targets};
}

bool Tracker::is_higher_priority(const Armor & armor, const Target & target) const
{
  return armor.priority < target.priority;
}

void Tracker::sort_armors(std::list<Armor> & armors) const
{
  // 同优先级时仍选择靠近图像中心的装甲板。
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 优先级最高在首位(优先级越高数字越小)。
  armors.sort([this](const Armor & a, const Armor & b) {
    return a.priority < b.priority;
  });
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  solver_.solve(armor);

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);
  }

  else if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 1, 100, 1, 0.5, 0.5}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);
  }

  else {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);
  }

  target_.set_nis_soft_gate_config(nis_soft_gate_config_);
  *spin_fit_ = SpinFit{};
  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict_filter(t);

  std::vector<Armor> matched_armors;
  matched_armors.reserve(3);

  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    solver_.solve(armor);
    matched_armors.push_back(armor);
    if (target_.name == ArmorName::outpost && matched_armors.size() >= 3) break;
  }

  if (matched_armors.empty()) return false;

  if (target_.name == ArmorName::outpost) {
    target_.update_outpost(matched_armors);
    auto iter = target_.ekf().data.find("outpost_assignment_valid");
    if (iter != target_.ekf().data.end() && iter->second < 0.5) return false;
    return true;
  }

  for (const auto & armor : matched_armors) {
    target_.update(armor);
  }
  // Fit the filtered chassis phase once per image, avoiding noisy PnP plate switches.
  const double measured_phase = target_.ekf_x()[6];
  const auto fit = spin_fit_->update(std::chrono::duration<double>(t.time_since_epoch()).count(), measured_phase);
  target_.set_spin_motion(fit[0], fit[1], fit[2]);
  return true;
}

}  // namespace auto_aim
