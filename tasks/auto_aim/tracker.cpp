#include "tracker.hpp"
#include "spin_fitter.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <tuple>
#include <stdexcept>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
struct Tracker::SpinFit : SpinFitter {};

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
  // The optimized 13-state spin model is the built-in default; any config may
  // still override it through the spin_model section.
  spin_fit_->min_cycles = 0.85;
  spin_fit_->search_interval = 0.2;
  spin_fit_->max_relative_uncertainty = 0.25;
  spin_fit_->minimum_amplitude = 0.5;
  spin_fit_->estimate_covariance = true;
  spin_model_config_.omega_q_scale = 0.15;
  spin_model_config_.integrated_alpha_q = true;
  spin_model_config_.alpha_q = 25.0;
  spin_model_config_.mean_q = 0.25;
  auto yaml = YAML::LoadFile(config_path);
  const auto spin = yaml["spin_model"];
  bool lock_weight_configured = false;
  bool fusion_weight_configured = false;
  if (spin) {
    if (spin["min_cycles"]) spin_fit_->min_cycles = spin["min_cycles"].as<double>();
    if (spin["search_interval"]) spin_fit_->search_interval = spin["search_interval"].as<double>();
    if (spin["max_relative_uncertainty"]) spin_fit_->max_relative_uncertainty = spin["max_relative_uncertainty"].as<double>();
    if (spin["minimum_amplitude"]) spin_fit_->minimum_amplitude = spin["minimum_amplitude"].as<double>();
    if (spin["fusion_weight"]) {
      spin_fusion_weight_ = spin["fusion_weight"].as<double>();
      fusion_weight_configured = true;
    }
    if (spin["fuse_omega"]) spin_fuse_omega_ = spin["fuse_omega"].as<bool>();
    if (spin["lock_fusion_weight"]) {
      lock_fusion_weight_ = spin["lock_fusion_weight"].as<double>();
      lock_weight_configured = true;
    }
    if (spin["holdout_fraction"]) spin_fit_->holdout_fraction = spin["holdout_fraction"].as<double>();
    if (spin["single_confirm_uncertainty"])
      spin_fit_->single_confirm_uncertainty = spin["single_confirm_uncertainty"].as<double>();
    if (spin["harmonic_omega_q_scale"])
      spin_model_config_.omega_q_scale = spin["harmonic_omega_q_scale"].as<double>();
    if (spin["integrated_alpha_q"])
      spin_model_config_.integrated_alpha_q = spin["integrated_alpha_q"].as<bool>();
    if (spin["alpha_q"]) spin_model_config_.alpha_q = spin["alpha_q"].as<double>();
    if (spin["mean_q"]) spin_model_config_.mean_q = spin["mean_q"].as<double>();
  }
  if (!lock_weight_configured && fusion_weight_configured) lock_fusion_weight_ = spin_fusion_weight_;
  if (!(spin_fit_->min_cycles >= 0.6 && spin_fit_->min_cycles <= 2.0) ||
      !(spin_fit_->search_interval >= 0.05 && spin_fit_->search_interval <= 1.0) ||
      !(spin_fit_->max_relative_uncertainty >= 0 && spin_fit_->max_relative_uncertainty <= 1.0) ||
      !(spin_fit_->minimum_amplitude > 0 && spin_fit_->minimum_amplitude <= 30) ||
      !(spin_fusion_weight_ >= 0.8 && spin_fusion_weight_ <= 1.0) ||
      !(lock_fusion_weight_ >= 0.5 && lock_fusion_weight_ <= 1.0) ||
      !(spin_fit_->holdout_fraction >= 0.0 && spin_fit_->holdout_fraction <= 0.75) ||
      !(spin_fit_->single_confirm_uncertainty >= 0.0 &&
        spin_fit_->single_confirm_uncertainty <= 1.0) ||
      !(spin_model_config_.omega_q_scale >= 0.0 && spin_model_config_.omega_q_scale <= 1.0) ||
      !(spin_model_config_.alpha_q > 0.0 && spin_model_config_.mean_q > 0.0))
    throw std::invalid_argument("Invalid spin_model configuration");
  if (spin_fuse_omega_ && spin_fusion_weight_ >= 1.0)
    throw std::invalid_argument("spin_model.fuse_omega requires fusion_weight < 1");
  if (spin_fit_->single_confirm_uncertainty > 0 && spin_fusion_weight_ >= 1.0 &&
      spin_fit_->max_relative_uncertainty <= 0)
    throw std::invalid_argument(
      "spin_model.single_confirm_uncertainty requires covariance estimation");
  spin_fit_->estimate_covariance = spin_fusion_weight_ < 1.0;
  spin_optimization_enabled_ = spin_fusion_weight_ < 1.0 || spin_fit_->min_cycles != 1.2 ||
    spin_fit_->search_interval != 0.25 || spin_fit_->max_relative_uncertainty != 0 ||
    spin_fit_->minimum_amplitude != 0.3 || spin_fuse_omega_ ||
    spin_fit_->holdout_fraction != 0.25 || spin_fit_->single_confirm_uncertainty > 0 ||
    spin_model_config_.omega_q_scale != 1.0 || spin_model_config_.integrated_alpha_q ||
    spin_model_config_.alpha_q != 25.0 || spin_model_config_.mean_q != 0.25;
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

std::array<double, 7> Tracker::spin_fit_info() const
{
  if (!spin_fit_) return {0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0};
  return {spin_fit_->period, spin_fit_->lock_time,
          static_cast<double>(spin_fit_->confirmations), spin_fit_->last_residual,
          spin_fit_->relative_uncertainty, spin_fit_->amplitude, static_cast<double>(spin_fit_->generation)};
}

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
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1, 100, 25}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);
  }

  else if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 1, 100, 1, 0.5, 0.5, 100, 25}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0, 100, 25}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);
  }

  else {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1, 100, 25}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);
  }

  target_.set_nis_soft_gate_config(nis_soft_gate_config_);
  target_.set_spin_model_config(spin_model_config_);
  spin_fit_->reset();
  last_fused_generation_ = 0;
  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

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

  for (size_t i = 0; i < matched_armors.size(); ++i) {
    target_.update(matched_armors[i], i > 0);
  }
  // Fit the filtered chassis phase once per image, avoiding noisy PnP plate switches.
  const double measured_phase = target_.ekf_x()[6];
  const double now_s = std::chrono::duration<double>(t.time_since_epoch()).count();
  const double old_period = target_.spin_period();
  const auto fit = spin_fit_->update(now_s, measured_phase);
  target_.set_harmonic_mismatch(spin_fit_->mismatch);
  target_.set_spin_motion(fit[0], fit[1], fit[2]);
  if (fit[0] > 0 && spin_fit_->generation != last_fused_generation_) {
    if (spin_fuse_omega_) {
      const bool relock =
        old_period <= 0.2 || std::abs(fit[0] - old_period) > 0.25 * old_period;
      target_.fuse_spin_motion(
        Eigen::Vector3d(spin_fit_->omega(now_s), fit[1], fit[2]),
        spin_fit_->motion_covariance3, relock ? lock_fusion_weight_ : spin_fusion_weight_);
    } else {
      target_.fuse_spin_motion(fit[1], fit[2], spin_fit_->motion_covariance, spin_fusion_weight_);
    }
    last_fused_generation_ = spin_fit_->generation;
  }
  return true;
}

}  // namespace auto_aim
