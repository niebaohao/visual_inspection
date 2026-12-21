#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <list>
#include <memory>
#include <string>

#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
class Tracker
{
public:
  Tracker(
    const std::string & config_path, Solver & solver, bool use_configured_nis_soft_gate = false);

  std::string state() const;

  // {period, first lock time, confirmations, residual, relative uncertainty, amplitude, generation}
  std::array<double, 7> spin_fit_info() const;
  bool spin_optimization_enabled() const { return spin_optimization_enabled_; }

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    bool use_enemy_color = true);

  std::tuple<omniperception::DetectionResult, std::list<Target>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t, bool use_enemy_color = true);

  void set_enemy_color(Color color) { enemy_color_ = color; }
  Color enemy_color() const { return enemy_color_; }

private:
  Solver & solver_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  double max_track_dt_ = 0.1;
  struct SpinFit;
  double spin_fusion_weight_ = 0.95;
  double lock_fusion_weight_ = 0.8;
  bool spin_fuse_omega_ = true;
  SpinModelConfig spin_model_config_{};  // optimized defaults are set in the constructor
  bool spin_optimization_enabled_ = false;
  unsigned last_fused_generation_ = 0;
  std::shared_ptr<SpinFit> spin_fit_;  // History stays in Tracker, never copied into MPC targets.
  std::string state_, pre_state_;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  int omni_target_rank_;
  tools::NisSoftGateConfig nis_soft_gate_config_;

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool is_higher_priority(const Armor & armor, const Target & target) const;

  void sort_armors(std::list<Armor> & armors) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
