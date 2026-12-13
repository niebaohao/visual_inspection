#include <Eigen/Eigenvalues>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <random>
#include <filesystem>
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/spin_fitter.hpp"

#include "tasks/auto_aim/spin_transition.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tools/math_tools.hpp"

namespace
{
void require(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

auto_aim::Armor observation(const auto_aim::Target & truth, int id = 0)
{
  auto_aim::Armor armor(0, 1.0f, cv::Rect(0, 0, 10, 10),
    {cv::Point2f(0, 0), cv::Point2f(10, 0), cv::Point2f(10, 10), cv::Point2f(0, 10)});
  armor.name = truth.name;
  armor.type = truth.armor_type;
  armor.priority = truth.priority;
  const auto xyza = truth.armor_xyza_list().at(id);
  armor.xyz_in_world = xyza.head<3>();
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.ypr_in_world = Eigen::Vector3d(xyza[3], 0, 0);
  return armor;
}
}  // namespace

int main()
{
  using auto_aim::spin_transition;
  const auto identity = Eigen::Matrix<double, 13, 13>::Identity().eval();
  for (double period : {0.0, 0.5, 1.0, 1.5, 2.5, 3.5, 4.0}) {
    for (double dt : {-0.51, -0.01, 0.0, 1e-8, 0.01, 0.2, 1.0}) {
      const auto F = spin_transition(dt, period);
      require(F.allFinite(), "transition must be finite");
      require((spin_transition(-dt, period) * F - identity).norm() < 1e-11,
              "backward transition must invert forward transition");
      require((spin_transition(0.37, period) * F - spin_transition(dt + 0.37, period)).norm()
                < 1e-11, "transition must be independent of time subdivision");
    }
    auto_aim::Target target(4, 5, 0.2, 0.1);
    target.set_spin_motion(period, 4, 3);
    const auto initial = target.ekf_x();
    target.predict(-0.51);
    for (int i = 0; i < 51; ++i) target.predict(0.01);
    require((target.ekf_x() - initial).norm() < 1e-10,
            "actual Target must return to the same state at the MPC reference time");
  }

  // Independent closed-form reference: omega=mean+B*sin(k*t)+C*cos(k*t).
  const double period = 2.5, k = 2 * CV_PI / period, mean = 4, B = 1.2, C = -0.7;
  auto_aim::Target truth(4, mean + C, 0.2, 0.0);
  truth.set_spin_motion(period, mean, k * B);
  for (int i = 0; i < 100; ++i) truth.predict(0.01);
  const auto x = truth.ekf_x();
  const double theta = mean + B / k * (1 - std::cos(k)) + C / k * std::sin(k);
  require(std::abs(tools::limit_rad(x[6] - theta)) < 1e-11, "phase must match analytic reference");
  require(std::abs(x[7] - (mean + B * std::sin(k) + C * std::cos(k))) < 1e-11,
          "omega must match analytic reference");
  require(std::abs(x[11] - k * (B * std::cos(k) - C * std::sin(k))) < 1e-11,
          "acceleration must match analytic reference");

  const auto first = observation(truth);
  Eigen::VectorXd P0 = Eigen::VectorXd::Ones(13);
  const auto t0 = std::chrono::steady_clock::now();
  auto_aim::Target estimate(first, t0, 0.2, 4, P0);
  estimate.set_spin_motion(period, mean, 0);
  require(estimate.ekf_x().size() == 13 && estimate.ekf().P.rows() == 13,
          "both state and covariance must have dimension 13");
  bool learned_acceleration = false;
  for (int i = 0; i < 120; ++i) {
    truth.predict(1.0 / 30);
    estimate.predict(1.0 / 30);
    estimate.update(observation(truth));
    const auto & P = estimate.ekf().P;
    require(estimate.ekf_x().allFinite() && P.allFinite(), "observation update must be finite");
    require((P - P.transpose()).norm() < 1e-8, "posterior covariance must stay symmetric");
    require(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(P).eigenvalues().minCoeff() > -1e-8,
            "posterior covariance must remain positive semidefinite");
    learned_acceleration |= std::abs(estimate.ekf_x()[11]) > 0.1;
  }
  require(learned_acceleration, "phase observations must update latent acceleration through covariance");
  const double learned = estimate.ekf_x()[11];
  estimate.set_spin_motion(period, 40, 50);
  require(estimate.ekf_x()[11] == learned, "repeated period fits must not overwrite EKF acceleration");
  estimate.set_spin_motion(0, 0, 0);
  const auto fallback = estimate.ekf_x();
  estimate.predict(0.2);
  require(std::abs(tools::limit_rad(estimate.ekf_x()[6] - fallback[6] - 0.2 * fallback[7])) < 1e-11,
          "loss of periodic fit must restore constant-rate prediction");

  // Covariance intersection must match its information-form definition.
  auto_aim::Target fused(first, t0, 0.2, 4, P0);
  fused.set_spin_motion(period, 4, 1);
  const auto prior_covariance = fused.ekf().P;
  Eigen::Matrix<double, 2, 13> Hfit = Eigen::Matrix<double, 2, 13>::Zero();
  Hfit(0,12) = Hfit(1,11) = 1;
  const Eigen::Matrix2d reported = Eigen::Matrix2d::Identity();
  Eigen::Matrix2d effective = reported;
  effective(0,0) += 0.25; effective(1,1) += 9;
  const Eigen::MatrixXd expected = (0.95 * prior_covariance.inverse() +
    0.05 * Hfit.transpose() * effective.inverse() * Hfit).inverse();
  require(fused.fuse_spin_motion(4.3, 2, reported), "valid fresh fit must be fused");
  require((fused.ekf().P - expected).norm() < 1e-8,
          "correlated-fit fusion must match conservative covariance intersection");
  require(fused.ekf_x()[11] > 1 && fused.ekf_x()[11] < 2,
          "fit must blend acceleration without overwriting posterior");
  const auto before_outlier = fused.ekf_x();
  require(!fused.fuse_spin_motion(400, 400, reported), "inconsistent fit must be rejected");
  require((fused.ekf_x()-before_outlier).norm()==0, "rejected fit must leave state untouched");
  require(!fused.fuse_spin_motion(4.3, 2, reported, 1), "fusion weight 1 must disable fusion");

  for (double T : {1.0, 1.3, 1.5, 2.0, 2.5, 3.5}) {
    for (double phase : {0.0, 1.2, 2.4}) {
      auto_aim::SpinFitter fast, legacy;
      legacy.min_cycles = 1.2; legacy.search_interval = 0.25;
      legacy.max_relative_uncertainty = 0; legacy.minimum_amplitude = 0.3;
      legacy.estimate_covariance = false;
      std::mt19937 rng(44);
      std::normal_distribution<double> noise(0,0.02);
      double fast_lock=-1, old_lock=-1;
      for (int i=0; i<300; ++i) {
        const double t = i/30.0, k = 2*CV_PI/T;
        const double theta=4*t + 2/k*(std::sin(k*t+phase)-std::sin(phase)) + noise(rng);
        fast.update(t,tools::limit_rad(theta)); legacy.update(t,tools::limit_rad(theta));
        if (fast.period>0 && fast_lock<0) fast_lock=t;
        if (legacy.period>0 && old_lock<0) old_lock=t;
      }
      std::cout << "FIT T=" << T << " phase=" << phase << " fast=" << fast_lock
                << " legacy=" << old_lock << " estimated=" << fast.period << '\n';
      require(fast.period>0 && std::abs(fast.period/T-1)<0.1,
              "uncertainty-gated fitter must identify held-out periods and phases");
      require(fast_lock>0 && fast_lock<2*T+1,
              "confident periodic motion must lock within a bounded observation interval");
      const auto configured_cycles=fast.min_cycles;
      fast.update(0,0);
      require(fast.period==0 && fast.min_cycles==configured_cycles,
              "clock reset must clear old evidence and preserve configuration");
    }
  }
  for (double omega : {0.0, 1.0, 4.0, 10.0, -4.0}) {
    auto_aim::SpinFitter fit;
    std::mt19937 rng(55); std::normal_distribution<double> noise(0,0.02);
    int active=0;
    for(int i=0;i<300;++i) {
      const double t=i/30.0;
      const double theta=omega*t+0.01*std::sin(4*omega*t)+noise(rng);
      active += fit.update(t,tools::limit_rad(theta))[0]>0;
    }
    require(active==0,"static and constant-rate targets must not acquire a false periodic fit");
  }

  // Outpost uses stacked observations and a different height model.
  auto armor = first;
  armor.name = auto_aim::ArmorName::outpost;
  auto_aim::Target outpost(armor, t0, 0.2765, 3, P0);
  outpost.set_spin_motion(period, 4, 3);
  outpost.predict(0.03);
  outpost.update_outpost({observation(outpost, 0), observation(outpost, 1)});
  require(outpost.spin_period() == 0 && outpost.ekf_x().allFinite(),
          "outpost stacked observation Jacobian must support 13 states without periodic spin");
  const auto config_dir = std::filesystem::path(__FILE__).parent_path().parent_path() / "configs";
  auto_aim::Solver solver((config_dir / "sim.yaml").string());
  auto_aim::Tracker default_tracker((config_dir / "sim.yaml").string(), solver);
  auto_aim::Tracker optimized_tracker((config_dir / "sim_optimized.yaml").string(), solver);
  require(!default_tracker.spin_optimization_enabled(),
          "existing simulator config must retain the validated baseline by default");
  require(optimized_tracker.spin_optimization_enabled(),
          "explicit optimized profile must enable the tested candidate");

  // A1: the fitted instantaneous angular speed must differentiate the fitted curve.
  {
    auto_aim::SpinFitter fitted_curve;
    fitted_curve.period = 2.0;
    fitted_curve.reference = 4.0;
    fitted_curve.coefficients = Eigen::Vector4d(0.3, 2.0, 0.7, -0.4);
    const double k_inst = 2 * CV_PI / fitted_curve.period;
    const double now_inst = 4.7;
    const double tau = now_inst - fitted_curve.reference;
    const auto curve = [&](double s) {
      return fitted_curve.coefficients[1] * s +
             fitted_curve.coefficients[2] * std::sin(k_inst * s) +
             fitted_curve.coefficients[3] * std::cos(k_inst * s);
    };
    const double h = 1e-5;
    const double numeric = (curve(tau + h) - curve(tau - h)) / (2 * h);
    require(std::abs(fitted_curve.omega(now_inst) - numeric) < 1e-6,
            "instantaneous speed must match the derivative of the fitted curve");
    const double expected = fitted_curve.coefficients[1] +
      k_inst * (fitted_curve.coefficients[2] * std::cos(k_inst * tau) -
                fitted_curve.coefficients[3] * std::sin(k_inst * tau));
    require(std::abs(fitted_curve.omega(now_inst) - expected) < 1e-12,
            "instantaneous speed must include the sinusoidal term");
  }

  // A3: clock resets must keep the new fitter options.
  {
    auto_aim::SpinFitter resettable;
    resettable.holdout_fraction = 0.4;
    resettable.single_confirm_uncertainty = 0.12;
    resettable.update(0.0, 0.0);
    resettable.update(0.5, 0.0);
    require(resettable.period == 0 && resettable.holdout_fraction == 0.4 &&
              resettable.single_confirm_uncertainty == 0.12,
            "clock reset must preserve the new spin-model options");
  }

  // A2: default harmonic process noise must stay bit-identical to the baseline,
  // and the integrated variant must stay symmetric positive semidefinite.
  {
    const Eigen::VectorXd zero_P = Eigen::VectorXd::Zero(13);
    auto_aim::Target rate_baseline(first, t0, 0.2, 4, zero_P);
    rate_baseline.set_spin_motion(0, 0, 0);
    rate_baseline.predict(1.0 / 30);
    auto_aim::Target harmonic(first, t0, 0.2, 4, zero_P);
    harmonic.set_spin_motion(period, 4, 1);
    harmonic.predict(1.0 / 30);
    const auto & Q_default = harmonic.ekf().P;
    const double dt = 1.0 / 30, a = std::pow(dt, 4) / 4, c = dt * dt;
    require(std::abs(Q_default(6,6) - a * 200) < 1e-12 &&
              std::abs(Q_default(7,7) - c * 200) < 1e-12 &&
              std::abs(Q_default(11,11) - 25 * dt) < 1e-12 &&
              std::abs(Q_default(12,12) - 0.25 * dt) < 1e-12,
            "default harmonic Q must reproduce the legacy constant-rate noise");
    const auto & Q_rate = rate_baseline.ekf().P;
    require(std::abs(Q_rate(6,6) - a * 200) < 1e-12 && Q_rate(11,11) == 0.0 &&
              Q_rate(12,12) == 0.0,
            "constant-rate prediction must keep the legacy process noise");

    auto_aim::SpinModelConfig integrated_config;
    integrated_config.omega_q_scale = 0.1;
    integrated_config.integrated_alpha_q = true;
    auto_aim::Target integrated(first, t0, 0.2, 4, zero_P);
    integrated.set_spin_model_config(integrated_config);
    integrated.set_spin_motion(period, 4, 1);
    integrated.predict(1.0 / 30);
    const auto & Q_integrated = integrated.ekf().P;
    require(std::abs(Q_integrated(11,11) - 25 * dt) < 0.01 * 25 * dt,
            "integrated alpha noise must keep the alpha variance");
    require(Q_integrated(7,7) < 0.11 * Q_default(7,7),
            "integrated noise must remove most direct angular-speed noise");
    require(Q_integrated(7,11) > 1e-8,
            "integrated noise must couple angular speed and acceleration");
    require((Q_integrated - Q_integrated.transpose()).norm() < 1e-12,
            "integrated process noise must stay symmetric");
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> spin_solver(Q_integrated);
    require(spin_solver.eigenvalues().minCoeff() > -1e-10,
            "integrated process noise must stay positive semidefinite");

    // period == 0 must be bit-identical regardless of the harmonic options.
    auto_aim::Target rate_a(first, t0, 0.2, 4, Eigen::VectorXd::Ones(13));
    auto_aim::Target rate_b(first, t0, 0.2, 4, Eigen::VectorXd::Ones(13));
    rate_b.set_spin_model_config(integrated_config);
    rate_a.set_spin_motion(0, 0, 0);
    rate_b.set_spin_motion(0, 0, 0);
    rate_a.predict(0.02);
    rate_b.predict(0.02);
    require((rate_a.ekf().P - rate_b.ekf().P).norm() == 0.0,
            "constant-rate prediction must ignore the harmonic spin options");
  }

  // A1: the three-state fusion must match conservative covariance intersection.
  {
    auto_aim::Target fused(first, t0, 0.2, 4, Eigen::VectorXd::Ones(13));
    fused.set_spin_motion(period, 4, 1);
    const auto prior = fused.ekf().P;
    Eigen::Matrix<double, 3, 13> H = Eigen::Matrix<double, 3, 13>::Zero();
    H(0, 7) = H(1, 12) = H(2, 11) = 1.0;
    Eigen::Matrix3d reported = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d effective = reported;
    effective(0,0) += 0.25; effective(1,1) += 0.25; effective(2,2) += 9.0;
    const Eigen::MatrixXd expected =
      (0.8 * prior.inverse() + 0.2 * H.transpose() * effective.inverse() * H).inverse();
    require(fused.fuse_spin_motion(Eigen::Vector3d(4.2, 4.1, 1.5), reported, 0.8),
            "valid three-state fit must be fused");
    require((fused.ekf().P - expected).norm() < 1e-8,
            "three-state fusion must match conservative covariance intersection");
    require(fused.ekf_x()[7] != 0.0, "three-state fusion must update instantaneous speed");
  }

  // Fast periodic modulation (< 0.5 s) and translation viewing-angle false-lock guard.
  {
    auto_aim::SpinFitter fast_period;
    std::mt19937 rng(77);
    std::normal_distribution<double> noise(0, 0.015);
    const double T_fast = 0.36, k_fast = 2 * CV_PI / T_fast;
    for (int i = 0; i < 180; ++i) {
      const double t = i / 60.0;
      const double theta = 6.0 * t + (2.2 / k_fast) * (1.0 - std::cos(k_fast * t)) + noise(rng);
      fast_period.update(t, tools::limit_rad(theta));
    }
    require(fast_period.period > 0 && std::abs(fast_period.period / T_fast - 1.0) < 0.1,
            "fitter must identify fast periodic modulation below 0.5 s");

    auto_aim::SpinFitter translation_drift;
    int false_locks = 0;
    for (int i = 0; i < 300; ++i) {
      const double t = i / 30.0;
      const double theta = 0.11 * std::sin(2 * CV_PI * t / 2.6) + noise(rng);
      false_locks += translation_drift.update(t, tools::limit_rad(theta))[0] > 0;
    }
    require(false_locks == 0,
            "non-rotating translation viewing-angle drift must not trigger a periodic lock");
  }

  // Harmonic mismatch annealing must restore angular-speed process noise on multi-sine/jumps.
  {
    auto_aim::SpinModelConfig cfg;
    cfg.omega_q_scale = 0.15;
    cfg.integrated_alpha_q = true;
    auto_aim::Target clean_target(first, t0, 0.2, 4, Eigen::VectorXd::Zero(13));
    auto_aim::Target mismatched_target(first, t0, 0.2, 4, Eigen::VectorXd::Zero(13));
    clean_target.set_spin_model_config(cfg);
    mismatched_target.set_spin_model_config(cfg);
    clean_target.set_spin_motion(period, 4, 1);
    mismatched_target.set_spin_motion(period, 4, 1);
    mismatched_target.set_harmonic_mismatch(1.0);
    clean_target.predict(1.0 / 30);
    mismatched_target.predict(1.0 / 30);
    require(mismatched_target.ekf().P(7, 7) > 4.0 * clean_target.ekf().P(7, 7),
            "harmonic mismatch must anneal omega process noise back toward constant-rate scale");
  }

  std::cout << "PASS: analytic reference, inverse/subdivision, MPC round trip, 13D covariance, "
               "latent-state learning, fallback and outpost observations\n";
}
