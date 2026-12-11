#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include "tools/math_tools.hpp"

namespace auto_aim
{
// A small observation-only fit, independent of MPC Target copies. No extra EKF.
struct SpinFitter
{
  bool estimate_covariance = true;
  double min_cycles = 0.8;
  double search_interval = 0.2;
  double max_relative_uncertainty = 0.25;
  double minimum_amplitude = 0.5;
  double relative_uncertainty = 1.0;
  double amplitude = 0.0;
  unsigned generation = 0;
  Eigen::Matrix2d motion_covariance = Eigen::Matrix2d::Identity();
  void reset()
  {
    const auto options = std::array<double, 4>{min_cycles, search_interval,
      max_relative_uncertainty, minimum_amplitude};
    const bool covariance_enabled = estimate_covariance;
    const unsigned previous_generation = generation;
    *this = SpinFitter{};
    generation = previous_generation;
    estimate_covariance = covariance_enabled;
    min_cycles = options[0]; search_interval = options[1];
    max_relative_uncertainty = options[2]; minimum_amplitude = options[3];
  }
  struct Sample { double time, angle; };
  std::array<Sample, 96> samples{};
  int count = 0, bad = 0, confirmations = 0;
  double last_seen = -1, last_fit = -1, phase = 0, pending = 0;
  double first_seen = -1, lock_time = -1, last_residual = 0;
  double period = 0, reference = 0, origin = 0;
  Eigen::Vector4d coefficients = Eigen::Vector4d::Zero();

  std::array<double, 3> estimate(double now) const
  {
    if (period == 0) return {0, 0, 0};
    const double k = 6.2831853071795864769 / period, t = now - reference;
    return {period, coefficients[1],
            -k * k * (coefficients[2] * std::sin(k * t) + coefficients[3] * std::cos(k * t))};
  }

  std::array<double, 3> update(double now, double measured_phase)
  {
    if (last_seen >= 0 && (now < last_seen || now - last_seen > 0.3)) reset();
    if (now == last_seen) return estimate(now);
    if (last_seen < 0) first_seen = now;
    phase = last_seen < 0 ? measured_phase : phase + tools::limit_rad(measured_phase - phase);
    last_seen = now;
    if (period > 0) {
      const double t = now - reference, k = 6.2831853071795864769 / period;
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
    if (count < 16 || (last_fit >= 0 && now - last_fit < search_interval)) return estimate(now);
    last_fit = now;

    double best_period = 0, best_score = 0.5, best_residual = 0, best_uncertainty = 1, best_amplitude = 0;
    Eigen::Matrix2d best_covariance = Eigen::Matrix2d::Identity();
    Eigen::Vector4d best_coefficients = Eigen::Vector4d::Zero();
    auto candidate = [&](double trial_period) {
      if (trial_period < 0.5 || trial_period > 4.0) return;
      int first = 0;
      while (first < count - 1 && now - samples[first].time > 1.6 * trial_period) ++first;
      const int n = count - first, train = n * 3 / 4;
      if (n < 16 || now - samples[first].time < min_cycles * trial_period) return;
      const double k = 6.2831853071795864769 / trial_period;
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
      const double residual = std::sqrt(harmonic_error / std::max(1, n - train));
      fit = normal.ldlt().solve(rhs);
      const double amplitude = k * std::hypot(fit[2], fit[3]);
      if (!fit.allFinite() || amplitude < minimum_amplitude || amplitude > 30 || std::abs(fit[1]) > 50) return;
      double uncertainty = 1.0;
      Eigen::Matrix2d motion_covariance = Eigen::Matrix2d::Zero();
      if (estimate_covariance || max_relative_uncertainty > 0) {
        // Frequency is identifiable only if the full phase curve constrains k.
        // This guards short-window fits without requiring a full 1.2 cycles.
        Eigen::Matrix<double, 5, 5> information = Eigen::Matrix<double, 5, 5>::Zero();
        double squared_error = 0.0;
        for (int j = first; j < count; ++j) {
          const double t = samples[j].time - now;
          const double sn = std::sin(k * t), cs = std::cos(k * t);
          Eigen::Matrix<double, 5, 1> row;
          row << 1, t, sn, cs, fit[2] * t * cs - fit[3] * t * sn;
          information.noalias() += row * row.transpose();
          const double residual = fit[0] + fit[1]*t + fit[2]*sn + fit[3]*cs - (samples[j].angle-phase);
          squared_error += residual * residual;
        }
        const double variance = std::max(0.04 * 0.04, squared_error / std::max(1, n - 5));
        const auto info_factor = information.ldlt();

        if (info_factor.info() == Eigen::Success && info_factor.isPositive()) {
          const Eigen::Matrix<double, 5, 5> covariance = info_factor.solve(
            Eigen::Matrix<double, 5, 5>::Identity()) * variance;
          uncertainty = std::sqrt(std::max(0.0, covariance(4,4))) / k;
        }
        if (max_relative_uncertainty > 0 && uncertainty > max_relative_uncertainty) return;
        Eigen::Matrix<double, 2, 4> motion_map = Eigen::Matrix<double, 2, 4>::Zero();
        motion_map(0,1) = 1;
        motion_map(1,3) = -k*k;
        const Eigen::Matrix4d coefficient_covariance = normal.ldlt().solve(Eigen::Matrix4d::Identity()) * variance;
        motion_covariance = motion_map * coefficient_covariance * motion_map.transpose();
        if (!motion_covariance.allFinite()) return;
      }
      best_covariance = motion_covariance;
      best_uncertainty = uncertainty;
      best_amplitude = amplitude;
      best_period = trial_period;
      best_score = score;
      best_residual = residual;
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
    last_residual = best_residual;
    if (confirmations >= 2) {
      period = best_period;
      coefficients = best_coefficients;
      reference = now;
      origin = phase;
      if (lock_time < 0) lock_time = first_seen >= 0 ? now - first_seen : -1;
      relative_uncertainty = best_uncertainty;
      amplitude = best_amplitude;
      motion_covariance = best_covariance;
      ++generation;
    }
    return estimate(now);
  }
};

}  // namespace auto_aim
