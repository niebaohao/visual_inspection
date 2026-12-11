#pragma once

#include <Eigen/Dense>
#include <cmath>

namespace auto_aim
{
// State order: xc,vx,yc,vy,zc,vz,theta,omega,r,dr,dh,alpha,mean_omega.
// theta'=omega, omega'=alpha, alpha'=-k^2(omega-mean_omega), mean_omega'=0.
// A zero period keeps the original constant-rate fallback; the extra states are
// unobservable and do not affect phase until a periodic model is identified.
inline Eigen::Matrix<double, 13, 13> spin_transition(double dt, double period)
{
  auto F = Eigen::Matrix<double, 13, 13>::Identity().eval();
  F(0, 1) = F(2, 3) = F(4, 5) = dt;
  F(6, 7) = dt;
  if (!std::isfinite(period) || period <= 0.2) return F;

  const double k = 6.2831853071795864769 / period;
  const double phi = k * dt;
  const double phi2 = phi * phi;
  const double c = std::cos(phi);
  double s1, c2, mean_phase;
  if (std::abs(phi) < 1e-4) {
    s1 = dt * (1.0 - phi2 / 6.0 + phi2 * phi2 / 120.0);
    c2 = 0.5 * dt * dt * (1.0 - phi2 / 12.0 + phi2 * phi2 / 360.0);
    mean_phase = dt * phi2 * (1.0 / 6.0 - phi2 / 120.0);
  } else {
    s1 = std::sin(phi) / k;
    const double half_sine = std::sin(0.5 * phi);
    c2 = 2.0 * half_sine * half_sine / (k * k);
    mean_phase = dt - s1;
  }
  const double ks = k * k * s1;
  F(6, 7) = s1;
  F(6, 11) = c2;
  F(6, 12) = mean_phase;
  F(7, 7) = c;
  F(7, 11) = s1;
  F(7, 12) = 1.0 - c;
  F(11, 7) = -ks;
  F(11, 11) = c;
  F(11, 12) = ks;
  return F;
}
}  // namespace auto_aim
