// Test fault currents from the circuit equations, the way a relay test set builds them: load current, then at
// the fault instant a source with impedance angle atan(X/R) drives the fault current. Switching on a circuit with
// inductance adds a decaying DC offset whose size depends on the point on the wave where the fault starts.
#pragma once
#include <cmath>
#include <random>
#include <vector>

#include "relay.hpp"

namespace relay {

struct FaultCase {
  double load_rms = 300;      // A before the fault
  double fault_rms = 3000;    // A, steady-state symmetrical fault current
  double x_over_r = 15;       // source X/R; sets the DC time constant
  double inception_deg = 0;   // point on the voltage wave where the fault starts
  double pre_fault_s = 0.1;
  double duration_s = 3.0;
  double h3 = 0.03, h5 = 0.02;  // harmonic content, fraction of fundamental
  double noise = 0.005;         // gaussian noise, fraction of fault peak
  unsigned seed = 1;
};

inline std::vector<double> make_fault(const FaultCase& c, int spc = 32, double f0 = 60.0) {
  const double w = 2 * kPi * f0, dt = 1.0 / (f0 * spc);
  const double phi = std::atan(c.x_over_r), tau = c.x_over_r / w, th = c.inception_deg * kPi / 180.0;
  std::mt19937 rng(c.seed);
  std::normal_distribution<double> n(0.0, 1.0);
  const int total = static_cast<int>((c.pre_fault_s + c.duration_s) / dt);
  std::vector<double> x(total);
  for (int k = 0; k < total; ++k) {
    const double t = k * dt;
    double i;
    if (t < c.pre_fault_s) {
      i = std::sqrt(2.0) * c.load_rms * std::sin(w * t + th - phi);
    } else {
      const double tf = t - c.pre_fault_s, pk = std::sqrt(2.0) * c.fault_rms;
      i = pk * (std::sin(w * tf + th - phi) - std::sin(th - phi) * std::exp(-tf / tau));
      i += pk * (c.h3 * std::sin(3 * (w * tf + th)) + c.h5 * std::sin(5 * (w * tf + th)));
      i += pk * c.noise * n(rng);
    }
    x[k] = i;
  }
  return x;
}

}  // namespace relay
