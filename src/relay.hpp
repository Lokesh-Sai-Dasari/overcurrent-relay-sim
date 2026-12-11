// Overcurrent protection on sampled current: phasor filters, an instantaneous element (ANSI 50) and an
// inverse-time element (ANSI 51) with IEEE C37.112-2018 curves. Header-only, standard library only.
#pragma once
#include <cmath>
#include <deque>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace relay {

constexpr double kPi = std::numbers::pi;

// ---------------- phasor filters (one cycle of N samples) ----------------
// Both return the fundamental-frequency magnitude in RMS amperes, updated every sample.
class FourierFilter {  // full-cycle DFT: sine and cosine correlators
 public:
  explicit FourierFilter(int n) : n_(n), buf_(n, 0.0) {}
  double push(double x) {
    buf_[k_ % n_] = x;
    ++k_;
    double re = 0, im = 0;
    for (int i = 0; i < n_; ++i) {
      const double s = buf_[(k_ + i) % n_];  // oldest first
      re += s * std::cos(2 * kPi * i / n_);
      im += s * std::sin(2 * kPi * i / n_);
    }
    return std::sqrt(re * re + im * im) * 2.0 / n_ / std::sqrt(2.0);
  }

 private:
  int n_;
  std::vector<double> buf_;
  long k_ = 0;
};

// Cosine filter: only the cosine correlator; the quadrature part is the same output a quarter cycle earlier.
// It rejects a decaying DC offset far better than the full DFT, at the cost of a quarter cycle of delay.
class CosineFilter {
 public:
  explicit CosineFilter(int n) : n_(n), buf_(n, 0.0) {}
  double push(double x) {
    buf_[k_ % n_] = x;
    ++k_;
    double c = 0;
    for (int i = 0; i < n_; ++i) c += buf_[(k_ + i) % n_] * std::cos(2 * kPi * i / n_);
    c *= 2.0 / n_;
    hist_.push_back(c);
    if (static_cast<int>(hist_.size()) > n_ / 4 + 1) hist_.pop_front();
    const double q = hist_.front();  // value n/4 samples ago
    return std::sqrt(c * c + q * q) / std::sqrt(2.0);
  }

 private:
  int n_;
  std::vector<double> buf_;
  std::deque<double> hist_;
  long k_ = 0;
};

// ---------------- IEEE C37.112 inverse-time curves ----------------
struct Curve {
  std::string name;
  double A, B, p;
};
inline const Curve kModeratelyInverse{"U1 moderately inverse", 0.0515, 0.1140, 0.02};
inline const Curve kVeryInverse{"U2 very inverse", 19.61, 0.491, 2.0};
inline const Curve kExtremelyInverse{"U3 extremely inverse", 28.2, 0.1217, 2.0};

// Operate time in seconds for a constant current at multiple M of pickup (M > 1).
inline double operate_time(const Curve& c, double time_dial, double M) {
  if (M <= 1.0) throw std::domain_error("operate_time needs M > 1");
  return time_dial * (c.A / (std::pow(M, c.p) - 1.0) + c.B);
}

struct Settings {
  double pickup_51 = 600;  // A rms
  double time_dial = 1.0;
  Curve curve = kVeryInverse;
  double pickup_50 = 4000;  // A rms, instantaneous
  int samples_per_cycle = 32;
  double f0 = 60.0;
  bool cosine_filter = true;
};

struct Trip {
  std::string element;  // "50" or "51"
  double time_s;        // from the start of the record
};

// Processes one phase current sample by sample, like the protection task in a relay.
class OvercurrentRelay {
 public:
  explicit OvercurrentRelay(Settings s)
      : s_(std::move(s)), fourier_(s_.samples_per_cycle), cosine_(s_.samples_per_cycle),
        dt_(1.0 / (s_.f0 * s_.samples_per_cycle)) {}

  // Returns the first trip, if any, once it happens. The 51 element integrates 1/t(M) over time, so a
  // current that changes during the fault is timed correctly; it resets at once when the current drops.
  std::optional<Trip> push(double amps) {
    ++k_;
    const double mag = s_.cosine_filter ? cosine_.push(amps) : fourier_.push(amps);
    last_mag_ = mag;
    if (trip_) return trip_;
    if (k_ < s_.samples_per_cycle) return std::nullopt;  // filter not yet full
    if (mag >= s_.pickup_50) {
      if (++over50_ >= 2) trip_ = Trip{"50", k_ * dt_};  // two consecutive samples, for security
    } else {
      over50_ = 0;
    }
    const double M = mag / s_.pickup_51;
    if (M > 1.0) {
      progress_ += dt_ / operate_time(s_.curve, s_.time_dial, M);
      if (progress_ >= 1.0 && !trip_) trip_ = Trip{"51", k_ * dt_};
    } else {
      progress_ = 0.0;
    }
    return trip_;
  }
  double dt() const { return dt_; }
  double magnitude() const { return last_mag_; }

 private:
  Settings s_;
  FourierFilter fourier_;
  CosineFilter cosine_;
  double dt_;
  long k_ = 0;
  int over50_ = 0;
  double progress_ = 0.0;
  double last_mag_ = 0.0;
  std::optional<Trip> trip_;
};

}  // namespace relay
