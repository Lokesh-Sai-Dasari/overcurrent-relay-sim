// Plain assert-style tests (no framework). Exit code 0 = all passed.
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "../src/faults.hpp"
#include "../src/relay.hpp"

using namespace relay;
static int failures = 0;
#define CHECK(cond)                                                       \
  do {                                                                    \
    if (!(cond)) {                                                        \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
      ++failures;                                                         \
    }                                                                     \
  } while (0)

static std::vector<double> sine(double rms, int cycles, int spc = 32) {
  std::vector<double> v;
  for (int k = 0; k < cycles * spc; ++k) v.push_back(std::sqrt(2.0) * rms * std::sin(2 * kPi * k / spc + 0.3));
  return v;
}

int main() {
  // Filters measure a clean sine exactly once a cycle of data is in.
  {
    FourierFilter f(32);
    CosineFilter c(32);
    double mf = 0, mc = 0;
    for (double x : sine(1000, 3)) {
      mf = f.push(x);
      mc = c.push(x);
    }
    CHECK(std::abs(mf - 1000) < 1e-6);
    CHECK(std::abs(mc - 1000) < 1e-6);
  }
  // Both filters ignore the 3rd and 5th harmonics.
  {
    FourierFilter f(32);
    double m = 0;
    for (int k = 0; k < 96; ++k) {
      const double t = 2 * kPi * k / 32;
      m = f.push(std::sqrt(2.0) * (1000 * std::sin(t) + 300 * std::sin(3 * t) + 200 * std::sin(5 * t)));
    }
    CHECK(std::abs(m - 1000) < 1e-6);
  }
  // IEEE C37.112 operate times (time dial 1).
  CHECK(std::abs(operate_time(kVeryInverse, 1, 5) - (19.61 / 24 + 0.491)) < 1e-12);
  CHECK(std::abs(operate_time(kExtremelyInverse, 2, 10) - 2 * (28.2 / 99 + 0.1217)) < 1e-12);
  CHECK(std::abs(operate_time(kModeratelyInverse, 1, 2) - (0.0515 / (std::pow(2, 0.02) - 1) + 0.114)) < 1e-12);
  // The 51 element times a steady overcurrent to within a cycle.
  {
    Settings s;
    s.pickup_50 = 1e12;
    OvercurrentRelay r(s);
    double t = -1;
    for (double x : sine(3 * s.pickup_51, 400))
      if (auto tr = r.push(x)) { t = tr->time_s; break; }
    const double want = operate_time(s.curve, s.time_dial, 3) + 1.0 / 60;  // plus one cycle of filter fill
    CHECK(t > 0 && std::abs(t - want) < 1.0 / 60);
  }
  // Load current below pickup never trips anything.
  {
    OvercurrentRelay r(Settings{});
    bool tripped = false;
    for (double x : sine(500, 300)) tripped |= r.push(x).has_value();
    CHECK(!tripped);
  }
  // The 50 element trips within about a cycle and a half on a fault well above its setting.
  {
    Settings s;
    s.pickup_51 = 1e12;
    FaultCase fc;
    fc.fault_rms = 2 * s.pickup_50;
    fc.duration_s = 0.2;
    OvercurrentRelay r(s);
    double ms = -1;
    for (double x : make_fault(fc))
      if (auto t = r.push(x)) { ms = (t->time_s - fc.pre_fault_s) * 1000; break; }
    CHECK(ms > 0 && ms < 25);
  }
  // Worst-case DC offset: the fault waveform starts at zero current and its first peak is much larger.
  {
    FaultCase fc;
    fc.x_over_r = 30;
    fc.inception_deg = std::atan(30.0) * 180 / kPi - 90;  // sin(theta - phi) = -1: largest offset
    fc.noise = 0;
    fc.h3 = fc.h5 = 0;
    auto x = make_fault(fc);
    const int k0 = static_cast<int>(fc.pre_fault_s * 60 * 32);
    double peak = 0;
    for (int k = k0; k < k0 + 32; ++k) peak = std::max(peak, std::abs(x[k]));
    CHECK(std::abs(x[k0]) < 1e-6 * fc.fault_rms + 1);
    CHECK(peak > 1.8 * std::sqrt(2.0) * fc.fault_rms);
  }
  std::printf(failures ? "%d FAILED\n" : "all tests passed\n", failures);
  return failures ? 1 : 0;
}
