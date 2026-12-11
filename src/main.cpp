// Runs the verification matrix and writes out/timing.csv, out/instantaneous.csv and out/summary.json.
//   relay_sim            full matrix
//   relay_sim --smoke    a few cases
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#endif
#include <fstream>
#include <string>
#include <vector>

#include "faults.hpp"
#include "relay.hpp"

using namespace relay;

static void make_out_dir() {
#ifdef _WIN32
  _mkdir("out");
#else
  mkdir("out", 0755);
#endif
}

struct Tally {
  int n = 0, pass = 0;
  double worst_err_cyc = 0;
};

int main(int argc, char** argv) {
  const bool smoke = argc > 1 && std::strcmp(argv[1], "--smoke") == 0;
  make_out_dir();
  const double cyc = 1.0 / 60.0;

  // ---- 1. inverse-time (51) timing against the IEEE C37.112 formula ----
  std::ofstream tcsv("out/timing.csv");
  tcsv << "filter,curve,time_dial,multiple,x_over_r,inception_deg,expected_s,measured_s,error_cycles,pass\n";
  const std::vector<Curve> curves = {kModeratelyInverse, kVeryInverse, kExtremelyInverse};
  const std::vector<double> dials = smoke ? std::vector<double>{1} : std::vector<double>{0.5, 1, 2, 5};
  const std::vector<double> mults = smoke ? std::vector<double>{3} : std::vector<double>{2, 3, 5, 10, 20, 30};
  const std::vector<double> xrs = smoke ? std::vector<double>{15} : std::vector<double>{5, 15, 30};
  const std::vector<double> angles = smoke ? std::vector<double>{0} : std::vector<double>{0, 45, 90, 135};
  Tally timing[2];
  unsigned seed = 1;
  for (int f = 0; f < 2; ++f)
    for (const auto& cv : curves)
      for (double td : dials)
        for (double M : mults)
          for (double xr : xrs)
            for (double ang : angles) {
              Settings s;
              s.curve = cv;
              s.time_dial = td;
              s.pickup_50 = 1e12;  // timing test: instantaneous element off
              s.cosine_filter = f == 1;
              const double expected = operate_time(cv, td, M);
              FaultCase fc;
              fc.fault_rms = M * s.pickup_51;
              fc.x_over_r = xr;
              fc.inception_deg = ang;
              fc.duration_s = expected * 1.2 + 0.5;
              fc.seed = seed++;
              OvercurrentRelay r(s);
              double got = -1;
              for (double x : make_fault(fc)) {
                if (auto t = r.push(x)) {
                  got = t->time_s - fc.pre_fault_s;
                  break;
                }
              }
              const double err = got < 0 ? 1e9 : got - expected;
              const bool ok = got >= 0 && std::abs(err) <= std::max(0.04 * expected, 1.5 * cyc);  // spec
              auto& tl = timing[f];
              ++tl.n;
              tl.pass += ok;
              tl.worst_err_cyc = std::max(tl.worst_err_cyc, std::abs(err) / cyc);
              tcsv << (f ? "cosine" : "fourier") << ',' << cv.name << ',' << td << ',' << M << ',' << xr << ','
                   << ang << ',' << expected << ',' << got << ',' << err / cyc << ',' << ok << '\n';
            }

  // ---- 2. instantaneous (50): stay quiet below the setting, trip fast above it, under worst-case offset ----
  std::ofstream icsv("out/instantaneous.csv");
  icsv << "filter,fraction_of_pickup,x_over_r,inception_deg,tripped,trip_ms\n";
  const std::vector<double> fracs = smoke ? std::vector<double>{0.9, 1.2}
                                          : std::vector<double>{0.70, 0.80, 0.85, 0.90, 0.95, 0.98,
                                                                1.05, 1.10, 1.25, 1.50, 2.00};
  int false_trips[2] = {0, 0}, below[2] = {0, 0}, missed[2] = {0, 0}, above[2] = {0, 0};
  std::vector<double> speed[2];
  for (int f = 0; f < 2; ++f)
    for (double fr : fracs)
      for (double xr : (smoke ? std::vector<double>{30} : std::vector<double>{5, 10, 20, 30}))
        for (int a = 0; a < (smoke ? 4 : 36); ++a) {
          Settings s;
          s.pickup_51 = 1e12;  // 51 off: this test is about the 50 element only
          s.cosine_filter = f == 1;
          FaultCase fc;
          fc.fault_rms = fr * s.pickup_50;
          fc.x_over_r = xr;
          fc.inception_deg = a * (smoke ? 90.0 : 10.0);
          fc.duration_s = 0.5;
          fc.seed = seed++;
          OvercurrentRelay r(s);
          double t_ms = -1;
          for (double x : make_fault(fc))
            if (auto t = r.push(x)) {
              t_ms = (t->time_s - fc.pre_fault_s) * 1000;
              break;
            }
          const bool tripped = t_ms >= 0;
          if (fr < 1) {
            ++below[f];
            false_trips[f] += tripped;
          } else {
            ++above[f];
            missed[f] += !tripped;
            if (tripped) speed[f].push_back(t_ms);
          }
          icsv << (f ? "cosine" : "fourier") << ',' << fr << ',' << xr << ',' << fc.inception_deg << ','
               << tripped << ',' << t_ms << '\n';
        }

  auto median = [](std::vector<double> v) {
    if (v.empty()) return -1.0;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  };
  std::ofstream js("out/summary.json");
  js << "{\n";
  for (int f = 0; f < 2; ++f) {
    const char* name = f ? "cosine" : "fourier";
    std::printf("%-8s 51 timing: %d/%d within spec (4%% or 1.5 cycles), worst error %.2f cycles\n", name,
                timing[f].pass, timing[f].n, timing[f].worst_err_cyc);
    std::printf("%-8s 50 below setting: %d false trips of %d; above setting: %d missed of %d, median %.1f ms\n",
                name, false_trips[f], below[f], missed[f], above[f], median(speed[f]));
    js << "  \"" << name << "\": {\"timing_pass\": " << timing[f].pass << ", \"timing_cases\": " << timing[f].n
       << ", \"timing_worst_cycles\": " << timing[f].worst_err_cyc << ", \"i50_false_trips\": " << false_trips[f]
       << ", \"i50_below_cases\": " << below[f] << ", \"i50_missed\": " << missed[f]
       << ", \"i50_above_cases\": " << above[f] << ", \"i50_median_ms\": " << median(speed[f]) << "}"
       << (f ? "\n" : ",\n");
  }
  js << "}\n";
  return 0;
}
