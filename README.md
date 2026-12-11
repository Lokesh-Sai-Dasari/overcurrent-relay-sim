# Overcurrent Relay Simulator

A protective relay is the device on the power grid that watches the current in a line and opens the breaker when
a fault (a short circuit) happens. This project is a small C++ model of the protection logic inside one, plus the
verification tests a relay has to pass before it can be trusted.

## What it does

- **Measures the current** from raw samples (32 per cycle at 60 Hz) with two standard phasor filters: the
  full-cycle Fourier filter from textbooks, and the cosine filter described by Schweitzer and Hou, *Filtering for
  Protective Relays* (1993).
- **Instantaneous element (ANSI 50):** trips as soon as the measured current stays above its setting for two
  samples.
- **Inverse-time element (ANSI 51):** trips after a delay that shrinks as the current grows, following the IEEE
  C37.112 moderately, very and extremely inverse curves. The delay is integrated sample by sample, so a current
  that changes during a fault is still timed correctly.

## How it is tested

Test currents are built from the circuit equations, the way a relay test set builds them, not from field
recordings: load current, then a fault of a chosen size, with the decaying DC offset that appears when a fault
starts at a given point on the wave (its length set by the line's X/R ratio), plus 3rd and 5th harmonics and
noise.

1. **Timing (51):** 3 curves x 4 time dials x 6 fault sizes (2x to 30x pickup) x 3 X/R ratios x 4 inception
   angles = 864 cases per filter. A case passes when the trip time is within 4% or 1.5 cycles of the IEEE formula,
   a typical published accuracy for this element.
2. **Instantaneous (50):** faults from 70% to 200% of the setting, X/R 5 to 30, and 36 inception angles each.
   Below the setting it must stay quiet; above it, it must trip.

```bash
bash build.sh            # builds with g++ (C++20, no libraries), runs tests, then the full matrix (~20 s)
bash build.sh --smoke    # a few cases
```

## Results

| | Fourier filter | Cosine filter |
|---|---|---|
| 51 timing within spec | 864/864 | 864/864 |
| 50 false trips at 90–95% of setting | **107/288** | **1/288** |
| 50 false trips at 98% of setting (inside the usual ±5% accuracy band) | 124/144 | 66/144 |
| 50 missed trips at 105–200% of setting | 0/720 | 0/720 |
| 50 median trip time | 11.5 ms | 15.6 ms |

The textbook filter is fooled by the DC offset at the start of a fault and reads the current as larger than it
is, so faults just under the setting trip the breaker anyway. The cosine filter almost eliminates that, at the
price of about a quarter cycle (4 ms) of extra delay. Details in [RESULTS.md](RESULTS.md).

Built with AI pair-programming (Claude Code); I reviewed and ran it.
