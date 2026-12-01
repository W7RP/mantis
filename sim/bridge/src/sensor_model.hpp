// Sensor models and format conversions between Gazebo and mantis_top. They
// mirror sim/recording.py and sim/frames.py (docs/SPEC.md, docs/ARCHITECTURE.md):
// gyro white noise plus a constant per-run bias, uniform background events,
// body FLU to camera optical rates, signed Q4.12, and the 32-bit t_us clock.
// Every draw comes from generators seeded by the run seed.
#pragma once

#include <array>
#include <cstdint>
#include <random>
#include <vector>

namespace mantis {

inline constexpr int kSensorPx = 128;
inline constexpr int64_t kNsPerUs = 1000;
inline constexpr double kGyroNoiseRadps = 0.005;
inline constexpr double kGyroBiasSigmaRadps = 0.005;

struct Event {
  int64_t t_ns;
  uint8_t x;
  uint8_t y;
  uint8_t pol;
};

// Rates in rad/s.
struct Rates {
  double x;
  double y;
  double z;
};

// Optical frame (x right, y down, z forward) from body FLU: wx = -wy_b, wy = -wz_b, wz = wx_b.
Rates body_flu_to_optical(const Rates& body_flu);

// Signed Q4.12 rad/s, rounded to nearest (ties to even, as NumPy's rint) and
// saturated at the int16 range (about +-8 rad/s).
int16_t to_q4_12(double radps);

// Sim time to the 32-bit wrapping microsecond clock, t_offset_us at start_ns.
// t_ns must not be before start_ns.
uint32_t to_t_us(int64_t t_ns, int64_t start_ns, uint32_t t_offset_us);

class GyroModel {
 public:
  explicit GyroModel(uint64_t seed);
  // Ideal body FLU rates to the noisy optical-frame sample mantis_top receives.
  std::array<int16_t, 3> sample(const Rates& ideal_body_flu);
  const Rates& bias() const { return bias_; }

 private:
  std::mt19937_64 rng_;
  std::normal_distribution<double> noise_;
  Rates bias_;
};

class BackgroundNoise {
 public:
  BackgroundNoise(uint64_t seed, double rate_hz_per_px);
  // Events in (lo_ns, hi_ns], sorted by time.
  std::vector<Event> window(int64_t lo_ns, int64_t hi_ns);

 private:
  std::mt19937_64 rng_;
  double rate_hz_per_px_;
};

}  // namespace mantis
