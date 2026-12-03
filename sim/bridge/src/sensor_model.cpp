#include "sensor_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mantis {

namespace {

constexpr double kQ4_12Scale = 4096.0;
constexpr uint64_t kGyroStream = 2;
constexpr uint64_t kNoiseStream = 3;
constexpr double kNsPerS = 1e9;

std::mt19937_64 seeded(uint64_t seed, uint64_t stream) {
  std::seed_seq seq{static_cast<uint32_t>(seed), static_cast<uint32_t>(seed >> 32),
                    static_cast<uint32_t>(stream)};
  return std::mt19937_64(seq);
}

}  // namespace

Rates body_flu_to_optical(const Rates& b) { return Rates{-b.y, -b.z, b.x}; }

int16_t to_q4_12(double radps) {
  const double scaled = std::nearbyint(radps * kQ4_12Scale);
  const double lo = std::numeric_limits<int16_t>::min();
  const double hi = std::numeric_limits<int16_t>::max();
  return static_cast<int16_t>(std::clamp(scaled, lo, hi));
}

uint32_t to_t_us(int64_t t_ns, int64_t start_ns, uint32_t t_offset_us) {
  const int64_t rel_us = (t_ns - start_ns) / kNsPerUs;
  return static_cast<uint32_t>(static_cast<uint64_t>(rel_us) + t_offset_us);
}

GyroModel::GyroModel(uint64_t seed)
    : rng_(seeded(seed, kGyroStream)), noise_(0.0, kGyroNoiseRadps), bias_{0.0, 0.0, 0.0} {
  std::normal_distribution<double> bias(0.0, kGyroBiasSigmaRadps);
  bias_ = Rates{bias(rng_), bias(rng_), bias(rng_)};
}

std::array<int16_t, 3> GyroModel::sample(const Rates& ideal) {
  const Rates noisy{ideal.x + bias_.x + noise_(rng_), ideal.y + bias_.y + noise_(rng_),
                    ideal.z + bias_.z + noise_(rng_)};
  const Rates o = body_flu_to_optical(noisy);
  return {to_q4_12(o.x), to_q4_12(o.y), to_q4_12(o.z)};
}

BackgroundNoise::BackgroundNoise(uint64_t seed, double rate_hz_per_px)
    : rng_(seeded(seed, kNoiseStream)), rate_hz_per_px_(rate_hz_per_px) {}

std::vector<Event> BackgroundNoise::window(int64_t lo_ns, int64_t hi_ns) {
  std::vector<Event> out;
  if (hi_ns <= lo_ns || rate_hz_per_px_ <= 0.0) return out;
  const double mean = rate_hz_per_px_ * kSensorPx * kSensorPx * static_cast<double>(hi_ns - lo_ns) / kNsPerS;
  std::poisson_distribution<int64_t> count(mean);
  std::uniform_int_distribution<int64_t> t(lo_ns + 1, hi_ns);
  std::uniform_int_distribution<int> px(0, kSensorPx - 1);
  std::uniform_int_distribution<int> pol(0, 1);
  const int64_t n = count(rng_);
  out.reserve(static_cast<size_t>(n));
  for (int64_t i = 0; i < n; ++i) {
    out.push_back(Event{t(rng_), static_cast<uint8_t>(px(rng_)), static_cast<uint8_t>(px(rng_)),
                        static_cast<uint8_t>(pol(rng_))});
  }
  std::stable_sort(out.begin(), out.end(), [](const Event& a, const Event& b) { return a.t_ns < b.t_ns; });
  return out;
}

}  // namespace mantis
