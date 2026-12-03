// Conversions must match sim/frames.py and sim/recording.py, which the
// bit-exact model and every replay use.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "sensor_model.hpp"

using mantis::BackgroundNoise;
using mantis::GyroModel;
using mantis::Rates;

TEST(SensorModel, BodyFluToOpticalMatchesFramesPy) {
  // sim/frames.py: wx = -wy_b, wy = -wz_b, wz = wx_b.
  const Rates o = mantis::body_flu_to_optical(Rates{0.1, 0.2, 0.3});
  EXPECT_DOUBLE_EQ(o.x, -0.2);
  EXPECT_DOUBLE_EQ(o.y, -0.3);
  EXPECT_DOUBLE_EQ(o.z, 0.1);
}

TEST(SensorModel, Q4_12RoundsHalfToEvenLikeNumpyRint) {
  EXPECT_EQ(mantis::to_q4_12(2.5 / 4096.0), 2);
  EXPECT_EQ(mantis::to_q4_12(3.5 / 4096.0), 4);
  EXPECT_EQ(mantis::to_q4_12(-2.5 / 4096.0), -2);
  EXPECT_EQ(mantis::to_q4_12(0.1), 410);  // np.rint(409.6)
  EXPECT_EQ(mantis::to_q4_12(-0.1), -410);
}

TEST(SensorModel, Q4_12Saturates) {
  EXPECT_EQ(mantis::to_q4_12(8.0), 32767);
  EXPECT_EQ(mantis::to_q4_12(100.0), 32767);
  EXPECT_EQ(mantis::to_q4_12(-8.0), -32768);
  EXPECT_EQ(mantis::to_q4_12(-100.0), -32768);
}

TEST(SensorModel, TUsWrapsAfter32Bits) {
  const int64_t start = 2'000'000'000;
  EXPECT_EQ(mantis::to_t_us(start, start, 0u), 0u);
  EXPECT_EQ(mantis::to_t_us(start + 1999, start, 0u), 1u);  // floor, as // in Python
  // s1_pole30_v30_wrap: t_offset_us = 4291967296 wraps 3 s into the run.
  EXPECT_EQ(mantis::to_t_us(start + 3'000'000'000, start, 4291967296u), 0u);
  EXPECT_EQ(mantis::to_t_us(start + 3'000'001'000, start, 4291967296u), 1u);
}

TEST(SensorModel, GyroBiasIsFixedPerSeedAndNoiseHasTheSpecSpread) {
  GyroModel a(1101), b(1101), c(1102);
  EXPECT_EQ(a.bias().x, b.bias().x);
  EXPECT_NE(a.bias().x, c.bias().x);
  // Zero true rate: samples scatter about the bias with sigma 0.005 rad/s.
  const int n = 20000;
  double sum = 0.0, sum2 = 0.0;
  for (int i = 0; i < n; ++i) {
    const double z = a.sample(Rates{0.0, 0.0, 0.0})[2] / 4096.0;  // optical z = body x
    sum += z;
    sum2 += z * z;
  }
  const double mean = sum / n;
  const double sd = std::sqrt(sum2 / n - mean * mean);
  EXPECT_NEAR(mean, a.bias().x, 0.0005);
  EXPECT_NEAR(sd, mantis::kGyroNoiseRadps, 0.0005);
}

TEST(SensorModel, BackgroundEventsStayInTheirWindowAtTheSpecRate) {
  BackgroundNoise noise(7, 1.0);
  int64_t total = 0;
  for (int64_t k = 0; k < 500; ++k) {
    const int64_t lo = k * 2'000'000, hi = lo + 2'000'000;
    const auto ev = noise.window(lo, hi);
    ASSERT_TRUE(std::is_sorted(ev.begin(), ev.end(), [](auto& a, auto& b) { return a.t_ns < b.t_ns; }));
    for (const auto& e : ev) {
      ASSERT_GT(e.t_ns, lo);
      ASSERT_LE(e.t_ns, hi);
      ASSERT_LT(e.x, 128);
      ASSERT_LT(e.y, 128);
      ASSERT_LE(e.pol, 1);
    }
    total += static_cast<int64_t>(ev.size());
  }
  // 1 Hz per pixel over 1 s: 16,384 expected, Poisson sd 128.
  EXPECT_NEAR(static_cast<double>(total), 16384.0, 600.0);
  EXPECT_TRUE(BackgroundNoise(7, 0.0).window(0, 2'000'000).empty());
}
