// The bridge's model wrapper and release schedule drive mantis_top as the
// closed loop does. Checks start-up, that event silence with live sources is
// not a fault, and that R9 latencies match the testbench's count (999,002
// cycles from the last sample to cmd_valid, tb/control_fsm).
#include <gtest/gtest.h>

#include <vector>

#include "release_schedule.hpp"
#include "rtl_model.hpp"

using mantis::CommandChange;
using mantis::Input;
using mantis::InputKind;
using mantis::ReleaseSchedule;
using mantis::RtlModel;

namespace {

constexpr int64_t kTimeoutCycles = 999'000;
constexpr int64_t kTbLatency = kTimeoutCycles + 2;

mantis::RtlConfig quiet_config() {
  // Decisions 27 and 41 values, with a threshold no stream here can reach.
  mantis::RtlConfig c;
  c.filter_age_max = 156;
  c.gate_q4_12 = 409;
  c.gate_hold_ticks = 25;
  c.roi_col_min = 56;
  c.roi_col_max = 71;
  c.roi_row_max = 68;
  c.age_max = 7812;
  c.tau_min = 6250;
  c.tau_max = 93750;
  c.window_ticks = 10;
  c.count_threshold = (1u << 21) - 1;
  c.lever_min = 7;
  return c;
}

Input at(int64_t t_us, InputKind kind) {
  return Input{t_us, kind, static_cast<uint32_t>(t_us), 3, 4, 1, {0, 0, 0}};
}

// Heartbeats every 2 ms and gyro samples every 1 ms in (from_us, to_us], each
// source only while it runs; events every 50 us only before events_until_us.
std::vector<CommandChange> stream(RtlModel& m, ReleaseSchedule& s, int64_t from_us, int64_t to_us, int64_t hb_until_us,
                                  int64_t gyro_until_us, int64_t events_until_us) {
  std::vector<CommandChange> all;
  for (int64_t t = from_us + 2000; t <= to_us; t += 2000) {
    std::vector<Input> in;
    for (int64_t e = t - 2000 + 50; e <= t && e <= events_until_us; e += 50) in.push_back(at(e, InputKind::kEvent));
    for (int64_t g = t - 1000; g <= t; g += 1000) {
      if (g <= gyro_until_us) in.push_back(at(g, InputKind::kGyro));
    }
    if (t <= hb_until_us) in.push_back(at(t, InputKind::kHeartbeat));
    const auto r = s.place(in);
    const auto ch = m.run_until(mantis::heartbeat_cycle(t), r);
    all.insert(all.end(), ch.begin(), ch.end());
    s = ReleaseSchedule(m.next_cycle());
  }
  return all;
}

}  // namespace

TEST(RtlModel, CruisesOnceBothSourcesArriveAndEventSilenceIsNoFault) {
  RtlModel m;
  m.reset(quiet_config(), 20'000);
  ReleaseSchedule s(m.next_cycle());
  // 10 ms with events, then 40 ms with heartbeats and gyro but no events:
  // longer than the 18 ms Phase 2 bursts and the 10 ms timeout.
  const auto ch = stream(m, s, 0, 50'000, 50'000, 50'000, 10'000);
  ASSERT_EQ(ch.size(), 1u);
  EXPECT_EQ(ch[0].action, mantis::kCruise);
  EXPECT_EQ(m.action(), mantis::kCruise);
  EXPECT_FALSE(m.cam_timeout());
  EXPECT_FALSE(m.gyro_timeout());
}

TEST(RtlModel, HeartbeatStopBrakesAtTheTestbenchLatency) {
  RtlModel m;
  m.reset(quiet_config(), 20'000);
  ReleaseSchedule s(m.next_cycle());
  const auto ch = stream(m, s, 0, 40'000, 20'000, 40'000, 40'000);
  ASSERT_EQ(ch.size(), 2u);
  EXPECT_EQ(ch[1].action, mantis::kBrake);
  EXPECT_TRUE(ch[1].cam_timeout);
  EXPECT_FALSE(ch[1].gyro_timeout);
  EXPECT_EQ(ch[1].latency(), kTbLatency);
  EXPECT_EQ(ch[1].cycle - mantis::heartbeat_cycle(20'000), kTbLatency);
}

TEST(RtlModel, GyroStopBrakesAtTheTestbenchLatency) {
  RtlModel m;
  m.reset(quiet_config(), 20'000);
  ReleaseSchedule s(m.next_cycle());
  const auto ch = stream(m, s, 0, 40'000, 40'000, 20'000, 40'000);
  ASSERT_EQ(ch.size(), 2u);
  EXPECT_TRUE(ch[1].gyro_timeout);
  EXPECT_FALSE(ch[1].cam_timeout);
  EXPECT_EQ(ch[1].latency(), kTbLatency);
}

TEST(RtlModel, BothStoppingIsTimedFromTheEarlierLastSample) {
  // The gyro sample at 20 ms goes out before that microsecond's heartbeat,
  // so the gyro expires first and causes the brake.
  RtlModel m;
  m.reset(quiet_config(), 20'000);
  ReleaseSchedule s(m.next_cycle());
  const auto ch = stream(m, s, 0, 40'000, 20'000, 20'000, 40'000);
  ASSERT_EQ(ch.size(), 2u);
  EXPECT_EQ(ch[1].action, mantis::kBrake);
  EXPECT_EQ(ch[1].latency(), kTbLatency);
  EXPECT_LT(ch[1].gyro_cycle, ch[1].heartbeat_cycle);
}
