// Release cycles must follow tb/mantis_top/replay.py's "realtime" mode, which
// the R3 and R5 tests use, so the closed loop runs the timing that was tested.
#include <gtest/gtest.h>

#include "release_schedule.hpp"

using mantis::Input;
using mantis::InputKind;
using mantis::ReleaseSchedule;

namespace {

Input make(int64_t t_rel_us, InputKind kind) { return Input{t_rel_us, kind, 0, 0, 0, 0, {0, 0, 0}}; }

}  // namespace

TEST(ReleaseSchedule, EachInputInTheCycleOfItsTimestamp) {
  ReleaseSchedule s;
  const auto r = s.place({make(5, InputKind::kEvent), make(1000, InputKind::kGyro), make(1999, InputKind::kEvent)});
  ASSERT_EQ(r.size(), 3u);
  EXPECT_EQ(r[0].cycle, 500);
  EXPECT_EQ(r[1].cycle, 100'000);
  EXPECT_EQ(r[2].cycle, 199'900);
}

TEST(ReleaseSchedule, HeartbeatClosesItsMicrosecondAfterEverythingStampedWithIt) {
  // Decision 32: a sample stamped with the heartbeat's time belongs to its tick.
  ReleaseSchedule s;
  const auto r = s.place({make(2000, InputKind::kHeartbeat), make(2000, InputKind::kGyro),
                          make(2000, InputKind::kEvent), make(2000, InputKind::kEvent)});
  ASSERT_EQ(r.size(), 4u);
  EXPECT_EQ(r[0].input.kind, InputKind::kEvent);
  EXPECT_EQ(r[1].input.kind, InputKind::kEvent);
  EXPECT_EQ(r[2].input.kind, InputKind::kGyro);
  EXPECT_EQ(r[3].input.kind, InputKind::kHeartbeat);
  EXPECT_EQ(r[0].cycle, 200'000);
  EXPECT_EQ(r[2].cycle, 200'002);
  EXPECT_EQ(r[3].cycle, 200'099);
}

TEST(ReleaseSchedule, CollisionsMoveToTheNextFreeCycleAndKeepArrivalOrder) {
  ReleaseSchedule s;
  std::vector<Input> in;
  for (uint8_t i = 0; i < 150; ++i) {
    Input e = make(7, InputKind::kEvent);
    e.x = i;
    in.push_back(e);
  }
  in.push_back(make(7, InputKind::kHeartbeat));
  const auto r = s.place(in);
  for (size_t i = 0; i < 150; ++i) {
    EXPECT_EQ(r[i].cycle, 700 + static_cast<int64_t>(i));
    EXPECT_EQ(r[i].input.x, i);
  }
  // 150 events overflow the microsecond, so the heartbeat waits behind them.
  EXPECT_EQ(r[150].cycle, 850);
  EXPECT_EQ(s.next_free(), 851);
}

TEST(ReleaseSchedule, LateInputsGoAtTheFirstFreeCycleOfTheNextBatch) {
  // An event stamped in the previous batch's last microsecond arrives with the
  // next batch; it cannot go back in time, so it leads the next batch.
  ReleaseSchedule s;
  s.place({make(2000, InputKind::kHeartbeat)});
  const auto r = s.place({make(2000, InputKind::kEvent), make(2500, InputKind::kEvent)});
  EXPECT_EQ(r[0].cycle, 200'100);
  EXPECT_EQ(r[1].cycle, 250'000);
}
