// When each input reaches mantis_top: in the 100 MHz cycle of its timestamp,
// one input per cycle, as tb/mantis_top/replay.py's "realtime" mode. Inputs
// that share a slot move to the next free cycle; at equal times events go
// first, then gyro samples, then the heartbeat that closes the batch, which
// sits at the end of its microsecond (decision 32).
#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace mantis {

inline constexpr int64_t kCyclesPerUs = 100;

enum class InputKind : uint8_t { kEvent = 0, kGyro = 1, kHeartbeat = 2 };

struct Input {
  // Microseconds since the run start (not wrapped); sets the release cycle.
  int64_t t_rel_us;
  InputKind kind;
  // Wire values: t_us on the 32-bit clock, pixel and polarity, or Q4.12 rates.
  uint32_t t_us;
  uint8_t x;
  uint8_t y;
  uint8_t pol;
  std::array<int16_t, 3> w;
};

struct Release {
  int64_t cycle;
  Input input;
};

class ReleaseSchedule {
 public:
  // Cycle 0 is the run start; first_free is the first cycle not yet used.
  explicit ReleaseSchedule(int64_t first_free = 0) : next_free_(first_free) {}

  // Orders one batch's inputs and gives each its cycle. Inputs must all be
  // later than (or, after a lost slot, equal to) those of earlier batches.
  std::vector<Release> place(std::vector<Input> inputs);

  int64_t next_free() const { return next_free_; }

 private:
  int64_t next_free_;
};

// The cycle a heartbeat at t_rel_us targets: the last cycle of its microsecond.
int64_t heartbeat_cycle(int64_t t_rel_us);

}  // namespace mantis
