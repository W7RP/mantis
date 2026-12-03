// The verilated mantis_top, clocked one 100 MHz cycle at a time. Field
// layouts follow rtl/common/mantis_pkg.sv (docs/ARCHITECTURE.md).
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "release_schedule.hpp"

class Vmantis_top;

namespace mantis {

// cfg_t fields, the integer values of model.fixed_model.FixedConfig.
struct RtlConfig {
  uint32_t ego_comp_en = 0;
  uint32_t filter_age_max = 0;
  uint32_t gate_q4_12 = 0;
  uint32_t gate_hold_ticks = 0;
  uint32_t roi_col_min = 0;
  uint32_t roi_col_max = 0;
  uint32_t roi_row_max = 0;
  uint32_t age_max = 0;
  int32_t tau_min = 0;
  int32_t tau_max = 0;
  uint32_t window_ticks = 0;
  uint32_t count_threshold = 0;
  uint32_t lever_min = 0;
};

struct Decision {
  bool alarm = false;
  uint8_t side = 0;
  bool gate = false;
  uint32_t count = 0;
  uint32_t newest_t_us = 0;
};

struct Counters {
  uint32_t accepted = 0;
  uint32_t filtered = 0;
  uint32_t dropped = 0;
  uint32_t alarms = 0;
  uint32_t ticks = 0;
};

struct CommandChange {
  // First cycle in which cmd_valid is high, counted as the testbench does
  // (tb/mantis_top/mantis_top_tb.sv): one after the edge that registered it.
  int64_t cycle;
  uint8_t action;
  uint32_t t_us;
  // Cycles of the newest heartbeat and gyro sample at the change (-1: none yet).
  int64_t heartbeat_cycle;
  int64_t gyro_cycle;
  // Faults set at the change, so a timeout is timed from the source that expired.
  bool cam_timeout;
  bool gyro_timeout;

  // Cycles from the sample the change answers to cmd_valid: the newest
  // heartbeat for an alarm, else the last sample of the source that timed
  // out (the earlier one if both did).
  int64_t latency() const;
};

enum Action : uint8_t { kCruise = 0, kBrake = 1 };

class RtlModel {
 public:
  RtlModel();
  ~RtlModel();
  RtlModel(const RtlModel&) = delete;
  RtlModel& operator=(const RtlModel&) = delete;

  // Holds reset, loads cfg, then runs lead_cycles idle cycles so that the
  // next cycle is cycle 0 (the run start). The maps clear during the lead.
  void reset(const RtlConfig& cfg, int64_t lead_cycles);

  // Runs every cycle from the next one up to and including end_cycle,
  // offering each release in its cycle. Releases must be sorted, with
  // cycles not before the next cycle. Returns the command changes seen.
  std::vector<CommandChange> run_until(int64_t end_cycle, const std::vector<Release>& releases);

  int64_t next_cycle() const { return next_cycle_; }
  uint8_t action() const;
  bool cam_timeout() const;
  bool gyro_timeout() const;
  Counters counters() const;
  const std::optional<Decision>& last_decision() const { return last_decision_; }

 private:
  void tick(const Release* r);

  std::unique_ptr<Vmantis_top> top_;
  int64_t next_cycle_ = 0;
  int64_t last_hb_cycle_ = -1;
  int64_t last_gyro_cycle_ = -1;
  std::optional<Decision> last_decision_;
  std::vector<CommandChange> changes_;
};

}  // namespace mantis
