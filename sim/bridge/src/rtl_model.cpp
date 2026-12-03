#include "rtl_model.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

#include "Vmantis_top.h"
#include "verilated.h"

namespace mantis {

namespace {

constexpr int kResetCycles = 4;

template <typename Wide>
void put_bits(Wide& w, int lsb, int width, uint64_t value) {
  for (int i = 0; i < width; ++i) {
    const int bit = lsb + i;
    const uint32_t mask = 1u << (bit % 32);
    if ((value >> i) & 1u) {
      w[static_cast<size_t>(bit / 32)] |= mask;
    } else {
      w[static_cast<size_t>(bit / 32)] &= ~mask;
    }
  }
}

template <typename Wide>
uint64_t get_bits(const Wide& w, int lsb, int width) {
  uint64_t value = 0;
  for (int i = 0; i < width; ++i) {
    const int bit = lsb + i;
    value |= static_cast<uint64_t>((w[static_cast<size_t>(bit / 32)] >> (bit % 32)) & 1u) << i;
  }
  return value;
}

uint64_t mask_to(int64_t value, int width) {
  return static_cast<uint64_t>(value) & ((uint64_t{1} << width) - 1);
}

// cfg_t, least significant field first (the reverse of its declaration).
void pack_cfg(Vmantis_top& top, const RtlConfig& c) {
  const std::array<std::pair<uint64_t, int>, 13> fields{{
      {c.lever_min, 7},
      {c.count_threshold, 21},
      {c.window_ticks, 6},
      {mask_to(c.tau_max, 22), 22},
      {mask_to(c.tau_min, 22), 22},
      {c.age_max, 16},
      {c.roi_row_max, 8},
      {c.roi_col_max, 7},
      {c.roi_col_min, 7},
      {c.gate_hold_ticks, 8},
      {c.gate_q4_12, 16},
      {c.filter_age_max, 16},
      {c.ego_comp_en, 1},
  }};
  int lsb = 0;
  for (const auto& [value, width] : fields) {
    if (value >> width) throw std::invalid_argument("cfg field does not fit its width");
    put_bits(top.cfg, lsb, width, value);
    lsb += width;
  }
}

uint64_t event_word(const Input& in) {
  return (uint64_t{in.t_us} << 16) | (uint64_t{in.y} << 9) | (uint64_t{in.x} << 2) | (uint64_t{in.pol} << 1);
}

void put_gyro(Vmantis_top& top, const Input& in) {
  put_bits(top.gyro_data, 0, 16, static_cast<uint16_t>(in.w[2]));
  put_bits(top.gyro_data, 16, 16, static_cast<uint16_t>(in.w[1]));
  put_bits(top.gyro_data, 32, 16, static_cast<uint16_t>(in.w[0]));
  put_bits(top.gyro_data, 48, 32, in.t_us);
}

}  // namespace

int64_t CommandChange::latency() const {
  int64_t from = heartbeat_cycle;
  if (gyro_timeout && cam_timeout) {
    from = std::min(heartbeat_cycle, gyro_cycle);
  } else if (gyro_timeout) {
    from = gyro_cycle;
  }
  return cycle - from;
}

RtlModel::RtlModel() : top_(std::make_unique<Vmantis_top>()) {}

RtlModel::~RtlModel() { top_->final(); }

void RtlModel::reset(const RtlConfig& cfg, int64_t lead_cycles) {
  pack_cfg(*top_, cfg);
  top_->ev_valid = 0;
  top_->gyro_valid = 0;
  top_->hb_valid = 0;
  top_->rst = 1;
  for (int i = 0; i < kResetCycles; ++i) {
    top_->clk = 1;
    top_->eval();
    top_->clk = 0;
    top_->eval();
  }
  top_->rst = 0;
  next_cycle_ = -lead_cycles;
  last_hb_cycle_ = -1;
  last_gyro_cycle_ = -1;
  last_decision_.reset();
  run_until(-1, {});
}

void RtlModel::tick(const Release* r) {
  top_->ev_valid = 0;
  top_->gyro_valid = 0;
  top_->hb_valid = 0;
  if (r != nullptr) {
    switch (r->input.kind) {
      case InputKind::kEvent:
        top_->ev_valid = 1;
        top_->ev_data = event_word(r->input);
        break;
      case InputKind::kGyro:
        top_->gyro_valid = 1;
        put_gyro(*top_, r->input);
        last_gyro_cycle_ = next_cycle_;
        break;
      case InputKind::kHeartbeat:
        top_->hb_valid = 1;
        last_hb_cycle_ = next_cycle_;
        break;
    }
  }
  top_->clk = 1;
  top_->eval();
  if (top_->dec_valid) {
    Decision d;
    d.alarm = get_bits(top_->dec_data, 98, 1) != 0;
    d.side = static_cast<uint8_t>(get_bits(top_->dec_data, 96, 2));
    d.gate = get_bits(top_->dec_data, 95, 1) != 0;
    d.count = static_cast<uint32_t>(get_bits(top_->dec_data, 74, 21));
    d.newest_t_us = static_cast<uint32_t>(get_bits(top_->dec_data, 0, 32));
    last_decision_ = d;
  }
  if (top_->cmd_valid) {
    changes_.push_back(CommandChange{next_cycle_ + 1, static_cast<uint8_t>((top_->cmd_data >> 32) & 0x7u),
                                     static_cast<uint32_t>(top_->cmd_data & 0xFFFF'FFFFu), last_hb_cycle_,
                                     last_gyro_cycle_, (top_->fault & 0x2u) != 0, (top_->fault & 0x1u) != 0});
  }
  top_->clk = 0;
  top_->eval();
  ++next_cycle_;
}

std::vector<CommandChange> RtlModel::run_until(int64_t end_cycle, const std::vector<Release>& releases) {
  changes_.clear();
  size_t i = 0;
  if (!releases.empty() && releases.front().cycle < next_cycle_) {
    throw std::logic_error("release scheduled before the next cycle");
  }
  while (next_cycle_ <= end_cycle || i < releases.size()) {
    const Release* r = (i < releases.size() && releases[i].cycle == next_cycle_) ? &releases[i] : nullptr;
    tick(r);
    if (r != nullptr) ++i;
    if (Verilated::gotFinish()) throw std::runtime_error("mantis_top stopped: an assertion failed");
  }
  return changes_;
}

uint8_t RtlModel::action() const { return static_cast<uint8_t>((top_->cmd_data >> 32) & 0x7u); }

bool RtlModel::cam_timeout() const { return (top_->fault & 0x2u) != 0; }

bool RtlModel::gyro_timeout() const { return (top_->fault & 0x1u) != 0; }

Counters RtlModel::counters() const {
  Counters c;
  c.ticks = static_cast<uint32_t>(get_bits(top_->counters, 0, 32));
  c.alarms = static_cast<uint32_t>(get_bits(top_->counters, 32, 16));
  c.dropped = static_cast<uint32_t>(get_bits(top_->counters, 48, 32));
  c.filtered = static_cast<uint32_t>(get_bits(top_->counters, 80, 32));
  c.accepted = static_cast<uint32_t>(get_bits(top_->counters, 112, 32));
  return c;
}

}  // namespace mantis
