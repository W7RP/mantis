#include "release_schedule.hpp"

#include <algorithm>

namespace mantis {

int64_t heartbeat_cycle(int64_t t_rel_us) { return t_rel_us * kCyclesPerUs + kCyclesPerUs - 1; }

std::vector<Release> ReleaseSchedule::place(std::vector<Input> inputs) {
  std::stable_sort(inputs.begin(), inputs.end(), [](const Input& a, const Input& b) {
    if (a.t_rel_us != b.t_rel_us) return a.t_rel_us < b.t_rel_us;
    return static_cast<uint8_t>(a.kind) < static_cast<uint8_t>(b.kind);
  });
  std::vector<Release> out;
  out.reserve(inputs.size());
  for (const Input& in : inputs) {
    const int64_t target =
        in.kind == InputKind::kHeartbeat ? heartbeat_cycle(in.t_rel_us) : in.t_rel_us * kCyclesPerUs;
    const int64_t cycle = std::max(target, next_free_);
    out.push_back(Release{cycle, in});
    next_free_ = cycle + 1;
  }
  return out;
}

}  // namespace mantis
