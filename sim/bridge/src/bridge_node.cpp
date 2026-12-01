// Lockstep bridge (docs/ARCHITECTURE.md, "Closed-loop timing"). The runner
// steps Gazebo by one camera period and calls ~/step with the new sim time.
// The bridge waits until that frame's event batch and the IMU samples up to
// it have arrived, adds the SPEC sensor models, releases every sample to the
// verilated mantis_top in the cycle of its timestamp, pulses the heartbeat,
// and answers with the command. Gazebo stays paused meanwhile, so the RTL's
// timing does not depend on how fast the PC is. It never reads ground truth.
//
// Liveness: the heartbeat is pulsed for every frame the simulator rendered,
// even when its best-effort event message was lost (decision 34). S7 faults
// are injected here, at the sensor boundary: after cam_stop_ns no events or
// heartbeats, after gyro_stop_ns no gyro samples.

#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "event_camera_plugin/msg/event_array.hpp"
#include "mantis_bridge/srv/step.hpp"
#include "rclcpp/rclcpp.hpp"
#include "release_schedule.hpp"
#include "rtl_model.hpp"
#include "sensor_model.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace mantis {

namespace {

constexpr int64_t kNsPerS = 1'000'000'000;
constexpr int64_t kFramePeriodNs = 2'000'000;
// Both maps clear 16,384 cycles after reset; the stream starts after that.
constexpr int64_t kResetLeadCycles = 20'000;
constexpr uint32_t kCountThresholdMax = (1u << 21) - 1;
constexpr double kUsPerS = 1e6;
constexpr int64_t kTickUs = 2000;

int64_t stamp_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * kNsPerS + static_cast<int64_t>(t.nanosec);
}

struct ImuSample {
  int64_t t_ns;
  Rates body_flu;
};

// Baseline detector (docs/VERIFICATION.md): alarm when the filtered event
// rate over window_ticks reaches the threshold, outside the rotation gate.
// It reads only mantis_top's counters, so it shares the RTL front end.
class BaselineDetector {
 public:
  BaselineDetector(int window_ticks, double rate_evps) : window_(static_cast<size_t>(window_ticks)), rate_(rate_evps) {}

  bool update(const Counters& c, bool gate) {
    const uint64_t passed = uint64_t{c.accepted} - uint64_t{c.filtered};
    history_.push_back(passed - last_passed_);
    last_passed_ = passed;
    sum_ += history_.back();
    if (history_.size() > window_) {
      sum_ -= history_.front();
      history_.pop_front();
    }
    const double rate = static_cast<double>(sum_) * kUsPerS / static_cast<double>(window_ * kTickUs);
    return rate >= rate_ && !gate;
  }

 private:
  size_t window_;
  double rate_;
  uint64_t last_passed_ = 0;
  uint64_t sum_ = 0;
  std::deque<uint64_t> history_;
};

}  // namespace

class BridgeNode : public rclcpp::Node {
 public:
  using Step = mantis_bridge::srv::Step;
  using EventArray = event_camera_plugin::msg::EventArray;
  using Imu = sensor_msgs::msg::Imu;

  BridgeNode() : rclcpp::Node("mantis_bridge") {
    seed_ = static_cast<uint64_t>(declare_parameter<int64_t>("seed"));
    noise_rate_ = declare_parameter<double>("noise_rate_hz_per_px");
    t_offset_us_ = static_cast<uint32_t>(declare_parameter<int64_t>("t_offset_us", 0));
    cam_stop_ns_ = declare_parameter<int64_t>("cam_stop_ns", -1);
    gyro_stop_ns_ = declare_parameter<int64_t>("gyro_stop_ns", -1);
    wait_timeout_s_ = declare_parameter<double>("wait_timeout_s", 2.0);
    detector_ = declare_parameter<std::string>("detector", "rtl");
    baseline_window_ = static_cast<int>(declare_parameter<int64_t>("baseline_window_ticks", 10));
    baseline_rate_ = declare_parameter<double>("baseline_rate_evps", 1.0e6);
    if (detector_ != "rtl" && detector_ != "baseline") throw std::invalid_argument("detector must be rtl or baseline");
    cfg_.ego_comp_en = cfg_param("ego_comp_en");
    cfg_.filter_age_max = cfg_param("filter_age_max");
    cfg_.gate_q4_12 = cfg_param("gate_q4_12");
    cfg_.gate_hold_ticks = cfg_param("gate_hold_ticks");
    cfg_.roi_col_min = cfg_param("roi_col_min");
    cfg_.roi_col_max = cfg_param("roi_col_max");
    cfg_.roi_row_max = cfg_param("roi_row_max");
    cfg_.age_max = cfg_param("age_max");
    cfg_.tau_min = static_cast<int32_t>(declare_parameter<int64_t>("cfg.tau_min"));
    cfg_.tau_max = static_cast<int32_t>(declare_parameter<int64_t>("cfg.tau_max"));
    cfg_.window_ticks = cfg_param("window_ticks");
    cfg_.count_threshold = cfg_param("count_threshold");
    // With the baseline flying, mantis_top's own detector must never brake;
    // its start-up brake and source timeouts still apply.
    if (detector_ == "baseline") cfg_.count_threshold = kCountThresholdMax;

    data_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    step_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = data_group_;
    events_sub_ = create_subscription<EventArray>(
        "/mantis/camera/events", rclcpp::SensorDataQoS().keep_last(1000),
        [this](EventArray::ConstSharedPtr m) { on_events(*m); }, opts);
    imu_sub_ = create_subscription<Imu>(
        "/mantis/imu", rclcpp::QoS(4000), [this](Imu::ConstSharedPtr m) { on_imu(*m); }, opts);
    step_srv_ = create_service<Step>(
        "~/step", [this](const Step::Request::SharedPtr req, Step::Response::SharedPtr res) { on_step(*req, *res); },
        rclcpp::ServicesQoS(), step_group_);
    RCLCPP_INFO(get_logger(), "ready: detector %s, seed %lu, noise %.3f Hz/px", detector_.c_str(),
                static_cast<unsigned long>(seed_), noise_rate_);
  }

 private:
  uint32_t cfg_param(const std::string& name) {
    const int64_t v = declare_parameter<int64_t>("cfg." + name);
    if (v < 0) throw std::invalid_argument("cfg." + name + " must not be negative");
    return static_cast<uint32_t>(v);
  }

  void on_events(const EventArray& m) {
    std::vector<Event> ev;
    ev.reserve(m.events.size());
    for (const auto& e : m.events) {
      ev.push_back(Event{e.t_ns, static_cast<uint8_t>(e.x), static_cast<uint8_t>(e.y),
                         static_cast<uint8_t>(e.polarity ? 1 : 0)});
    }
    std::lock_guard<std::mutex> lock(mu_);
    batches_[stamp_ns(m.header.stamp)] = std::move(ev);
    cv_.notify_all();
  }

  void on_imu(const Imu& m) {
    std::lock_guard<std::mutex> lock(mu_);
    const int64_t t = stamp_ns(m.header.stamp);
    imu_.push_back(ImuSample{t, Rates{m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z}});
    imu_latest_ = std::max(imu_latest_, t);
    cv_.notify_all();
  }

  void on_step(const Step::Request& req, Step::Response& res) {
    try {
      if (req.reset) {
        start_run(req.t_ns);
      } else {
        step(req.t_ns, res);
      }
      res.ok = true;
    } catch (const std::exception& e) {
      res.ok = false;
      res.error = e.what();
      RCLCPP_ERROR(get_logger(), "step %ld failed: %s", static_cast<long>(req.t_ns), e.what());
    }
  }

  void start_run(int64_t t_ns) {
    if (t_ns % kFramePeriodNs != 0) throw std::invalid_argument("run start is not a camera frame time");
    start_ns_ = t_ns;
    last_ns_ = t_ns;
    gyro_ = std::make_unique<GyroModel>(seed_);
    noise_ = std::make_unique<BackgroundNoise>(seed_, noise_rate_);
    baseline_ = std::make_unique<BaselineDetector>(baseline_window_, baseline_rate_);
    baseline_latched_ = false;
    schedule_ = ReleaseSchedule(0);
    rtl_.reset(cfg_, kResetLeadCycles);
    std::lock_guard<std::mutex> lock(mu_);
    batches_.erase(batches_.begin(), batches_.upper_bound(t_ns));
    while (!imu_.empty() && imu_.front().t_ns < t_ns) imu_.pop_front();
    running_ = true;
    RCLCPP_INFO(get_logger(), "run start at %ld ns, gyro bias %.4f %.4f %.4f rad/s (body FLU)",
                static_cast<long>(t_ns), gyro_->bias().x, gyro_->bias().y, gyro_->bias().z);
  }

  void step(int64_t t_ns, Step::Response& res) {
    if (!running_) throw std::logic_error("step before the run start");
    if (t_ns != last_ns_ + kFramePeriodNs) throw std::invalid_argument("steps must be one camera period apart");
    const bool cam_alive = cam_stop_ns_ < 0 || t_ns <= cam_stop_ns_;
    const bool gyro_alive = gyro_stop_ns_ < 0 || t_ns <= gyro_stop_ns_;

    std::vector<Event> batch;
    std::vector<ImuSample> imu;
    bool lost = false;
    {
      std::unique_lock<std::mutex> lock(mu_);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_timeout_s_);
      const bool ready = cv_.wait_until(lock, deadline, [&] { return imu_latest_ >= t_ns && batches_.count(t_ns); });
      if (!ready && imu_latest_ < t_ns) {
        RCLCPP_WARN(get_logger(), "IMU up to %ld ns did not arrive; sending what there is", static_cast<long>(t_ns));
      }
      auto it = batches_.find(t_ns);
      if (it == batches_.end()) {
        lost = true;
      } else {
        batch = std::move(it->second);
      }
      batches_.erase(batches_.begin(), batches_.upper_bound(t_ns));
      while (!imu_.empty() && imu_.front().t_ns <= t_ns) {
        imu.push_back(imu_.front());
        imu_.pop_front();
      }
    }

    std::vector<Input> inputs;
    uint32_t plugin_events = 0;
    uint32_t noise_events = 0;
    uint32_t gyro_samples = 0;
    auto add_event = [&](const Event& e) {
      inputs.push_back(Input{(e.t_ns - start_ns_) / kNsPerUs, InputKind::kEvent, to_t_us(e.t_ns, start_ns_, t_offset_us_),
                             e.x, e.y, e.pol, {0, 0, 0}});
    };
    if (cam_alive) {
      for (const Event& e : batch) {
        if (e.t_ns <= start_ns_ || e.t_ns > t_ns) continue;
        add_event(e);
        ++plugin_events;
      }
      for (const Event& e : noise_->window(last_ns_, t_ns)) {
        add_event(e);
        ++noise_events;
      }
      inputs.push_back(Input{(t_ns - start_ns_) / kNsPerUs, InputKind::kHeartbeat, 0, 0, 0, 0, {0, 0, 0}});
    }
    for (const ImuSample& s : imu) {
      // Every sample still draws its noise, so a stopped gyro does not shift later draws.
      const auto w = gyro_->sample(s.body_flu);
      if (!gyro_alive || s.t_ns < start_ns_) continue;
      inputs.push_back(Input{(s.t_ns - start_ns_) / kNsPerUs, InputKind::kGyro, to_t_us(s.t_ns, start_ns_, t_offset_us_),
                             0, 0, 0, w});
      ++gyro_samples;
    }

    const auto releases = schedule_.place(std::move(inputs));
    const int64_t end_cycle = heartbeat_cycle((t_ns - start_ns_) / kNsPerUs);
    const auto changes = rtl_.run_until(end_cycle, releases);
    schedule_ = ReleaseSchedule(rtl_.next_cycle());
    last_ns_ = t_ns;

    const Counters c = rtl_.counters();
    const auto& d = rtl_.last_decision();
    res.rtl_action = rtl_.action();
    res.cam_timeout = rtl_.cam_timeout();
    res.gyro_timeout = rtl_.gyro_timeout();
    res.cmd_latency_cycles = -1;
    for (const CommandChange& ch : changes) {
      res.cmd_changed = true;
      res.cmd_t_us = ch.t_us;
      if (ch.action == kBrake) {
        int64_t from = rtl_.last_heartbeat_cycle();
        if (res.gyro_timeout && !res.cam_timeout) from = rtl_.last_gyro_cycle();
        res.cmd_latency_cycles = ch.cycle - from;
      }
    }
    res.decision_seen = d.has_value();
    if (d) {
      res.alarm = d->alarm;
      res.side = d->side;
      res.gate = d->gate;
      res.count = d->count;
    }
    res.baseline_alarm = baseline_->update(c, d && d->gate);
    uint8_t action = res.rtl_action;
    if (detector_ == "baseline") {
      baseline_latched_ = baseline_latched_ || (res.baseline_alarm && res.rtl_action == kCruise);
      if (baseline_latched_) action = kBrake;
    }
    res.action = action;
    res.accepted = c.accepted;
    res.filtered = c.filtered;
    res.dropped = c.dropped;
    res.alarms = c.alarms;
    res.ticks = c.ticks;
    res.plugin_events = plugin_events;
    res.noise_events = noise_events;
    res.gyro_samples = gyro_samples;
    res.heartbeat = cam_alive;
    res.batch_lost = lost && cam_alive;
    res.cycle = rtl_.next_cycle();
  }

  uint64_t seed_ = 0;
  double noise_rate_ = 0.0;
  uint32_t t_offset_us_ = 0;
  int64_t cam_stop_ns_ = -1;
  int64_t gyro_stop_ns_ = -1;
  double wait_timeout_s_ = 2.0;
  std::string detector_;
  int baseline_window_ = 10;
  double baseline_rate_ = 1.0e6;
  RtlConfig cfg_;

  rclcpp::CallbackGroup::SharedPtr data_group_;
  rclcpp::CallbackGroup::SharedPtr step_group_;
  rclcpp::Subscription<EventArray>::SharedPtr events_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Service<Step>::SharedPtr step_srv_;

  std::mutex mu_;
  std::condition_variable cv_;
  std::map<int64_t, std::vector<Event>> batches_;
  std::deque<ImuSample> imu_;
  int64_t imu_latest_ = -1;

  bool running_ = false;
  int64_t start_ns_ = 0;
  int64_t last_ns_ = 0;
  std::unique_ptr<GyroModel> gyro_;
  std::unique_ptr<BackgroundNoise> noise_;
  std::unique_ptr<BaselineDetector> baseline_;
  bool baseline_latched_ = false;
  ReleaseSchedule schedule_;
  RtlModel rtl_;
};

}  // namespace mantis

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mantis::BridgeNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
