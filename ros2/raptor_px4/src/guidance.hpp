#pragma once

// Linux companion protocol and mode interlocks. Kept independent of ROS so
// the same code used in flight can be exercised with a socket pair and a clock.
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/socket.h>

namespace raptor {

using Time = std::uint64_t;
using ReadClock = Time (*)();
constexpr Time ms = 1000000;
constexpr Time max_gap = 250 * ms;
constexpr Time prestream = 1000 * ms;

inline Time now_ns() {
  timespec ts{};
  if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
    throw std::runtime_error("CLOCK_MONOTONIC unavailable");
  }
  return static_cast<Time>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

inline bool recent(Time now, Time stamp, Time limit) {
  return stamp != 0 && stamp <= now && now - stamp <= limit;
}

inline bool connected_socket(int fd) {
  int type{};
  socklen_t len = sizeof(type);
  sockaddr_storage addr{};
  socklen_t size = sizeof(addr);
  return fd >= 3 && getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &len) == 0 &&
         type == SOCK_SEQPACKET &&
         getpeername(fd, reinterpret_cast<sockaddr *>(&addr), &size) == 0 &&
         addr.ss_family == AF_UNIX;
}

inline bool send_status(int fd, const std::string &text) {
  return send(fd, text.data(), text.size(), MSG_DONTWAIT | MSG_NOSIGNAL) ==
         static_cast<ssize_t>(text.size());
}

template <typename Number>
bool number(std::string_view text, Number &value) {
  if (text.empty()) return false;
  const auto end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  return result.ec == std::errc{} && result.ptr == end;
}

struct Guidance {
  Time seq{}, stamp{};
  float course{}, amsl{}, eas{};
};

inline bool parse(std::string_view text, Guidance &out) {
  if (!text.empty() && text.back() == '\n') text.remove_suffix(1);
  std::array<std::string_view, 6> f{};
  for (std::size_t i = 0; i < f.size(); ++i) {
    const auto split = text.find(' ');
    if (split == 0 || (split == text.npos) != (i == f.size() - 1)) return false;
    f[i] = text.substr(0, split);
    if (split != text.npos) text.remove_prefix(split + 1);
  }
  // Reject nonsensical wire values. The controller must apply the measured
  // airframe limits and fence, which are much tighter than these wire bounds.
  return f[0] == "RB1" && number(f[1], out.seq) && out.seq > 0 &&
         number(f[2], out.stamp) && out.stamp > 0 &&
         number(f[3], out.course) && std::isfinite(out.course) &&
         std::abs(out.course) <= 3.141593F &&
         number(f[4], out.amsl) && std::isfinite(out.amsl) &&
         out.amsl >= -1000.F && out.amsl <= 20000.F &&
         number(f[5], out.eas) && std::isfinite(out.eas) &&
         out.eas > 0.F && out.eas <= 200.F;
}

class Stream {
 public:
  const Guidance &latest() const { return last_; }
  bool started() const { return last_.seq != 0; }
  bool expired(Time now) const {
    return started() && (!recent(now, last_.stamp, max_gap) ||
                         !recent(now, last_rx_, max_gap));
  }
  bool primed(Time now) const {
    return started() && !expired(now) && now - first_rx_ >= prestream &&
           last_.stamp - first_stamp_ >= prestream;
  }

  // Check for a gap BEFORE replacing the last sample. Queued packets cannot
  // revive a session after a stalled executor or suspended controller.
  const char *poll(int fd, Time &now, ReadClock clock) {
    if (expired(now)) return "guidance_timeout";
    for (unsigned count = 0; count < 8; ++count) {
      char buffer[256];
      const auto n = recv(fd, buffer, sizeof(buffer), MSG_DONTWAIT | MSG_TRUNC);
      if (n < 0 && errno == EAGAIN) return nullptr;
#if EAGAIN != EWOULDBLOCK
      if (n < 0 && errno == EWOULDBLOCK) return nullptr;
#endif
      if (n <= 0) return "controller_disconnected";
      // The executor can be descheduled before recv. A packet stamped
      // during that pause must be checked at actual receipt. Recheck
      // the previous deadline first so queued data cannot hide a stall.
      if (clock) {
        const auto received = clock();
        if (received < now) return "timestamp_error";
        now = received;
        if (expired(now)) return "guidance_timeout";
      }
      Guidance next;
      if (n > static_cast<ssize_t>(sizeof(buffer)) ||
          !parse({buffer, static_cast<std::size_t>(n)}, next)) return "bad_packet";
      if (next.seq != last_.seq + 1) return "sequence_error";
      if (!recent(now, next.stamp, max_gap) || next.stamp <= last_.stamp ||
          (started() && next.stamp - last_.stamp > max_gap)) return "timestamp_error";
      if (!started()) {
        first_rx_ = now;
        first_stamp_ = next.stamp;
      }
      last_rx_ = now;
      last_ = next;
    }
    return "packet_flood";
  }

 private:
  Guidance last_{};
  Time first_rx_{}, first_stamp_{}, last_rx_{};
};

// VehicleStatus arrives roughly every 500 ms, land detection every second,
// and manual control at up to 25 Hz over the v1.17 DDS bridge.
struct Interlocks {
  Time status_rx{}, status_stamp{}, radio_rx{}, airborne_rx{}, landed_rx{};
  Time fence_rx{}, flags_stamp{};
  bool prior_mode{}, survey_mode{}, armed_airborne{}, dds_ready{}, one_flags_source{};
  bool pilot_ground{}, mission_mode{}, mode_registered{}, mission_healthy{};
  std::uint32_t blocked_modes{};

  void fence(Time stamp_us, bool breached, Time now) {
    // A replay cannot extend the window, even if its value is clear.
    fence_rx = !breached && stamp_us > flags_stamp ? now : 0;
    if (stamp_us > flags_stamp) flags_stamp = stamp_us;
  }

  bool clear_fence(Time now) const {
    // Source stamps share the FMU's clock. Also reject an old batch of queued
    // flags relative to the most recent VehicleStatus from the same FMU.
    const auto skew = flags_stamp > status_stamp ? flags_stamp - status_stamp
                                                 : status_stamp - flags_stamp;
    return one_flags_source && recent(now, status_rx, 1000 * ms) &&
           recent(now, fence_rx, 1000 * ms) && skew <= 1000000;
  }

  bool external_allowed(unsigned mode) const {
    return mode >= 23 && mode <= 30 && !(blocked_modes & (1U << mode));
  }

  template <typename Vehicle>
  const char *vehicle(const Vehicle &v, unsigned system_id, unsigned mode, Time now) {
    if (v.system_id != system_id || v.vehicle_type != Vehicle::VEHICLE_TYPE_FIXED_WING ||
        v.is_vtol || v.in_transition_mode) return "wrong_vehicle";
    if (v.timestamp == 0 || v.timestamp <= status_stamp) return "status_timestamp";
    if (v.failsafe || v.failsafe_and_user_took_over || v.failure_detector_status ||
        v.rc_calibration_in_progress || v.calibration_enabled) return "px4_unhealthy";
    status_stamp = v.timestamp;
    status_rx = now;
    armed_airborne = v.arming_state == Vehicle::ARMING_STATE_ARMED && v.takeoff_time != 0;
    const bool intended = v.nav_state == v.nav_state_user_intention && !v.executor_in_charge;
    prior_mode = intended && (v.nav_state == Vehicle::NAVIGATION_STATE_AUTO_MISSION ||
                              v.nav_state == Vehicle::NAVIGATION_STATE_POSCTL);
    // v1.17 ModeManagement::getModeStatus adds this bit for registered
    // slots even while their run checks inhibit entry. No health dependency
    // here, or ground readiness would require a flight already in progress.
    mode_registered = mode >= 23 && mode <= 30 && (v.can_set_nav_states_mask & (1U << mode));
    survey_mode = intended && mode >= 23 && mode <= 30 && v.nav_state == mode;
    mission_mode = intended && v.arming_state == Vehicle::ARMING_STATE_ARMED &&
                   v.nav_state == Vehicle::NAVIGATION_STATE_AUTO_MISSION;
    pilot_ground = intended && v.arming_state == Vehicle::ARMING_STATE_DISARMED &&
        !v.takeoff_time && v.pre_flight_checks_pass &&
        (v.nav_state == Vehicle::NAVIGATION_STATE_MANUAL ||
         v.nav_state == Vehicle::NAVIGATION_STATE_ALTCTL ||
         v.nav_state == Vehicle::NAVIGATION_STATE_POSCTL ||
         v.nav_state == Vehicle::NAVIGATION_STATE_STAB);
    return nullptr;
  }

  std::string_view phase(Time now, bool active) const {
    if (!mode_registered || !dds_ready || !clear_fence(now) || !mission_healthy ||
        !recent(now, radio_rx, 300 * ms)) return "WAIT";
    const bool landed = recent(now, landed_rx, 1500 * ms);
    const bool flying = recent(now, airborne_rx, 1500 * ms);
    if (active) return survey_mode && armed_airborne && flying ? "SURVEY" : "WAIT";
    if (pilot_ground && landed) return "GROUND";
    if (mission_mode && (landed || flying)) return "MISSION";
    return "WAIT";
  }

  const char *inhibit(Time now, bool active, bool runway = false) const {
    if (!recent(now, status_rx, 1000 * ms)) return "vehicle_status_timeout";
    if (!clear_fence(now)) return "fence_breach_or_stale";
    if (!dds_ready) return "dds_endpoints";
    if (!armed_airborne) return "not_in_flight";
    if (!recent(now, airborne_rx, 1500 * ms)) return "land_or_stale";
    if (!recent(now, radio_rx, 300 * ms)) return "rc_lost";
    if (active ? !survey_mode : !prior_mode) return "mode_changed";
    if (runway && phase(now, active) != (active ? "SURVEY" : "MISSION")) {
      return "runway_interlock";
    }
    return nullptr;
  }
};

class Session {
 public:
  // SIH and deterministic tests hold their supplied timestamp constant
  // throughout one simulation step. Live sockets use CLOCK_MONOTONIC.
  explicit Session(int fd, bool runway = false, ReadClock clock = nullptr)
      : fd_(fd), runway_(runway), clock_(clock) {}
  Interlocks checks;
  unsigned mode_id{};
  const char *failure() const { return failure_; }
  bool active() const { return active_ && !failure_; }
  const Guidance &guidance() const { return stream_.latest(); }

  void stop(const char *reason) {
    if (failure_) return;
    failure_ = reason;
    send_status(fd_, std::string("STOP ") + reason);
  }

  bool available(Time now) const {
    return ready_sent_ && eligible(now) && (!runway_ || checks.external_allowed(mode_id));
  }

  // PX4 won't clear its mode_req_other bit until it receives a successful
  // arming check. Do not tell the automatic caller READY before that exchange.
  bool answer_health_check(Time now) {
    if (!runway_ || ready_sent_) return available(now);
    if (!eligible(now)) {
      passed_at_flags_stamp_ = 0;
      return false;
    }
    if (!passed_at_flags_stamp_) passed_at_flags_stamp_ = checks.flags_stamp;
    return true;
  }

  Time poll(Time now) {
    if (!failure_) {
      if (const char *error = stream_.poll(fd_, now, clock_)) stop(error);
      interlocks_changed(now);
    }
    return now;
  }

  void interlocks_changed(Time now) {
    if (failure_ || (!ready_sent_ && !(runway_ && stream_.started()))) return;
    if (const char *error = checks.inhibit(now, active_, runway_)) return stop(error);
    if (runway_ && ready_sent_ && !checks.external_allowed(mode_id)) stop("px4_inhibited");
  }

  void report(Time now) {
    now = poll(now);
    if (failure_) return;
    const bool acknowledged = passed_at_flags_stamp_ && checks.flags_stamp > passed_at_flags_stamp_ &&
                              checks.external_allowed(mode_id);
    const bool ready = eligible(now) && (!runway_ || acknowledged);
    const char *state = active_ ? "ACTIVE " : (ready ? "READY " : "PRIMING ");
    auto reply = state + std::to_string(mode_id) + (checks.clear_fence(now) ? " 1" : " 0");
    if (runway_) {
      const auto phase = checks.phase(now, active_);
      if (phase == "GROUND") saw_ground_ = true;
      if (phase == "MISSION" && !saw_ground_) return stop("mission_without_ground");
      reply += ' ';
      reply += phase;
    }
    if (!send_status(fd_, reply)) return stop("status_send_failed");
    ready_sent_ = ready;
  }

  // Invoked only by ModeBase after PX4 reports our registered nav_state.
  void activate(Time now) {
    if (failure_) return;
    if (!ready_sent_ || active_) return stop("unexpected_activation");
    active_ = true;
    report(now);
    if (!available(clock_ ? clock_() : now)) stop("activation_inhibited");
  }

 private:
  bool eligible(Time now) const {
    return !failure_ && (!runway_ || saw_ground_) && stream_.primed(now) &&
           !checks.inhibit(now, active_, runway_);
  }

  const int fd_;
  const bool runway_;
  const ReadClock clock_;
  Stream stream_;
  const char *failure_{};
  bool ready_sent_{}, active_{}, saw_ground_{};
  Time passed_at_flags_stamp_{};
};

}  // namespace raptor
