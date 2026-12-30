// Test-only parent socket peer. It does not initialize ROS, publish any
// setpoints or connect to a vehicle. Never install it as the flight bridge.
#include "../src/guidance.hpp"

#include <string_view>
#include <unistd.h>

int main(int argc, char **argv) {
  using namespace raptor;
  int fd{};
  const bool runway = argc == 4 && std::string_view(argv[3]) == "runway";
  if ((argc != 3 && !runway) || !number(argv[1], fd) || !connected_socket(fd) ||
      std::string_view(argv[2]) != "7") return 2;
  Session s(fd, runway, now_ns);
  s.mode_id = 24;
  auto &i = s.checks;
  i.dds_ready = i.mode_registered = i.mission_healthy = true;
  const auto start = now_ns();
  auto last = start;
  s.report(start);  // Initial discovery without a fence sample
  i.one_flags_source = true;
  unsigned active_ticks = 0;
  while (!s.failure() && now_ns() - start < 5000 * ms) {
    usleep(10000);
    auto now = now_ns();
    i.pilot_ground = runway && now - start < 300 * ms;
    i.armed_airborne = !i.pilot_ground;
    i.prior_mode = i.mission_mode = i.armed_airborne && !s.active();
    i.status_rx = i.radio_rx = now;
    i.airborne_rx = i.armed_airborne ? now : 0;
    i.landed_rx = i.pilot_ground ? now : 0;
    i.status_stamp = now / 1000;
    i.fence(i.status_stamp, false, now);
    now = s.poll(now);
    if (runway) i.blocked_modes = s.answer_health_check(now) ? 0 : (1U << 24);
    if (now - last < 100 * ms) continue;
    last = now;
    if (s.active() && ++active_ticks > 3) {
      i.fence(++i.status_stamp, true, now);
      s.interlocks_changed(now);
    } else if (s.available(now) && !s.active()) {
      i.prior_mode = false;
      i.survey_mode = true;
      s.activate(now);
    } else {
      s.report(now);
    }
  }
  const auto &sp = s.guidance();
  return !s.failure() || std::string_view(s.failure()) != "fence_breach_or_stale" ||
         sp.course != 3.14159265F || sp.amsl != 211.75F || sp.eas != 15.F;
}
