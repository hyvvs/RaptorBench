// Test-only parent socket peer. It does not initialize ROS, publish any
// setpoints or connect to a vehicle. Never install it as the flight bridge.
#include "../src/guidance.hpp"

#include <string_view>
#include <unistd.h>

int main(int argc, char **argv) {
  using namespace raptor;
  int fd{};
  if (argc != 3 || !number(argv[1], fd) || !connected_socket(fd) ||
      std::string_view(argv[2]) != "7") return 2;
  Session s(fd);
  s.mode_id = 24;
  auto &i = s.checks;
  i.armed_airborne = i.dds_ready = i.prior_mode = true;
  const auto start = now_ns();
  auto last = start;
  s.report(start);  // Initial discovery without a fence sample
  i.one_flags_source = true;
  unsigned active_ticks = 0;
  while (!s.failure() && now_ns() - start < 5000 * ms) {
    usleep(10000);
    const auto now = now_ns();
    i.status_rx = i.radio_rx = i.airborne_rx = now;
    i.status_stamp = now / 1000;
    i.fence(i.status_stamp, false, now);
    s.poll(now);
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
