#include "../src/guidance.hpp"

#include <iostream>
#include <unistd.h>

namespace {
using namespace raptor;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(\
  std::string("line ") + std::to_string(__LINE__) + " failed: " #x); } while (false)

struct Status {
  enum { VEHICLE_TYPE_FIXED_WING = 2, ARMING_STATE_ARMED = 2, ARMING_STATE_DISARMED = 1,
         NAVIGATION_STATE_MANUAL = 0, NAVIGATION_STATE_ALTCTL = 1, NAVIGATION_STATE_STAB = 15,
         NAVIGATION_STATE_AUTO_MISSION = 3, NAVIGATION_STATE_POSCTL = 2 };
  unsigned system_id{7}, vehicle_type{2}, arming_state{2}, executor_in_charge{};
  unsigned can_set_nav_states_mask{1U << 24};
  unsigned nav_state{3}, nav_state_user_intention{3}, failure_detector_status{};
  bool is_vtol{}, in_transition_mode{}, failsafe{}, failsafe_and_user_took_over{},
       rc_calibration_in_progress{}, calibration_enabled{}, pre_flight_checks_pass{true};
  Time timestamp{1}, takeoff_time{1};
};

struct Pair {
  int fd[2]{};
  Pair() { CHECK(socketpair(AF_UNIX, SOCK_SEQPACKET, 0, fd) == 0); }
  ~Pair() { close(fd[0]); close(fd[1]); }
  void send_packet(const std::string &text) { CHECK(send_status(fd[0], text)); }
  std::string reply() {
    char buf[128];
    const auto n = recv(fd[0], buf, sizeof(buf), MSG_DONTWAIT);
    CHECK(n > 0);
    return {buf, static_cast<std::size_t>(n)};
  }
};

struct Fixture {
  Pair sock;
  Session session;
  Status v;
  Time now{4000 * ms};
  unsigned seq{};
  explicit Fixture(bool runway = false) : session(sock.fd[1], runway) {
    session.mode_id = 24;
    CHECK(connected_socket(sock.fd[1]));
  }

  void sample(unsigned state = 3) {
    v.nav_state = v.nav_state_user_intention = state;
    ++v.timestamp;
    CHECK(!session.checks.vehicle(v, 7, session.mode_id, now));
    session.checks.radio_rx = now;
    session.checks.airborne_rx = v.takeoff_time ? now : 0;
    session.checks.landed_rx = v.takeoff_time ? 0 : now;
    session.checks.one_flags_source = true;
    session.checks.fence(v.timestamp, false, now);
    session.checks.dds_ready = true;
    session.checks.mission_healthy = true;
  }
  void packet() {
    sock.send_packet("RB1 " + std::to_string(++seq) + " " +
                     std::to_string(now) + " -1.5 145.25 14.5");
  }
  void prime() {
    for (unsigned i = 0; i <= 10; ++i) {
      now += 100 * ms;
      sample();
      packet();
      session.report(now);
      CHECK(!session.active());
      CHECK(sock.reply() == (i == 10 ? "READY 24 1" : "PRIMING 24 1"));
    }
    CHECK(session.available(now));
  }
  void activate() {
    prime();
    sample(24);
    session.activate(now);
    CHECK(session.active());
    CHECK(sock.reply() == "ACTIVE 24 1");
    const auto &sp = session.guidance();
    CHECK(sp.seq == 11 && sp.course == -1.5F && sp.amsl == 145.25F && sp.eas == 14.5F);
  }
  void stopped(const char *why) {
    CHECK(session.failure());
    CHECK(!session.active() && !session.available(now));
    CHECK(sock.reply() == std::string("STOP ") + why);
    session.activate(now);
    session.report(now);
    CHECK(std::string(session.failure()) == why);
    char c;
    CHECK(recv(sock.fd[0], &c, 1, MSG_DONTWAIT) < 0 && errno == EAGAIN);
  }
};

struct Runway : Fixture {
  Runway() : Fixture(true) {
    v.arming_state = Status::ARMING_STATE_DISARMED;
    v.takeoff_time = 0;
    sample(2);
  }

  void expect(const char *text) {
    session.report(now);
    CHECK(sock.reply() == text);
  }

  void launch() {
    expect("PRIMING 24 1 GROUND");
    v.arming_state = Status::ARMING_STATE_ARMED;
    sample(3);
    expect("PRIMING 24 1 MISSION"); // Rolling on the runway
    CHECK(!session.answer_health_check(now));
    v.takeoff_time = 1;
    session.checks.blocked_modes = 1U << 24;
    for (unsigned i = 0; i <= 10; ++i) {
      now += 100 * ms;
      sample(3);
      packet();
      expect("PRIMING 24 1 MISSION");
      CHECK(!session.active());
    }
    CHECK(session.answer_health_check(now));
    CHECK(!session.available(now));
    sample(3);
    expect("PRIMING 24 1 MISSION"); // PX4 has yet to clear its mode block
    session.checks.blocked_modes = 0;
    sample(3);
    expect("READY 24 1 MISSION");
    CHECK(session.available(now));
  }
};

void runway_lifecycle() {
  Runway pre;
  auto &i = pre.session.checks;
  i.landed_rx = 0;
  pre.expect("PRIMING 24 1 WAIT");
  pre.sample(2);
  i.radio_rx = 0;
  pre.expect("PRIMING 24 1 WAIT");
  pre.v.can_set_nav_states_mask = 1U << 23;
  pre.sample(2);
  pre.expect("PRIMING 24 1 WAIT");
  pre.v.can_set_nav_states_mask = 1U << 24;
  pre.v.pre_flight_checks_pass = false;
  pre.sample(2);
  pre.expect("PRIMING 24 1 WAIT");
  pre.v.pre_flight_checks_pass = true;
  pre.sample(3); // Disarmed Mission isn't a pilot mode
  pre.expect("PRIMING 24 1 WAIT");
  pre.sample(15);
  i.mission_healthy = false;
  pre.expect("PRIMING 24 1 WAIT");
  pre.sample(15);
  i.blocked_modes = 1U << 24; // Registered, but PX4 correctly inhibits in-flight mode on ground
  pre.expect("PRIMING 24 1 GROUND");
  CHECK(!pre.session.answer_health_check(pre.now));
  pre.v.arming_state = 2;
  pre.v.takeoff_time = 1;
  pre.sample(2);
  pre.expect("PRIMING 24 1 WAIT");
  pre.packet(); // Position is only allowed in the manual workflow
  pre.session.poll(pre.now);
  pre.stopped("runway_interlock");
  Runway bypass;
  bypass.v.arming_state = 2;
  bypass.sample(3);
  bypass.session.report(bypass.now);
  bypass.stopped("mission_without_ground");
  Runway disagreement;
  disagreement.launch();
  disagreement.sample(24);
  disagreement.v.nav_state_user_intention = 2;
  ++disagreement.v.timestamp;
  CHECK(!disagreement.session.checks.vehicle(disagreement.v, 7, 24, disagreement.now));
  disagreement.session.activate(disagreement.now);
  disagreement.stopped("mode_changed");
  Runway pilot;
  pilot.launch();
  pilot.sample(24);
  pilot.session.activate(pilot.now);
  CHECK(pilot.session.active() && pilot.sock.reply() == "ACTIVE 24 1 SURVEY");
  pilot.sample(2);
  pilot.session.stop("deactivated");
  pilot.stopped("deactivated");
  Runway fault;
  fault.launch();
  fault.sample(24);
  fault.session.activate(fault.now);
  CHECK(fault.sock.reply() == "ACTIVE 24 1 SURVEY");
  fault.session.checks.blocked_modes = 1U << 24;
  fault.session.interlocks_changed(fault.now);
  fault.stopped("px4_inhibited");
}

void protocol() {
  Guidance g;
  CHECK(parse("RB1 1 1 -3.141592654 -22 1.5e1\n", g));
  CHECK(!connected_socket(-1));
  CHECK(now_ns() > 0);
  for (const auto *packet : {
      "", "RB2 1 1 0 123 15", "RB1 1 1 0 123", "RB1 1 1 0 123 15 0",
      "RB1 0 1 0 123 15", "RB1 -1 1 0 123 15", "RB1 1 0 0 123 15",
      "RB1 1 1 nan 123 15", "RB1 1 1 0 inf 15", "RB1 1 1 0 123 NaN",
      "RB1 1 1 -3.2 123 15", "RB1 1 1 0 20001 15", "RB1 1 1 0 123 0",
      "RB1 1 1 0 123 201", "RB1 1 1 0 123 1e1000", "RB1 1 1 0 123 15m/s",
      "RB1 18446744073709551616 1 0 123 15"}) CHECK(!parse(packet, g));
  CHECK(!parse(std::string("RB1 1 1 0 123 15") + '\0', g));
  Fixture oversized;
  oversized.sock.send_packet(std::string(257, 'x'));
  oversized.session.poll(oversized.now);
  oversized.stopped("bad_packet");
  Fixture order;
  order.seq = 1;
  order.packet();
  order.session.poll(order.now);
  order.stopped("sequence_error");
  Fixture old;
  old.packet();
  old.session.poll(old.now + max_gap + 1);
  old.stopped("timestamp_error");
  Fixture future;
  future.packet();
  future.session.poll(future.now - 1);
  future.stopped("timestamp_error");
}

void interlocks() {
  Fixture f;
  auto &i = f.session.checks;
  const auto status = [&] { return i.vehicle(f.v, 7, 24, f.now); };
  f.v.system_id = 9;
  CHECK(status());
  f.v.system_id = 7;
  f.v.is_vtol = true;
  CHECK(status());
  f.v.is_vtol = false;
  f.v.failsafe = true;
  CHECK(status());
  f.v.failsafe = false;
  f.sample(2);
  CHECK(status());  // Replayed PX4 status timestamp
  CHECK(!i.inhibit(f.now, false));
  CHECK(i.inhibit(f.now, true));
  f.v.arming_state = 1;
  f.sample();
  CHECK(i.inhibit(f.now, false));
  f.v.arming_state = 2;
  f.v.takeoff_time = 0;
  f.sample();
  CHECK(i.inhibit(f.now, false));
  f.v.takeoff_time = 1;
  f.sample(24);
  CHECK(!i.inhibit(f.now, true));
  i.dds_ready = false;
  CHECK(i.inhibit(f.now, true));
  f.sample(24);
  i.radio_rx -= 301 * ms;
  CHECK(i.inhibit(f.now, true));
  f.sample(24);
  i.airborne_rx -= 1501 * ms;
  CHECK(i.inhibit(f.now, true));
  f.sample(24);
  i.status_rx -= 1001 * ms;
  CHECK(i.inhibit(f.now, true));
}

void fence() {
  Fixture pre;
  pre.sample();
  auto &i = pre.session.checks;
  i.fence(pre.v.timestamp + 1, true, pre.now);
  pre.session.report(pre.now);
  CHECK(pre.sock.reply() == "PRIMING 24 0");
  CHECK(!i.clear_fence(pre.now));
  i.fence(pre.v.timestamp + 1, false, pre.now);
  CHECK(!i.clear_fence(pre.now));  // duplicate timestamp
  i.fence(pre.v.timestamp + 2, false, pre.now);
  CHECK(i.clear_fence(pre.now));
  i.one_flags_source = false;
  CHECK(!i.clear_fence(pre.now));
  i.one_flags_source = true;
  i.fence(pre.v.timestamp + 1000001, false, pre.now);
  CHECK(!i.clear_fence(pre.now));  // FMU clock mismatch
  Fixture stale;
  stale.prime();
  stale.session.checks.fence_rx = stale.now - 1000 * ms - 1;
  stale.session.poll(stale.now);
  stale.stopped("fence_breach_or_stale");
  Fixture breach;
  breach.activate();
  breach.session.checks.fence(breach.v.timestamp + 1, true, breach.now);
  breach.session.interlocks_changed(breach.now);
  breach.stopped("fence_breach_or_stale");
}

void lifecycle() {
  Fixture early;
  early.session.report(early.now + 60000 * ms);  // No input timeout before first packet
  CHECK(early.sock.reply() == "PRIMING 24 0");
  early.session.activate(early.now + 60000 * ms);
  early.stopped("unexpected_activation");
  Fixture before;
  before.prime();
  before.now += max_gap + 1;
  before.packet();
  before.session.poll(before.now);
  before.stopped("guidance_timeout");
  Fixture timeout;
  timeout.activate();
  timeout.session.poll(timeout.now + max_gap);
  CHECK(timeout.session.active());
  timeout.session.poll(timeout.now + max_gap + 1);
  timeout.stopped("guidance_timeout");
  Fixture dup;
  dup.activate();
  dup.session.activate(dup.now);
  dup.stopped("unexpected_activation");
  Fixture change;
  change.activate();
  change.sample(2);
  change.session.poll(change.now);
  change.stopped("mode_changed");
  Fixture lost;
  lost.activate();
  CHECK(shutdown(lost.sock.fd[0], SHUT_WR) == 0);
  lost.session.poll(lost.now);
  lost.stopped("controller_disconnected");
  Fixture replay;
  replay.activate();
  replay.packet();  // Same timestamp but new sequence
  replay.session.poll(replay.now);
  replay.stopped("timestamp_error");
  Fixture deactivate;
  deactivate.activate();
  deactivate.session.stop("deactivated");
  deactivate.stopped("deactivated");
}
Time receipt{};
Time received_at() { return receipt; }

void receive_clock() {
  const Time before = 4000 * ms;
  // The controller sends after the executor samples "before", but before
  // the executor reads the packet. Its timestamp is already valid at recv.
  Pair peer;
  Session session(peer.fd[1], false, received_at);
  receipt = before + 20 * ms;
  peer.send_packet("RB1 1 4010000000 1 100 9");
  CHECK(session.poll(before) == receipt);
  CHECK(!session.failure() && session.guidance().seq == 1);

  // The sender timestamp is still in the future at receipt.
  peer.send_packet("RB1 2 4020000001 1 100 9");
  session.poll(receipt);
  CHECK(peer.reply() == "STOP timestamp_error");

  // A fresh replacement must not hide a missed deadline while the
  // executor was stopped immediately before recv.
  Pair stall;
  Session delayed(stall.fd[1], false, received_at);
  stall.send_packet("RB1 1 4020000000 1 100 9");
  delayed.poll(receipt);
  const auto previous = receipt;
  receipt += max_gap + 1;
  stall.send_packet("RB1 2 4240000000 1 100 9");
  delayed.poll(previous);
  CHECK(stall.reply() == "STOP guidance_timeout");
  CHECK(delayed.guidance().seq == 1);

  Pair reverse;
  Session invalid(reverse.fd[1], false, received_at);
  reverse.send_packet("RB1 1 4020000000 1 100 9");
  invalid.poll(receipt + 1);
  CHECK(reverse.reply() == "STOP timestamp_error");
}
}  // namespace

int main() {
  protocol();
  receive_clock();
  interlocks();
  fence();
  lifecycle();
  runway_lifecycle();
  std::cout << "PX4 bridge protocol, interlocks and lifecycle passed\n";
}
