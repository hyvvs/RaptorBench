#include "guidance.hpp"

#include <chrono>
#include <cstdio>
#include <memory>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/message_compatibility_check.hpp>
#include <px4_ros2/components/shared_subscription.hpp>
#include <px4_ros2/control/setpoint_types/fixedwing/lateral_longitudinal.hpp>
#include <px4_ros2/utils/message_version.hpp>

namespace {
using namespace std::chrono_literals;
using raptor::now_ns;
using raptor::Session;
using raptor::ms;
using Vehicle = px4_msgs::msg::VehicleStatus;
using Flags = px4_msgs::msg::FailsafeFlags;
using Land = px4_msgs::msg::VehicleLandDetected;
using Radio = px4_msgs::msg::ManualControlSetpoint;
using Lateral = px4_msgs::msg::FixedWingLateralSetpoint;
using Longitudinal = px4_msgs::msg::FixedWingLongitudinalSetpoint;
using Setpoint = px4_ros2::FwLateralLongitudinalSetpointType;

template <typename Message>
std::string topic(const std::string &name) {
  return "fmu/" + name + px4_ros2::getMessageNameVersion<Message>();
}

class RaptorMode final : public px4_ros2::ModeBase {
 public:
  RaptorMode(rclcpp::Node &node, Session &session)
      : ModeBase(node, Settings{"RaptorBench"}.preventArming(true)),
        session_(session), setpoint_(std::make_shared<Setpoint>(*this)) {
    modeRequirements().global_position = true;
    modeRequirements().home_position = true;
    // The setpoint type supplies the local altitude, position, attitude
    // and angular velocity requirements, and a 30 Hz active update timer.
  }

  void checkArmingAndRunConditions(px4_ros2::HealthAndArmingCheckReporter &r) override {
    if (!session_.answer_health_check(now_ns())) {
      r.armingCheckFailureExt(px4_ros2::events::ID("raptor_unavailable"),
                              px4_ros2::events::Log::Error,
                              "RaptorBench guidance unavailable");
    }
  }

  void onActivate() override { session_.activate(now_ns()); }
  void onDeactivate() override { session_.stop("deactivated"); }

  void updateSetpoint(float) override {
    const auto now = now_ns();
    session_.poll(now);
    if (!isActive() || !isArmed() || !session_.active() || !session_.available(now)) {
      return session_.stop("control_inhibited");
    }
    const auto &sp = session_.guidance();
    setpoint_->updateWithAltitude(sp.amsl, sp.course, sp.eas);
  }

 private:
  Session &session_;
  std::shared_ptr<Setpoint> setpoint_;
};

void run(Session &s, unsigned system_id) {
  auto node = std::make_shared<rclcpp::Node>("raptor_px4_bridge");
  if (node->get_parameter("use_sim_time").as_bool()) return s.stop("clock_mismatch");
  const auto status_topic = topic<Vehicle>("out/vehicle_status");
  const auto flags_topic = topic<Flags>("out/failsafe_flags");
  const auto radio_topic = topic<Radio>("out/manual_control_setpoint");
  const auto land_topic = topic<Land>("out/vehicle_land_detected");
  const auto lateral_topic = topic<Lateral>("in/fixed_wing_lateral_setpoint");
  const auto longitudinal_topic = topic<Longitudinal>("in/fixed_wing_longitudinal_setpoint");

  // Register before ModeBase and use its *same* ordered subscription. Thus the
  // activating sample is checked before the library's immediate first update.
  auto status = SharedSubscription<Vehicle>::create(
      *node, status_topic, [&](const Vehicle::UniquePtr &v) {
        if (const char *error = s.checks.vehicle(*v, system_id, s.mode_id, now_ns())) {
          return s.stop(error);
        }
        if (!s.mode_id && v->arming_state != Vehicle::ARMING_STATE_DISARMED) {
          s.stop("register_disarmed");
        }
      });
  auto flags = node->create_subscription<Flags>(
      flags_topic, rclcpp::QoS(1).best_effort(), [&](Flags::UniquePtr msg) {
        const auto now = now_ns();
        s.checks.fence(msg->timestamp, msg->geofence_breached, now);
        s.checks.blocked_modes = msg->mode_req_other;
        s.checks.mission_healthy = !msg->auto_mission_missing && !msg->mission_failure &&
            !msg->navigator_failure && !msg->home_position_invalid && !msg->manual_control_signal_lost &&
            !msg->global_position_invalid && !msg->local_position_invalid &&
            !msg->local_altitude_invalid && !msg->local_velocity_invalid &&
            !msg->attitude_invalid && !msg->angular_velocity_invalid;
        s.interlocks_changed(now);
      });
  auto radio = node->create_subscription<Radio>(
      radio_topic, rclcpp::QoS(1).best_effort(), [&](Radio::UniquePtr msg) {
        const auto now = now_ns();
        s.checks.radio_rx = msg->valid && msg->data_source == Radio::SOURCE_RC ? now : 0;
        s.interlocks_changed(now);
      });
  auto land = node->create_subscription<Land>(
      land_topic, rclcpp::QoS(1).best_effort(), [&](Land::UniquePtr msg) {
        const auto now = now_ns();
        s.checks.landed_rx = msg->landed && !msg->freefall ? now : 0;
        s.checks.airborne_rx = !msg->landed && !msg->maybe_landed && !msg->ground_contact &&
                               !msg->freefall ? now : 0;
        s.interlocks_changed(now);
      });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = now_ns() + 15000 * ms;
  while (rclcpp::ok() && !s.failure() && !s.checks.status_rx && now_ns() < deadline) {
    executor.spin_once(20ms);
  }
  executor.remove_node(node);
  if (s.failure()) return;
  if (!s.checks.status_rx || node->count_publishers(status_topic) != 1) {
    return s.stop("no_unique_px4");
  }
  // This unversioned message is consumed directly here and is absent
  // from the pinned interface library's standard set of checked topics.
  if (!px4_ros2::messageCompatibilityCheck(*node, {{"fmu/out/failsafe_flags", "FailsafeFlags"}})) {
    return s.stop("flags_format_mismatch");
  }
  RaptorMode mode(*node, s);
  if (!mode.doRegister() || mode.id() < Vehicle::NAVIGATION_STATE_EXTERNAL1 ||
      mode.id() > Vehicle::NAVIGATION_STATE_EXTERNAL8) return s.stop("registration_failed");
  if (s.failure()) return;
  s.mode_id = mode.id();
  executor.add_node(node);
  const auto start = now_ns();
  auto report = [&] {
    // DDS setpoints have no target system field. Require an isolated PX4 graph
    // as well as a matching system ID. Counts are discovery checks, not ACKs.
    s.checks.one_flags_source = node->count_publishers(flags_topic) == 1;
    s.checks.dds_ready = node->count_publishers(status_topic) == 1 &&
        node->count_publishers(land_topic) == 1 && node->count_publishers(radio_topic) == 1 &&
        node->count_subscribers(lateral_topic) == 1 && node->count_subscribers(longitudinal_topic) == 1 &&
        node->count_publishers(lateral_topic) == 1 && node->count_publishers(longitudinal_topic) == 1;
    const auto now = now_ns();
    if (now > start + 1000 * ms && !raptor::recent(now, s.checks.status_rx, 1000 * ms)) {
      return s.stop("vehicle_status_timeout");
    }
    s.report(now);
  };
  report();
  auto reports = node->create_wall_timer(100ms, report);
  auto watchdog = node->create_wall_timer(10ms, [&] { s.poll(now_ns()); });
  while (rclcpp::ok() && !s.failure()) executor.spin_once(20ms);
  if (!s.failure()) s.stop("shutdown");
  if (rclcpp::ok() && mode.isActive()) {
    // No setpoints are possible after stop(). Notify the onboard commander
    // and keep answering its health requests briefly with can_arm_and_run=false.
    // PX4 chooses the fallback. Never contend with the pilot via a mode command.
    mode.completed(px4_ros2::Result::ModeFailureOther);
    const auto until = now_ns() + 600 * ms;
    while (rclcpp::ok() && mode.isActive() && now_ns() < until) executor.spin_once(20ms);
  }
  executor.remove_node(node);
}
}  // namespace

int main(int argc, char **argv) {
  int fd{};
  unsigned system_id{};
  const bool runway = argc == 4 && std::string_view(argv[3]) == "runway";
  if ((argc != 3 && !runway) || !raptor::number(argv[1], fd) || !raptor::connected_socket(fd) ||
      !raptor::number(argv[2], system_id) || system_id < 1 || system_id > 245) {
    std::fprintf(stderr, "Expected inherited Unix SEQPACKET fd, PX4 system ID 1..245 and optional runway\n");
    return 2;
  }
  Session session(fd, runway);
  try {
    rclcpp::init(1, argv);
    run(session, system_id);
  } catch (const std::exception &error) {
    session.stop("bridge_error");
    std::fprintf(stderr, "RaptorBench bridge error: %s\n", error.what());
  } catch (...) {
    session.stop("bridge_error");
  }
  close(fd);
  if (rclcpp::ok()) rclcpp::shutdown();
  return session.failure() && std::string_view(session.failure()) == "deactivated" ? 0 : 1;
}
