#pragma once
#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX)
#error "This fixture is exclusively for the Linux PX4 software simulator."
#endif
#include "rb_guidance.hpp"
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/vehicle_magnetometer.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/register_ext_component_request.h>
#include <uORB/topics/register_ext_component_reply.h>
#include <uORB/topics/arming_check_request.h>
#include <uORB/topics/arming_check_reply.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/fixed_wing_lateral_setpoint.h>
#include <uORB/topics/fixed_wing_longitudinal_setpoint.h>

// This test adapter replaces DDS transport in the simulated plane only.
// There is no device, radio, network listener or externally addressable service.
// The parent passes one connected AF_UNIX socket directly to its child PX4.
namespace rb_sitl {
class Fixture {
    using V = vehicle_status_s;
    using R = manual_control_setpoint_s;
    uORB::Publication<R> stick{ORB_ID(manual_control_input)};
    uORB::Publication<register_ext_component_request_s> request{ORB_ID(register_ext_component_request)};
    uORB::Publication<arming_check_reply_s> health{ORB_ID(arming_check_reply)};
    uORB::Publication<vehicle_control_mode_s> config{ORB_ID(config_control_setpoints)};
    uORB::Publication<fixed_wing_lateral_setpoint_s> lateral{ORB_ID(fixed_wing_lateral_setpoint)};
    uORB::Publication<fixed_wing_longitudinal_setpoint_s> vertical{ORB_ID(fixed_wing_longitudinal_setpoint)};
    uORB::Subscription status{ORB_ID(vehicle_status)}, land{ORB_ID(vehicle_land_detected)};
    uORB::Subscription reply{ORB_ID(register_ext_component_reply)}, checks{ORB_ID(arming_check_request)};
    uORB::Subscription radio{ORB_ID(manual_control_setpoint)}, flags{ORB_ID(failsafe_flags)};
    uORB::Subscription baro{ORB_ID(vehicle_air_data)}, mag{ORB_ID(vehicle_magnetometer)};
    uORB::Subscription gps{ORB_ID(vehicle_gps_position)}, pitot{ORB_ID(airspeed_validated)};
    bool release_checked{}, release_allowed{};
    bool fresh_at_release(uint64_t t) {
        vehicle_air_data_s air{};
        vehicle_magnetometer_s compass{};
        sensor_gps_s fix{};
        airspeed_validated_s speed{};
        R rc{};
        const auto fresh = [t](uint64_t stamp) { return stamp && stamp <= t && t - stamp <= 350000; };
        return state.arming_state == V::ARMING_STATE_ARMED && state.nav_state == V::NAVIGATION_STATE_AUTO_MISSION &&
               // Commander publishes status at 2 Hz or on change.
               !state.failsafe && state.timestamp && state.timestamp <= t && t - state.timestamp <= 600000 &&
               baro.copy(&air) && fresh(air.timestamp) && PX4_ISFINITE(air.baro_pressure_pa) &&
               mag.copy(&compass) && fresh(compass.timestamp) && PX4_ISFINITE(compass.magnetometer_ga[0]) &&
               PX4_ISFINITE(compass.magnetometer_ga[1]) && PX4_ISFINITE(compass.magnetometer_ga[2]) &&
               gps.copy(&fix) && fresh(fix.timestamp) && fix.fix_type >= 3 &&
               pitot.copy(&speed) && fresh(speed.timestamp) && speed.airspeed_source == 1 &&
               PX4_ISFINITE(speed.calibrated_airspeed_m_s) &&
               radio.copy(&rc) && fresh(rc.timestamp) && rc.valid && rc.data_source == R::SOURCE_RC;
    }
    static int socket_fd() {
        const auto env = getenv("RAPTOR_SIH_FD");
        const int fd = env ? atoi(env) : -1;
        return raptor::connected_socket(fd) ? fd : -1;
    }
    const int fd = socket_fd();
    const int clock_fd = getenv("RAPTOR_SIM_CLOCK") ? atoi(getenv("RAPTOR_SIM_CLOCK")) : -1;
    raptor::Session session{fd, true};
    uint64_t rc_time{}, start{}, reported{}, requested{}, armed_at{}, publication{};
    int registration{-1};
    V state{};
public:
    float step(uint64_t t) {
        if (fd < 0) return 0.f;
        if (!start) start = t;
        if (t - rc_time > 20000) {
            R mock{};
            mock.valid = true;
            mock.timestamp = mock.timestamp_sample = rc_time = t;
            mock.data_source = R::SOURCE_RC;
            mock.throttle = -1.f;
            stick.publish(mock);
        }
        // Use the simulator clock for both halves of the interlock protocol.
        const raptor::Time now = t * 1000;
        if (clock_fd < 3 || pwrite(clock_fd, &now, sizeof(now), 0) != sizeof(now)) return 0.f;
        // Include the Python simulator participant in lockstep. Never
        // advance by a whole sweep while the host scheduler pauses it.
        for (int tries=0; tries<3000; ++tries) {
            uint64_t seen{};
            if (pread(clock_fd,&seen,sizeof(seen),8) != sizeof(seen) || now <= seen + (session.active() ? 10000000ULL : 40000000ULL)) break;
            usleep(1000);
        }
        if (status.update(&state) && state.arming_state == V::ARMING_STATE_ARMED &&
            state.nav_state == V::NAVIGATION_STATE_AUTO_MISSION && !armed_at) armed_at = t;
        // A single, finite external force on the simulated body. No flight
        // controller state, estimator measurements or launch events are set.
        // Simulate the person withholding the throw if a feed has gone
        // stale after arming. Check once and never schedule a second try.
        if (armed_at && !release_checked && t >= armed_at + 3000000) {
            release_checked = true;
            release_allowed = fresh_at_release(t);
            PX4_INFO("RB_SIH_RELEASE %s", release_allowed ? "READY" : "WITHHELD");
        }
        const bool impulse = release_allowed && t < armed_at + 3300000;
        if (!requested && state.timestamp && t - start > 3000000) {
            register_ext_component_request_s r{};
            requested = r.request_id = r.timestamp = t;
            r.px4_ros2_api_version = r.LATEST_PX4_ROS2_API_VERSION;
            r.register_arming_check = r.register_mode = true;
            snprintf(r.name, sizeof(r.name), "RaptorBenchSITL");
            request.publish(r);
        }
        register_ext_component_reply_s rr{};
        if (reply.update(&rr) && rr.request_id == requested && rr.success) {
            registration = rr.arming_check_id;
            session.mode_id = rr.mode_id;
            vehicle_control_mode_s cm{};
            cm.timestamp = t;
            cm.source_id = rr.mode_id;
            cm.flag_control_attitude_enabled = cm.flag_control_rates_enabled = true;
            cm.flag_control_allocation_enabled = cm.flag_control_altitude_enabled = true;
            cm.flag_control_climb_rate_enabled = cm.flag_control_velocity_enabled = true;
            config.publish(cm);
            PX4_INFO("SITL registered RaptorBench %d", rr.mode_id);
        }
        if (registration >= 0) update(t,now);
        return impulse ? 50.f : 0.f;
    }
private:
    void update(uint64_t t, raptor::Time now) {
        auto &c = session.checks;
        // There is exactly one local simulated uORB bus and no DDS endpoints.
        c.dds_ready = c.one_flags_source = true;
        vehicle_land_detected_s l{};
        if (land.update(&l)) {
            c.landed_rx = l.landed && !l.freefall ? now : 0;
            c.airborne_rx = !l.landed && !l.maybe_landed && !l.ground_contact && !l.freefall ? now : 0;
        }
        R r{};
        if (radio.update(&r)) c.radio_rx = r.valid && r.data_source == R::SOURCE_RC ? now : 0;
        failsafe_flags_s f{};
        if (flags.update(&f)) {
            c.fence(f.timestamp, f.geofence_breached, now);
            c.blocked_modes = f.mode_req_other;
            c.mission_healthy = !f.auto_mission_missing && !f.mission_failure && !f.navigator_failure &&
                !f.home_position_invalid && !f.manual_control_signal_lost && !f.global_position_invalid &&
                !f.local_position_invalid && !f.local_altitude_invalid && !f.local_velocity_invalid &&
                !f.attitude_invalid && !f.angular_velocity_invalid;
        }
        if (state.timestamp > c.status_stamp) {
            if (const char *why = c.vehicle(state, 1, session.mode_id, now)) session.stop(why);
            if (c.survey_mode && !session.active() && !session.failure()) session.activate(now);
            else if (!c.survey_mode && session.active()) session.stop("deactivated");
        }
        session.poll(now);
        arming_check_request_s aq{};
        if (checks.update(&aq)) {
            arming_check_reply_s ar{};
            ar.timestamp = t;
            ar.request_id = aq.request_id;
            ar.registration_id = registration;
            ar.can_arm_and_run = session.answer_health_check(now);
            ar.mode_req_prevent_arming = true;
            ar.mode_req_global_position = ar.mode_req_home_position = true;
            ar.mode_req_attitude = ar.mode_req_angular_velocity = true;
            ar.mode_req_local_alt = ar.mode_req_local_position = true;
            health.publish(ar);
        }
        if (now - reported >= 100 * raptor::ms) {
            if (!c.clear_fence(now) || (!session.failure() && !c.mission_healthy && t>7000000)) {
                PX4_WARN("SIH t=%llu sta=%llu f=%llu age=%llu h=%d", (unsigned long long)t,
                  (unsigned long long)c.status_stamp, (unsigned long long)c.flags_stamp,
                  (unsigned long long)((now-c.fence_rx)/raptor::ms), int(c.mission_healthy));
            }
            session.report(now);
            reported = now;
        }
        if (session.active() && session.available(now) && t - publication >= 33000) {
            const auto &sp = session.guidance();
            fixed_wing_lateral_setpoint_s lat{};
            fixed_wing_longitudinal_setpoint_s lon{};
            publication = lat.timestamp = lon.timestamp = t;
            lat.course = sp.course;
            lat.airspeed_direction = lat.lateral_acceleration = NAN;
            lon.altitude = sp.amsl;
            lon.equivalent_airspeed = sp.eas;
            lon.pitch_direct = lon.throttle_direct = lon.height_rate = NAN;
            lateral.publish(lat);
            vertical.publish(lon);
        }
    }
};
}
