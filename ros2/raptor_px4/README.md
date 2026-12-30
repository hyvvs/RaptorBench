# RaptorBench PX4 external mode

`raptor_px4_bridge` registers a **fixed-wing** mode named **RaptorBench** on PX4. The Python controller supplies desired ground course, altitude above mean sea level and equivalent airspeed. PX4 runs attitude, rate, control allocation and energy control. This C++ package never arms, launches, changes mode, writes parameters or sends servo commands. Both automatic workflows authorize the separate Python controller to request mission start, mode entry and return over MAVLink.

This is unvalidated aircraft integration. The standalone tests exercise the local protocol and control interlocks. They cannot establish that the ROS node builds with your installation, the selected vehicle accepts the setpoints, steering achieves the requested course, or a particular recovery action is clear of obstacles. Validate those separately in PX4 SITL and a restrained hardware setup with propulsion disabled before any flight.

## Timing in 5.4

The ROS 2 node and standalone socket peer use the host monotonic clock after a successful receive. A command created after polling started can be legitimate at receipt. The previous request must still be fresh at that instant. A future timestamp, a repeated timestamp, a backwards clock or a missed 250 ms deadline still stops the session. The [native tests](test/test_guidance.cpp) exercise these cases with a controlled receive clock. The lockstep SIH fixture retains a fixed time per step. The standalone socket test does not run the ROS 2 transport or connect to a vehicle.

## Build on the Linux companion

The [deployment helper](../../app/DEPLOYMENT.md) can create a fresh pinned workspace. The node additionally checks the unversioned FailsafeFlags definition before registering. The [PX4 simulator test](../../sitl/README.md) uses this package's guidance header with a native uORB fixture. It does not compile or exercise this ROS 2 node, its message checks, the agent or the DDS endpoints.

Use a native Linux installation with a C++17 compiler supporting floating-point `from_chars`, ROS 2 Humble, colcon, git, rosdep initialized and the app dependencies installed. Set up the [PX4 ROS 2 link](https://docs.px4.io/v1.17/en/ros2/user_guide) with one PX4 v1.17.0, its uXRCE-DDS client and a compatible Micro XRCE-DDS agent. The controller also needs a separate MAVLink connection. Do not have the agent and MAVLink reader open the same serial device.

From the root of this checkout, using a new workspace outside the repository, run

```bash
export RAPTOR_ROOT="$PWD"
source /opt/ros/humble/setup.bash
mkdir -p "$HOME/raptor_ws/src"
cd "$HOME/raptor_ws"
git clone --branch release/1.17 https://github.com/PX4/px4_msgs.git src/px4_msgs
git -C src/px4_msgs checkout --detach 86d8239e962f6939e05c3737784f60c02fa884db
git clone --branch release/1.17 https://github.com/Auterion/px4-ros2-interface-lib.git src/px4-ros2-interface-lib
git -C src/px4-ros2-interface-lib checkout --detach b6d52ad120f68fbe82c9039f85e52c2a8d868083
ln -s "$RAPTOR_ROOT/ros2/raptor_px4" src/raptor_px4
rosdep update
rosdep install --from-paths src/px4_msgs src/px4-ros2-interface-lib/px4_ros2_cpp src/raptor_px4 --ignore-src -r -y
colcon build --packages-up-to raptor_px4 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select raptor_px4
colcon test-result --verbose
```

Keep the library's message compatibility check enabled. Verify that your board includes PX4 external mode support and publishes the [v1.17.0 DDS topics](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/dds_topics.yaml). PX4 builds that define `CONSTRAINED_FLASH` omit [external mode registration](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/ModeManagement.hpp). Use a dedicated ROS domain with one aircraft, the default root namespace and a trusted bridge. Setpoint messages have no system-ID field. Checking the incoming vehicle ID and endpoint counts cannot isolate multiple aircraft on a shared DDS bus.

### Isolated bridge test for 5.0

A separate Linux build used ROS 2 Humble from RoboStack, Python 3.11, EmPy 3.3.4 and the two pinned source revisions above. The message and interface packages used CMake unity builds. The bridge compiled and linked. Its colcon protocol and interlock test passed. The installed bridge rejected startup without a private socket. With the socket and no PX4 peer it returned `STOP no_unique_px4`. Network interface enumeration was blocked and Fast DDS reported no usable UDP interface. No live agent discovery, PX4 topic exchange or mode registration was demonstrated by this test.

To repeat only that missing-peer check, use a dedicated Linux test environment with no running agent, PX4 process, aircraft or other local participants in ROS domain 92. Source the installed workspace. Run from the Raptor Bench root.

```bash
python3 ros2/raptor_px4/test/check_isolated.py "$(ros2 pkg prefix raptor_px4)/lib/raptor_px4/raptor_px4_bridge"
```

The test uses localhost discovery and the installed Fast DDS middleware. It sends no guidance over the socket. Allow around 15 seconds for the peer timeout. An operational link needs a separate end-to-end DDS test.

## Start the panel

With the agent and aircraft link running, start the panel from the same sourced shell. For a new shell, first set `RAPTOR_ROOT` to the path to this checkout.

```bash
source /opt/ros/humble/setup.bash
source "$HOME/raptor_ws/install/setup.bash"
cd "$RAPTOR_ROOT"
printf '%s\n' "$(ros2 pkg prefix raptor_px4)/lib/raptor_px4/raptor_px4_bridge"
python3 app/integrated.py
```

Choose the printed executable path in **Choose installed PX4 bridge**. The app creates an inherited private socket. Running the executable through `ros2 run` alone cannot supply that connection.

PX4 assigns one of eight external slots. For reported navigation state `n` in 23–30, the external mode number is `n - 22`, the [RC flight-mode slot value](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/module.yaml) is `n + 77` and the MAVLink main/submode pair is `(4, n - 12)`. Verify the mapping with the aircraft disarmed. Keep a separate switch position assigned to a tested internal recovery mode.

### Pilot

Connect while disarmed. Launch under independent pilot or PX4 control. Prepare control in **Mission** or **Position** after takeoff. Wait for **READY** and PX4 mode availability, then select **RaptorBench** with the RC mode switch.

### Hand + belly

See [hand-launch detector and belly-landing requirements](../../app/FIELD_PLAN.md). This option uses PX4's fixed-wing launch detection and an independently surveyed landing patch. The app checks the hand-launch parameters and sends one mission start request. PX4 owns motor timing and the entire approach. The external mode cannot become active until the airborne survey handover. This profile requires no wheels or runway.

### Automatic runway

This option requires a configured runway aircraft with steerable wheels, calibrated airspeed, and a surveyed, uploaded mission and geofence. The five mission items are a runway-aligned takeoff, unlimited hold, landing-pattern marker, loiter to altitude and landing. Verify the return and landing geometry and the absence of rally points. [PX4's return selection](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/rtl.cpp) can choose an eligible rally point even with `RTL_TYPE=1`.

**Start · Arm and fly** authorizes the Python controller to send `MAV_CMD_MISSION_START` once the checks pass. That command can arm and begin the takeoff roll. PX4 [steers toward the takeoff coordinates](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/fw_mode_manager/FixedWingModeManager.cpp) until the takeoff altitude is exceeded. The controller checks the hold, streams guidance and requests RaptorBench mode only after **READY**. On a normal finish, Python requests Return and monitors landing and disarm over MAVLink after this bridge exits. A bridge failure cannot guarantee a return.

### Pilot takeover in either workflow

Switch to the tested internal mode and verify the actual PX4 mode. Do not rely on stick deflection alone. [PX4 v1.17.0 Commander](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp) limits that override path to rotary wing. Only an observed transition into the registered mode enables setpoint publication. A valid RC signal is mandatory. PX4 status identifies the selected mode but does not authenticate the command source. Exclude other mode commanders. Deactivation ends this session permanently. A new session requires a fresh process and disarmed registration.

## What crosses the bridge

The parent launches `raptor_px4_bridge FD SYSTEM_ID` with `pass_fds=(FD,)`. FD is a connected, bidirectional Unix `SOCK_SEQPACKET` endpoint. SYSTEM_ID is a decimal integer from 1 through 245. The host clock is Linux `CLOCK_MONOTONIC`. Each message is one ASCII datagram.

| Direction | Packet | Meaning |
| --- | --- | --- |
| Python to C++ | `RB1 seq monotonic_ns course_rad altitude_amsl_m eas_mps` | One fresh guidance solution, normally 10 Hz. Sequence begins at 1 and increments by exactly one. |
| C++ to Python | `PRIMING n f` | Registered and waiting for control inputs or remaining interlocks. |
| C++ to Python | `READY n 1` | At least one continuous second of fresh guidance, eligible for mode selection. |
| C++ to Python | `ACTIVE n 1` | PX4 reports this mode active. |
| C++ to Python | `STOP reason` | Terminal failure or deactivation. Best effort if the peer or middleware has failed. |

The bridge reports status every 100 ms. `n` is the assigned navigation state. `f=1` requires one advancing, recent PX4 `FailsafeFlags` source with `geofence_breached=false`. A stale, absent, invalid or breached report gives `0` during priming and inhibits control. This bit alone cannot demonstrate that the intended fence exists. The app independently checks the uploaded fence over MAVLink.

Both automatic profiles use the extended status protocol introduced for runway operation. The literal argument `runway` after SYSTEM_ID selects that protocol and adds a fourth field to each periodic reply. It does not configure takeoff or landing gear. The guidance and STOP formats stay unchanged. These observations require current RC, unique DDS endpoints, fence and mission health, a registered slot, matching actual and intended modes, and PX4 as the mode executor.

| Reply | Observation |
| --- | --- |
| `PRIMING n f WAIT` | Required evidence is incomplete or inconsistent. |
| `PRIMING n 1 GROUND` | Disarmed and positively landed with preflight passed in Manual, Altitude, Position or Stabilized. |
| `PRIMING n 1 MISSION` | Armed in Mission. The aircraft may still be on the ground. |
| `READY n 1 MISSION` | Airborne in Mission with a continuous prestream. PX4 sent a newer health report after the external-mode health reply with the mode's `mode_req_other` block cleared. |
| `ACTIVE n 1 SURVEY` | Armed and airborne in the assigned external mode. |

Wait for **GROUND** before authorizing a launch request. Withhold guidance until the aircraft is established at the mission hold. A mode command acknowledgement alone cannot enable setpoints. The C++ node waits for the matching PX4 vehicle status. No C++ mode-change request is sent.

The initial disarmed wait does not require guidance. After the first packet, the packet age and gaps must stay within 250 ms, including while waiting for the pilot. Guidance uses course in radians clockwise from true north in the interval [−π, π], altitude in metres AMSL and equivalent airspeed in m/s. Wire sanity bounds are −1000 to 20000 m and above 0 to 200 m/s. The app and PX4 must enforce the aircraft's much narrower tested operating envelope.

The node uses the library's versioned topic names. It requires a matching non-VTOL fixed wing with no PX4 failsafe, no calibration or failure detector fault, no other mode executor, valid flight status and an armed aircraft after takeoff. Interlocks require fresh vehicle status and fence flags within 1 s, airborne land detection within 1.5 s, and valid radio-source manual control within 300 ms. The two fixed-wing input topics must each have one publisher and one subscriber. Additional monitoring subscribers on those command topics will inhibit this mode.

While active, [the PX4 interface](https://github.com/Auterion/px4-ros2-interface-lib/blob/b6d52ad120f68fbe82c9039f85e52c2a8d868083/px4_ros2_cpp/src/control/setpoint_types/fixedwing/lateral_longitudinal.cpp) calls its setpoint update at about 30 Hz. The bridge invokes `updateWithAltitude(altitude_amsl, course, equivalent_airspeed)`. The lateral and longitudinal messages are separate publications without individual execution acknowledgements. Inspect actual PX4 telemetry and flight logs to assess tracking.

On a fault, publication stops and the failure latches. If still active, the bridge reports mode failure and briefly continues responding to PX4 health checks as unavailable. PX4 decides its fallback. A crash or broken DDS connection also requires the onboard external-mode watchdog. Neither closing the panel nor stopping setpoints guarantees a turn, landing, obstacle clearance or return. Verify mode-loss behavior, RC loss, vehicle-link loss, fence response and recovery trajectories for the configured aircraft.

## Test without ROS or hardware

From this package directory run

```bash
g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -O2 test/test_guidance.cpp -o /tmp/raptor_px4_test
/tmp/raptor_px4_test
```

The test uses Linux socket pairs and deterministic telemetry fixtures. It covers malformed packets, timeouts, sequence and timestamp errors, readiness, fence status, pilot override, disconnect and one-shot activation. It never opens a flight controller or DDS connection.

For cross-language tests from a full checkout, run `python3 test/test_channel.py`. They compile a temporary C++ peer and use the actual Python `Channel.spawn` to exercise both packet formats, prestream, activation and forced fence failure. All PX4 observations in those tests are fixtures.
