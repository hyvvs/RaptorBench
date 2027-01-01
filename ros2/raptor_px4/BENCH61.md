# Companion link checks before hardware testing

The [six new fault tests](test/test_bridge61.py) exercise the real Python [Channel](../../app/px4_bridge.py) and the existing [C++ peer](test/channel_peer.cpp) over a private Unix socket. The peer uses [the production guidance protocol](src/guidance.hpp) with simulated vehicle status. No flight controller or radio is connected. The test binary never starts ROS, arms a vehicle or publishes a flight command.

## Run locally

From the repository root on Linux with Python 3 and a C++17 compiler, run the following command. Python builds the temporary test peer. It also runs the two existing normal handover tests.

```bash
python3 -m unittest discover -s ros2/raptor_px4/test -v
```

For only the fault cases, run `python3 ros2/raptor_px4/test/test_bridge61.py -v`. The real application deadlines apply to these tests. A heavily loaded companion can miss a deadline. Record unexpected timing failures and assess the host load before interpreting them.

## What the tests require

In every case the next attempt to send guidance must fail, the sequence counter must stop advancing and later attempts must retain the original failure. The tests verify the reason, so an unrelated failure cannot satisfy the expected check.

| Fault injected into the local test | Required observation |
| --- | --- |
| Drop one complete update in the automatic ACTIVE phase | The C++ peer rejects the next sequence. Python receives `STOP sequence_error`. |
| Close the sending half of the pilot-mode socket while ACTIVE | The receiving half still gets `STOP controller_disconnected`. |
| Backdate an automatic priming update | The peer returns `STOP timestamp_error` before activation. |
| Pad a priming datagram beyond the receiver's buffer | The peer returns `STOP bad_packet` before activation. |
| Leave the Python producer idle after its first accepted send | The peer independently queues `STOP guidance_timeout`. Python checks its own deadline before consuming queued status. |
| Terminate the test peer during automatic ACTIVE operation | Python detects end of stream even without a final STOP message. |

The existing peer reserves exit code 0 for its scripted fence test. An injected earlier protocol fault must produce exit code 1 and the expected STOP packet. The process termination case checks a signal exit instead. The Python failure latch prohibits further transmissions in that session. None of these observations tells us which recovery action a real autopilot would take.

## Remaining integration work

| Stage | Required evidence before crediting that stage |
| --- | --- |
| ROS 2 build and compatibility | Record the source pins, compiler, middleware and clean build output from the [bridge guide](README.md). Exercise message compatibility, including FailsafeFlags. Keep the missing-peer result separate from successful discovery. |
| Isolated PX4 simulator with the actual ROS node and agent | Confirm one vehicle and one expected set of endpoints. Save time-aligned Python requests, bridge status and PX4 logs. Check registered slot, airborne handover and actual lateral and longitudinal setpoint reception. The existing native SIH adapter bypasses this ROS path. |
| Middleware fault trials in isolation | Exercise lost discovery, duplicate endpoints, interrupted agent, delayed status, stale fence flags, radio loss, mode change and companion restart. Show when publication ends, what PX4 actually does next and whether stale data or a reconnected peer can resume the former session. Keep failed attempts. |
| Restrained, propulsion-disabled hardware bench | Repeat the end-to-end checks with the selected board, firmware, receiver, sensor streams, computer and actual transport links. Verify independent mode takeover and record both link timing and actuator outputs under simultaneous inference, scanner and recording load. |
| Aircraft validation | Resolve the separate [airframe, launch, recovery, calibration and field evidence checklist](../../FIELD_VALIDATION.md). A local socket test cannot establish physical clearance, achieved separation, control authority or landing performance. |

For every future trial, retain the configuration, expected outcome, observed mode sequence, fault time, final accepted input time, first fallback indication and any missing evidence. A STOP message without a corresponding flight-controller log leaves the downstream response unverified.
