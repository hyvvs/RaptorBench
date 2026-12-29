# Raptor Bench 4.6 · Experimental integration

**[Integrated survey setup and source map](app/INTEGRATED.md)** · **[PX4 ROS 2 bridge](ros2/raptor_px4/README.md)**

Open **Map & aircraft → Integrated survey** for the new controller. It connects a selected YOLO bird label and stereo range to local search, following, speed adjustment and Livox-based turn selection within a QGroundControl fence. No survey waypoints are required. Choose both observation distances in the interface. The pilot manages launch, selects the mode once and can switch out by RC.

This branch contains real PX4 fixed-wing command code. It is an unvalidated prototype. Build and verify the ROS 2 node, aircraft response, recovery, timing and sensor coverage before considering field use. No aircraft parameters, trained model or site data are bundled. Missing scan evidence can prevent guidance even in open sky.

## Start here

Use Python 3.10 or later with Tk. From the repository root, run

```sh
python3 Open_Raptor_Bench.pyw
```

Choose **Setup → Install desktop** for camera, calibration and planning tools or **Install full** to add YOLO and flight-log support. **Start here → Practice study** creates synthetic sightings without an aircraft or model. The two local HTML guides describe the earlier 4.5 panels.

- [Project guide](RaptorBench_Guide.html)
- [Capability review and interactive range comparison](RaptorBench_4_5_Capabilities.html)
- [Setup and source map](app/README.md)

## What is implemented

| Component | Capabilities | Main files |
| --- | --- | --- |
| [Integrated survey](app/INTEGRATED.md) | Combined camera, telemetry, geofence, local path planning and live PX4 mode | [integrated_session.py](app/integrated_session.py), [local_guidance.py](app/local_guidance.py), [bridge.cpp](ros2/raptor_px4/src/bridge.cpp) |
| [Vision](app/CAMERA_SETUP.md) | Local cameras and clips, user-supplied YOLO models and native labels, image tracking and calibrated stereo range estimates | [perception.py](app/perception.py), [stereo.py](app/stereo.py) |
| [Research](app/RESEARCH.md) | Continuous recording, sightings, behaviour annotations and report export | [field_recorder.py](app/field_recorder.py), [behaviour.py](app/behaviour.py), [study_report.py](app/study_report.py) |
| [Area search](app/AREA_SEARCH.md) | Survey generation from a fence and measured aircraft limits, mapped exclusions and experimental selection of a later loaded waypoint | [search_plan.py](app/search_plan.py), [diversion.py](app/diversion.py), [search_watch.py](app/search_watch.py) |
| [Scanner](app/SCANNER.md) | Optional Livox ROS 2 input, obstacle display, ground mapping, range checks and restrictions on diversions | [livox_input.py](app/livox_input.py), [livox_guard.py](app/livox_guard.py), [sensor_fit.py](app/sensor_fit.py) |
| [PX4 survey](app/SURVEY.md) | Supervised Mission and Return requests plus bounded airspeed adjustments on one approved straight leg | [survey_session.py](app/survey_session.py), [survey_link.py](app/survey_link.py), [survey_pace.py](app/survey_pace.py) |

## Earlier flight panels

**Area search** and **PX4 survey** remain separate experimental panels. Their waypoint and straight-leg checks are unchanged in purpose. The 213 m example belongs to a particular 4.5 mission. Integrated survey checks shorter paths on each new sweep. Use one controller at a time, with propulsion disconnected for bench work. Stopping the app can leave the aircraft flying.

## Run the software checks

With the full Python dependencies installed in your environment, run the following from the repository root. The JavaScript exercise uses Node.js 18 or later.

```sh
cd app
python3 -m unittest discover -v
node test_exercise.js
```

The tests use synthetic observations, geometry, scripted devices and virtual serial links. Some tests depend on optional packages or POSIX pseudo-terminals.

On Linux with a C++17 compiler, run the standalone bridge tests from the repository root.

```sh
cd ros2/raptor_px4
g++ -std=c++17 -Wall -Wextra -Werror test/test_guidance.cpp -o /tmp/raptor_bridge_test
/tmp/raptor_bridge_test
python3 test/test_channel.py
```

These check the interlocks and the Python-to-C++ socket. The ROS node requires the separate [colcon build](ros2/raptor_px4/README.md).
