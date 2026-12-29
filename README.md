# Raptor Bench 4.5

Raptor Bench is a desktop research toolkit for observing birds from video, logging sightings, reviewing behaviour and planning fixed-wing surveys. This repository contains the 4.5 source, test suite and local guides.

## Start here

Use Python 3.10 or later with Tk. From the repository root, run

```sh
python3 Open_Raptor_Bench.pyw
```

Choose **Setup → Install desktop** for camera, calibration and planning tools or **Install full** to add YOLO and flight-log support. **Start here → Practice study** creates synthetic sightings without an aircraft or model. The two HTML guides can be opened locally in a browser.

- [Project guide](RaptorBench_Guide.html)
- [Capability review and interactive range comparison](RaptorBench_4_5_Capabilities.html)
- [Setup and source map](app/README.md)

## What is implemented

| Component | Capabilities | Main files |
| --- | --- | --- |
| [Vision](app/CAMERA_SETUP.md) | Local cameras and clips, user-supplied YOLO models and native labels, image tracking and calibrated stereo range estimates | [perception.py](app/perception.py), [stereo.py](app/stereo.py) |
| [Research](app/RESEARCH.md) | Continuous recording, sightings, behaviour annotations and report export | [field_recorder.py](app/field_recorder.py), [behaviour.py](app/behaviour.py), [study_report.py](app/study_report.py) |
| [Area search](app/AREA_SEARCH.md) | Survey generation from a fence and measured aircraft limits, mapped exclusions and experimental selection of a later loaded waypoint | [search_plan.py](app/search_plan.py), [diversion.py](app/diversion.py), [search_watch.py](app/search_watch.py) |
| [Scanner](app/SCANNER.md) | Optional Livox ROS 2 input, obstacle display, ground mapping, range checks and restrictions on diversions | [livox_input.py](app/livox_input.py), [livox_guard.py](app/livox_guard.py), [sensor_fit.py](app/sensor_fit.py) |
| [PX4 survey](app/SURVEY.md) | Supervised Mission and Return requests plus bounded airspeed adjustments on one approved straight leg | [survey_session.py](app/survey_session.py), [survey_link.py](app/survey_link.py), [survey_pace.py](app/survey_pace.py) |

## Scope of this release

Area search and PX4 survey are separate experimental control panels. They can send real MAVLink requests. Use only one controller interface at a time and keep propulsion disconnected for bench development. An app stop or disconnect can leave the aircraft following its last command.

Continuous Livox-only steering, automatic pursuit of a bird and a unified autonomous flight from launch to landing are unfinished. The 213 m example in the guides comes from one synthetic route and its waypoint checks. Real hardware, PX4 firmware and flight behaviour have not been validated. No trained weights, field recordings or site-specific configuration are included.

## Run the software checks

With the full Python dependencies installed in your environment, run the following from the repository root. The JavaScript exercise uses Node.js 18 or later.

```sh
cd app
python3 -m unittest discover -v
node test_exercise.js
```

The tests use synthetic observations, geometry, scripted devices and virtual serial links. Some tests depend on optional packages or POSIX pseudo-terminals.
