# Companion computer installation check

Open **Equipment → Deployment check** to inspect this computer. The report works without an aircraft or a running ROS node. Choose **Check saved station…** to review a trusted local profile as well. Choose **Check host** to refresh the computer-only view. A scriptable version runs from the repository root.

```bash
python3 app/deployment_check.py --text
python3 app/deployment_check.py --station "/path/to/station.json" --json
```

The command exits with 1 for missing prerequisites and 0 when there are no missing items. Review entries remain for items such as a separate DDS agent, a headless display or an omitted station. Every entry states exactly what was checked.

| Area | Check | Still requires verification |
| --- | --- | --- |
| Operating system | Linux socket support, interpreter and display environment | Tk rendering, desktop access and startup on the selected computer |
| Dependencies | Python module discovery and installed ROS package markers in the active overlay | Successful imports, shared libraries, matching message definitions, driver firmware and live delivery |
| PX4 bridge | Installed path, executable access and ELF identity for x86-64 or ARM64 | Successful compile, dynamic linking, registration, command acceptance and actual hardware behaviour |
| Optional station | Saved fingerprints, detector file hash, stereo calibration and local launch and recovery geometry when configured | Detector performance, current onboard mission, fence and parameters |
| Optional devices | Character-device and access flags for the MAVLink port and the expected Linux camera node | Correct physical devices, exclusive access, capture resolution, rates and timing |
| Optional storage | Directory access and available free space | Sustained write throughput and space for an entire study |

The report never opens camera or serial devices, starts ROS, runs the bridge, or loads model weights for inference. It checks files referenced by a station, so only open profiles from a trusted source. Neither the GUI nor the JSON grants permission to start a mission.

## Prepare a bridge build

The [bridge guide](../ros2/raptor_px4/README.md) lists the manual build and connection steps. The helper below uses the same pinned PX4 messages and C++ interface revisions. Start in a clean shell with Linux, ROS 2 Humble in **/opt/ros/humble**, initialized rosdep, Git, C++17, CMake and colcon. Choose a new workspace outside the repository. The command needs network access to the two public dependencies.

```bash
bash app/build_bridge.sh "$HOME/raptor_ws"
```

The default checks installed dependencies. To let rosdep update its index and request any missing system packages, choose **--install-deps** on the initial invocation. Existing workspace paths are refused. A failed build leaves its workspace available for diagnosis and manual continuation. The helper installs no PX4 firmware, Livox driver, Python packages or operating system image. It starts no nodes.

The helper links this checkout's bridge source, builds the target and runs the package tests. When successful, open a fresh shell and activate the overlays.

```bash
source /opt/ros/humble/setup.bash
source "$HOME/raptor_ws/install/setup.bash"
# Source your separate Livox ROS Driver 2 workspace in this shell as well.
python3 app/deployment_check.py --text
```

The [integrated workflow](INTEGRATED.md) lists required Python imports, Livox settings and hardware checks. Confirm the ROS 2, Python, driver and application environments are compatible before testing devices. A successful local installation check says nothing about airborne reliability.
