# Connect a real controller on a desk

This document covers the camera monitor and diagnostic only. The separate [Live PX4 survey](SURVEY.md) panel sends real flight requests.

## Two-way firmware check

Open PX4 speeds → Check PX4 firmware over USB. Use one disarmed board on USB power alone with propulsion and servos disconnected. Close the camera monitor and any other serial apps first. Select its port and click Request firmware version. The separate tool sends one MAVLink diagnostic request after two disarmed heartbeats. It requires both an acknowledgement and firmware response from the selected controller. No automatic retries or flight commands. Tested with a virtual serial port only.

The Camera + PX4 USB monitor listens to a controller over a local USB serial connection. It can show a PX4 heartbeat and the controller's reported tilt and speeds. It can associate these with camera observations on the same laptop. The camera monitor sends **no MAVLink bytes**. It cannot change parameters, arm, guide, avoid obstacles or follow a subject in flight. USB communication is optional and disabled until you choose a port and connect.

## First check without a camera or a model

1. Use a board running PX4 with USB MAVLink streaming enabled. Use a USB **data** cable. Keep the board separate from the airframe with no flight battery, motor controller, servos, motor or propeller connected.
2. Open **Camera + PX4 USB**. Look at the port list before plugging in the board. Plug it in, allow it to finish booting and choose **Refresh ports**. Select the new device. A Windows port might look like COM5. Choose the board you physically connected. The program does not probe every device.
3. Choose **Connect PX4**. Look for a PX4 number and **Disarmed**. If the board reports **ARMED**, stop the test. Do not connect any propulsion equipment.
4. If the attitude numbers appear, gently tilt the board on the desk. Roll or pitch should change. Stop moving it and check that the readings settle. The axes reflect the firmware orientation. Missing messages appear as dashes.
5. Choose **Disconnect**. Verify that old numbers disappear. This test needs neither GPS nor an airspeed sensor.

## Record a camera session

Connect PX4 first. Select a live camera number and try **Preview only**. A mono camera can test capture but cannot measure distance. To review a tracked bird choose a trusted local model and an actual label from that model. Use **Stereo calibration** for a matching stereo setup. Enter your own optional comparison distance and minimum. Choose **Save video and CSV logs**, then **Start observation**. Select **Stop** before switching the source, connecting a different board or loading an older clip. You can always disconnect the USB monitor during a session.

Open the new session's `observations.csv` in **Flight review**. Leave the external speed path and clock blank. The review shows any fresh HUD speeds recorded during tracking. The CSV still includes PX4 status and tilt for preview-only frames. Flight review requires a tracked segment. If you also supply a separately synchronized speed export from a completed ULog, it takes precedence for the whole report. Missing speeds stay blank.

A raw video file contains no USB readings. Keep the CSV beside it. The station never adds live controller readings to a saved video being replayed.

## What the readings mean

| Field | How to interpret it |
| --- | --- |
| px4_link | Receiving requires a recent PX4 autopilot heartbeat. A port that opened successfully may still have no data. |
| px4_system_id and px4_armed | The sender ID and armed flag reported in the autopilot heartbeat. They are informational and cannot certify a safe state. |
| px4_roll_deg and px4_pitch_deg | Board attitude reported in degrees. Unusable or stale angles are omitted. |
| px4_hud_ground_mps and px4_hud_air_mps | Raw VFR_HUD reports in metres per second. Zero can be a placeholder. No sensor is verified by these fields. They are neither bird speed nor a validated flight reference. |
| px4_*_age_ms | Elapsed laptop time since that message arrived, measured at camera read completion. This does not measure sensor freshness or synchronize exposures. |

The computer collects the latest reading received no later than frame receipt, before running detection. It does not use a newer reading that arrived during processing. Attitude values expire after 0.5 s, speed after 1 s and heartbeat after 3 s. These are display choices. A serial error removes current readings. Conflicting PX4 sender IDs invalidate the session. Reconnect manually to a single controller. Only the listed telemetry fields are saved. GPS coordinates, raw MAVLink and serial device names are omitted. Video can still reveal locations.

## Troubleshooting

- **No new port**. Check the USB data cable, OS device driver, port permissions and board firmware. A bootloader or Betaflight board will not supply the required PX4 stream.
- **Port busy**. Close QGroundControl or other serial tools before opening the same device here. Use only one reader.
- **Listening with no heartbeat**. Confirm that the firmware streams MAVLink over USB. Check the documentation for your PX4 version. USB auto-detect on some versions waits for incoming data. A passive reader will not initiate that exchange. The app never changes the controller's USB settings. Check the firmware and USB profile separately with the board supplier if needed.
- **Connected, but no speed or attitude**. Only messages already being streamed can appear. A desk test can be successful without a speed reading. Do not interpret blanks as zero. Check the channel in the supplier’s tools with Raptor Bench disconnected.
- **USB package missing**. In the same Python environment run `python -m pip install -r requirements-px4.txt` and restart. For a terminal-only link check use `python px4_monitor.py`.
- **Multiple PX4 IDs**. Disconnect the receiver, isolate one physical board and restart the test. Do not use any forwarded or multiplexed sources.

## References

[PX4 serial configuration](https://docs.px4.io/main/en/peripherals/serial_configuration) · [PX4 USB options](https://docs.px4.io/main/en/advanced_config/parameter_reference#SYS_USB_AUTO) · [MAVLink heartbeat](https://mavlink.io/en/messages/minimal.html#HEARTBEAT) · [ATTITUDE](https://mavlink.io/en/messages/common.html#ATTITUDE) · [VFR_HUD](https://mavlink.io/en/messages/common.html#VFR_HUD)
