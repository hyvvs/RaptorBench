# Raptor Bench 4.5 camera station

Use this desktop app to observe a local camera feed or review an existing video. The station can record observations and flag a distance reading. It can passively read a physical PX4 board over USB. See PX4_USB.md. It cannot launch, navigate, avoid obstacles or move a camera.

## Check the wider stereo view

Use the optional **Forward warning (m)** field with a calibrated live stereo camera. It runs before detection and works without any model or aircraft. Leave it empty when reviewing a clip. Enable recording for the per-frame `forward.csv` check results. This value applies only to the current session. Enter it separately in the Live PX4 survey panel. The camera station itself sends no commands.

The measurement is depth along the camera axis. Sky, poor texture, occlusion and delays can leave the result unknown. Unseen hazards are possible even if all samples are beyond the threshold. See [the survey guide](SURVEY.md) for what the warning can and cannot block.

## New USB options

Choose **Camera + PX4 USB** from the main window. To record PX4 data, connect the board first, select its serial port and choose **Connect PX4**. For a recorded clip, leave the USB monitor disconnected. For a raw synchronized side-by-side pair, use **Camera setup → Calibrate stereo pair…**. See CALIBRATION.md and the included print patterns. A pre-rectified pair still uses the original flat format.

## For the field team

1. Open the station. Use camera number `0` for the first camera, try `1` for another device, or select **Open clip** for a short test video.
2. Use **Add model…** to register a trusted local YOLO detection or segmentation `.pt` file. Confirm that you trust its source. All embedded labels appear automatically, including any non-bird categories. If your team has already added the model, choose it under **Model**.
3. Pick one label under **Bird**. For example, a model with `golden_eagle` and `red_kite` lets you track just one of these categories. A model with only `bird` cannot distinguish the two. For a camera check without detection, choose **Preview only** and leave **Species classifier** empty.
4. Leave **Stereo calibration** blank unless you have the matching stereo rig. Use **Desired (m)** to compare the live range with your goal and **Minimum (m)** for a separate warning. Either field can be blank. If using both, keep the desired distance above the minimum.
5. Tick **Save video and CSV logs** if you want to record. Select **Start observation** and choose a destination folder if prompted. Check the box in the preview against the intended bird.
6. If the identity is lost or ambiguous, review the scene. **New track** starts a separate segment with the highest scoring tracked bird of the same selected label. This may be a different individual. To change the model, bird label or distances, select **Stop** first.

**Optional label review.** The app preserves spelling, capitalisation and underscores. Duplicate labels show their class numbers. A biologist can use **Edit labels… → Clear**, select the names for the study and choose **Save model**. The saved list stays on this computer for the current account. Use **Edit labels… → Select all → Save model** to restore the full list. Confirm individual sightings separately in `verified_species` after reviewing the footage.

**Unknown** means the station lacks enough evidence. A blank range does not imply clear space. **At or inside minimum** means the near end of the estimated interval reached your threshold. This check issues no manoeuvre and includes no braking allowance.

**Range − goal** is the measured distance minus the desired distance. A positive value means the observed gap is larger. A negative value means it is smaller. This comparison uses the central estimate. The minimum warning uses the nearer estimate, so a warning may appear even if the central estimate is above the threshold. Neither value can move the aircraft.

**Review after recording.** In the main window, choose **Flight review** and load the saved `observations.csv`. If you have a matching speed export from a completed flight and know the time alignment, you can add both. Otherwise leave the speed filename and time blank. The app will use any unverified HUD speeds recorded by the USB monitor. Select **Build flight review**. Choose a segment in the resulting page.

## For the technician

Use a desktop with Python 3.10 or later, Tk and a working camera driver. In a dedicated Python environment, open a terminal in this folder. The first command should open a small test window. If it fails, install the matching Tk component for your Python distribution.

```sh
python -m tkinter
python -m pip install numpy pillow opencv-python
python station.py
```

For detection and species suggestions, also install the optional packages in the same environment, then restart the station.

```sh
python -m pip install ultralytics lap
```

### Camera and models

| Input | What to check |
| --- | --- |
| Camera | The operating system exposes a local OpenCV video device. Test the actual resolution, delivered frame rate and driver under load. A proprietary drone feed may need a manufacturer adapter or capture device. |
| Clip | A local video that OpenCV can decode. Prefer constant frame rate and keep the original file. |
| Model | A trusted local Ultralytics detection or instance segmentation `.pt` file. The station uses its bounding boxes and the selected label. It ignores segmentation masks. |
| Species classifier | An optional separate trusted local Ultralytics classification `.pt` trained for your bird species. Requires the detector. It can suggest a species for a selected bird, without changing which detections are tracked. Check its labels and performance on independently annotated footage from this camera. |

Weights are not included. Model files can execute code when loaded. Use only verified local files. The analyser requests offline mode, disables automatic package installation and opts out of Ultralytics analytics. For sensitive field material, prepare dependencies before fieldwork, disconnect networking and use a local folder outside cloud sync.

The classifier requires three consecutive matching top predictions at least 0.25 seconds apart, each scoring at least 0.85. It skips crops smaller than 20 pixels on either side. Treat the label as a suggestion. The reported score is the mean of the three scores. Tracking IDs may swap during occlusion. A gap over one second can end a track, including a slow first inference.

### Optional stereo range

Use **one synchronized left-first side-by-side stream**. For raw data, use the generated profile to align both views. The flat format below requires already rectified images. Two independent webcam indices are unsupported. For a live input, the app requests twice the per-eye width and exactly the calibrated height. The preview shows the left view. Both images must have equal focal length in pixels, centred principal points and no residual horizontal offset. Lock zoom, resolution and image cropping to the calibrated settings.

For previously rectified input only, supply a UTF-8 JSON object with exactly these keys. These illustrative numbers show the file format only. Obtain actual values from calibration and validation of your own rig.

```json
{
  "width": 1280,
  "height": 720,
  "focal_px": 1100.0,
  "baseline_m": 0.30,
  "min_disparity_px": 2,
  "max_disparity_px": 96,
  "error_px": 1.0,
  "rectified": true,
  "synchronized": true,
  "layout": "left_right"
}
```

Width and height describe each eye. Baseline is the separation between optical centres in metres. Disparity limits are positive integer shifts in pixels. Set the error bound from measured residuals. The matcher applies a half-pixel floor. The flags describe the input and cannot synchronize or rectify images.

Validate using textured, inanimate targets at independently measured distances and speeds across the field of view. Check missed matches, false matches and processing time. The station needs a tracked box at least 27 × 27 pixels and several consistent matches including the centre. It reports distance to matched features. Background texture can produce a false result. The interval covers assumed pixel error only. Calibration drift, mismatches and time skew can invalidate it.

## Reviewing the record

Each saved session gets a new observation folder. Keep all three files together.

- **capture.avi** contains processed input frames without overlays or audio. A stereo recording retains both views. MJPEG requires even dimensions.
- **timestamps.csv** logs frame times, dimensions and nominal frame rate. Live timing uses the host clock after each camera read. Clip timing uses the frame index divided by nominal frame rate.
- **observations.csv** records the detector filename, file fingerprint, selected class number and label separately from any classifier suggestion. The selected label describes the filter even in frames with no sighting. The log also contains the segment, track, image motion, optional range and distance check. Enter your reviewed identification in `verified_species` and time-linked observations in `behaviour_notes` after closing the session.

Image velocity is measured in pixels per second, positive right and down. Camera motion affects it. Slow inference can reduce capture rate, while the AVI plays at its nominal rate. Use logged times when measuring behaviour durations. The processing display excludes exposure, camera buffering and display lag.

[Python Tk setup](https://docs.python.org/3/library/tkinter.html) · [Ultralytics tracking](https://docs.ultralytics.com/modes/track/) · [Classifier outputs](https://docs.ultralytics.com/tasks/classify/) · [Stereo geometry](https://doc.rc-visard.com/latest/en/stereo_general.html)

## Repeat sessions

After checking a working camera, use **Camera setup → Save camera setup as…**. This saves the camera number, chosen model and bird label, optional classifier and calibration paths, and both optional distances in a new local JSON file. File paths may include a username. Keep the setup file private. It contains no images and does not turn on recording. Use **Camera setup → Open trusted setup…** to restore it. Check the device number and select recording explicitly for each session.

The detector must still be in the local model list. If the file has been moved or replaced, use **Add model…** with the trusted file, choose the bird again and save a new setup. The station checks that the file and its label still match before opening the camera.

With a consistent identity and usable stereo data, **Separation trend** compares near and far estimates over a recent window of up to 1.5 seconds. At least three samples spanning 0.5 seconds are needed. The trend resets on an identity change, a missing range or a gap longer than 0.6 seconds. Overlapping endpoint intervals give an inconclusive result. A negative rate means the measured gap is closing. This relative range rate includes motion of the observer, so it cannot tell you the bird’s true airspeed.
