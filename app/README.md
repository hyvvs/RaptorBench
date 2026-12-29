> **4.8 experimental** · For the new aircraft controller see [Integrated survey](INTEGRATED.md). The 4.5 panels below remain available separately.

# Raptor Bench 4.5

## Scanner decision

Open **Map & aircraft → Area search → Scanner check**. Read [SCANNER.md](SCANNER.md) for the sensor, setup and tests. The Mid-360L is a bench candidate. It can supply real returns to the monitor, map a stationary obstacle from the ground and block unsuitable diversions. Its limited range and missing coverage rule it out as the only scanner for the example mission. The existing PX4 diversion prototype still needs a separately validated primary scan. General live avoidance is unfinished.

## Search without drawing a route

Open **Map & aircraft → Area search**. Read [AREA_SEARCH.md](AREA_SEARCH.md) before using any device. In version 4.5 this panel builds a QGroundControl mission from a fence, home and aircraft limits. Its independent camera recorder searches for your selected label. The optional scanner interface can select a later survey waypoint when an obstacle blocks a leg. It needs a compatible independent 360° volume scanner with a validated MAVLink output. All new functions are bench prototypes. Do not rely on them to keep a plane inside a boundary or clear an obstacle.

**Area search** and **PX4 survey** are separate. The older PX4 survey panel retains its existing launch, speed and Return requests. Its stereo warning never changes waypoints. Use only one controller interface at a time. The new Area search panel cannot arm, launch or follow the bird. Use QGroundControl to independently review and load the generated mission and fence.

## First visit

Open **RaptorBench_Guide.html** at the top of the extracted folder for the project map. Launch **Open_Raptor_Bench.pyw** beside it with Python 3.10+ and Tk. **Setup → Install desktop** creates a local Python environment and installs the tools for practice, stereo, maps and the PX4 interface. **Install full** adds YOLO and flight log import. Opening the launcher sends nothing to an aircraft.

**Start here → Practice study** creates two synthetic sightings. With video support installed, press Play to review each shape. Type a behaviour and press Save. Open **Record & review → Study report** and pick the new observations.behaviour.csv to create a printable summary. The Journal and Study report can also run without video libraries. See [RESEARCH.md](RESEARCH.md).

**Version 4.3** adds a continuous camera-only recorder, behaviour journal, printable study summary, separate map sampling lines, and additional command checks. New Mission and airspeed requests from the live panel require a verified study area and affirmative controller fence status. Legacy exclusion JSON supports review and recording only. The new safeguards are experimental. A flight team must validate them with the actual PX4 version, aircraft and sensors.

## Study area

**Study area…** opens a local QGroundControl fence without a mission or camera. Draw an inclusion circle or polygon in QGroundControl and save the plan. You can preview it, check exclusions, compare the local geometry with PX4 and monitor the reported position. See [STUDY_AREA.md](STUDY_AREA.md). QGroundControl handles uploading the actual fence. Raptor Bench does not install or enforce a boundary.

The **Live PX4 survey…** panel requires a verified plan for boundary checks on an existing survey mission. It still cannot steer after a bird or choose an evasive turn.

## Forward view

**Forward warning (m)** checks the wider stereo image for nearby surfaces even when the bird disappears. The camera station can test it with a live stereo camera alone. The live survey requires the warning distance and blocks new Mission or speed requests if the view is uncertain, stale or near a surface. A blank sky can keep it blocked. A new approval is needed after a warning. The plane can keep flying its route at its previous speed. The check cannot make the aircraft turn or avoid obstacles.

## Live PX4 survey

**Experimental software with real flight commands.** Open [SURVEY.md](SURVEY.md) first. The desktop launcher now has a **Live PX4 survey…** button. That separate panel can request a pilot-approved stored mission beginning with Takeoff, apply bounded airspeed changes from live stereo observations during one straight survey leg, and request PX4 Return. PX4 controls the flight path. A pilot arms independently and approves each stage. The panel cannot turn after a bird, avoid unexpected obstacles or enforce separation. It has not been validated on aircraft or PX4 firmware. Keep propulsion disconnected for development.

## Two-way firmware check

Open PX4 speeds → Check PX4 firmware over USB. Use one disarmed board on USB power alone with propulsion and servos disconnected. Close the camera monitor and any other serial apps first. Select its port and click Request firmware version. The separate tool sends one MAVLink diagnostic request after two disarmed heartbeats. It requires both an acknowledgement and firmware response from the selected controller. No automatic retries or flight commands. Tested with a virtual serial port only.

**Open the camera and range guide in the launcher** in a browser to try the example menus and see what the instruments mean. The desktop app uses your own trusted models and recordings. The separate **Camera + PX4 USB** monitor remains read-only.

## Start on a desk

For a first hardware check, use a computer you already have. The camera and controller can be tested independently. Use the top-level **RaptorBench_Guide.html** for the opening guide, **PX4_USB.md** for the physical USB check and **CALIBRATION.md** for the stereo setup. Start the camera station without a model to test the connection. No propeller or flight battery is required.

The following earlier bench estimates are for planning only. Prices and availability have not been rechecked for this release.

| Component | Pick for the first tests |
| --- | --- |
| Controller | [Holybro Kakute H743-Wing](https://holybro.com/products/kakute-h743-wing), SKU 11063, listed at US $105. Allow for [PX4 bootloader and firmware installation](https://docs.px4.io/main/en/flight_controller/kakuteh7-wing). Check before ordering. |
| Easier option | [Holybro Pixhawk 6C Mini Model A revision](https://holybro.com/products/pixhawk-6c-mini?variant=44511517540541), SKU 11088, board only, US $179. [Holybro says it ships with PX4](https://docs.holybro.com/autopilot/pixhawk-6c-mini/supported-firmware). Buy one controller only. |
| USB camera | [Waveshare OS02G10 Stereo USB Camera (A)](https://www.waveshare.com/product/ai/cameras/ai-usb-cameras/os02g10-stereo-usb-camera-a.htm), 62 mm nominal separation, listed at US $56.99. Test the actual resolution, capture order and alignment. No guarantee of range performance on moving birds. |
| Computer | Existing laptop. Defer a separate onboard computer until the model's processing cost and the available payload are known. |

The two electronics combinations total US $161.99 or $235.99 at the listed prices. Both assume an existing computer. Prices exclude taxes, shipping, USB data cables, printing, mounting, power, setup and the aircraft. A seller may charge for firmware installation. These are bench selections only. The physical units have not been tested with the application.

## Choose the right tool

| What you want to do | Open | What changes |
| --- | --- | --- |
| Review a stored survey and request flight mode or airspeed | **Live PX4 survey…** | Experimental two-way MAVLink panel. Read SURVEY.md before connecting. |
| See live controller tilt and reported speed | **Camera + PX4 USB** | A manually selected PX4 serial input, read only. |
| Check a budget stereo camera | **Camera setup → Calibrate stereo pair…**, then **Test a distance → USB stereo** | Calibration profile and an independent range error report. |
| Experiment with automatic speed changes and obstacles | **Flight_lab.html** or **Flight demo** | Only the plane on the fictional map moves. |
| See the report without installing anything | **Example_review.html** | Two synthetic sightings and mock flight instruments. |
| Find a chosen model label and compare range with a goal | **Camera + PX4 USB** | A box in the video, a difference in metres and a separate minimum warning when stereo is available. |
| Compare sightings with a completed flight | **Flight review** | A local chart of the selected segment and an aligned CSV. |
| Keep a bird in the frame during review | **Follow clip** | A new, silent, cropped MP4 for one continuous sighting. |

The offline exercise has no aircraft link. Do not rely on this software for piloting or collision avoidance. The flight exercise starts in level flight and is independent of PX4. Its two routes are drawn in advance. It tests a map of circles for clearance and changes pace along a route. The model omits wind, climb, bank dynamics, camera geometry and sensor delay. The speed limits and all example distances are fictional. They are neither airframe settings nor wildlife recommendations. A route can be clear and still miss the requested distance. End of trial means the calculation ends there. A real aircraft would need to keep flying.

[PX4 Follow-Me](https://docs.px4.io/main/en/flight_modes_mc/follow_me) is for multicopter flight with a broadcasting subject and has no built-in obstacle avoidance. [PX4 Collision Prevention](https://docs.px4.io/main/en/computer_vision/collision_prevention) also describes multicopter operation. Neither is an integrated vision follower for this fixed wing. [US Fish and Wildlife Service](https://www.fws.gov/story/keeping-wildlife-safe-drones) reports no known safe drone viewing distance for eagles. The examples here do not establish that any field operation is appropriate.

## For the field team

1. Open **Record & review → Review & calibration** after the one-time setup. Stay in **Review recording** to review all matching birds in a saved video, or choose **Camera + PX4 USB** to see a single tracked bird in a clip or on a supported local camera.
2. Select **Add model…** and choose a trusted local Ultralytics detection or instance segmentation `.pt` file. A model file can execute code. Confirm that you trust its source. The app adds the model and lists its labels automatically. No label approval is required.
3. Choose **Model**, then **Bird**. The menu preserves the model’s spelling, capitalisation and underscores, such as `golden_eagle` or `Aquila chrysaetos`. Duplicate names have a class number beside them. A single available label is selected automatically. A model with only `bird` cannot offer individual species.
4. For a saved recording, choose the file and results folder, then **Review recording**. For the camera station, choose a local input and **Start observation**. Select **Stop** before switching labels or models. See **CAMERA_SETUP.md** for saving camera settings, optional distance alerts and input requirements.

**Optional review by a biologist.** The app uses the model’s own labels without checking a built-in species list. A mixed model may include non-bird categories. To show only the labels needed for a study, choose **Edit labels… → Clear**, click each name to keep and choose **Save model**. To restore the full list, choose **Edit labels… → Select all → Save model**. Previously saved selections remain available under the same computer account.

The selected label tells the tracker what to look for. Two different eagles of the same species can both match. Check each observation against the footage before entering a species in `verified_species`.

A separate **Classifier** is optional. It can suggest a species from a cropped image. A classifier by itself cannot find a bird in a scene. Its suggestions never change the selected tracking class. Leave this field blank to use only your new detection or segmentation model.

## Using the new controls

**Desired (m)** is your comparison distance. The live display and the new log columns `desired_m` and `gap_minus_goal_m` show the goal and measured range minus goal. For example, a reading of +3 means the estimated range is three metres farther than requested. **Minimum (m)** is an independent optional alert. The station uses the near estimate for alerts, including in its flight review. ZED recording review has only a central range for this comparison. Pixel percentiles are not safety bounds. If the detector loses the bird or depth fails, the new difference stays blank. Both inputs start blank. Existing saved camera profiles still open.

### Review a track against a flight

1. Use **Review recording** with a chosen model and label. **Flight review** receives the resulting `birds.csv`. For a camera station session instead, select the saved `observations.csv` in that tab. Use complete, unedited files with the original model fingerprint. Save separate sessions for different models.
2. If you have a completed PX4 ULog, **PX4 speeds** can export `speeds.csv`. Camera time and PX4 boot time come from different clocks. To use speed data you must identify the same event on both clocks. For example, if it occurs at video time 8.00 s and PX4 time 123.50 s since boot, enter 115.50 s in **Boot time at camera start**. Do not line up the first rows by guesswork. Leave the two speed inputs empty when unsure.
3. Choose **Build flight review**. Open `Flight_review.html` in the output folder if it does not open automatically. Choose a segment, play or scrub through its frames and apply any comparison goal. The page displays any ground and air speeds available. USB HUD readings are unverified. A separately aligned ULog provides the calibrated airspeed column when available and replaces the USB stream entirely. `aligned.csv` keeps the clock offset, the signed timing differences and the full precision readings. Positive skew means the flight sample came later. A label can describe more than one bird. The segment number refers to one continuous tracker ID in this file, not a biological identity.
4. **Simulate** uses the selected segment’s detection times and availability of stereo measurements to start and end a virtual trial. After a second of virtual search it replays the segment from its first sighting. It requires three distinct sightings with depth. A missing depth, late sample, end of track or simulated fault ends the exercise. An ordinary MP4 can be tracked and cropped but supplies no metric range. Use **Flight demo** for the separate synthetic scenarios. The trial uses its own fictional distances and bird motion, and its values never overwrite observations.

With an explicitly aligned ULog the review accepts a single PX4 instance per topic, matches the nearest sample within 100 ms independently per stream and leaves unmatched or missing readings blank. Exact ties favour the earlier sample. No extrapolation, interpolation or bridging of flagged gaps or intervals over one second. A publication-only airspeed is flagged. This analysis assumes a constant clock offset. It cannot correct unknown latency, clock drift or exposure timing. A bad alignment can associate unrelated events. Reports limit input to 250,000 tracked detections to bound memory use. No routes, locations or original video are embedded. Treat species, model names, dates, logs and images as sensitive.

### Export one sighting

After **Review recording**, use **Follow clip** for the original constant-frame-rate MP4 or AVI. Choose the segment number in the report or `check_ids.csv`. Leave `birds.csv` beside its `summary.json`. This version fingerprints new MP4 and AVI sources and verifies them on export. Older summaries without a source fingerprint require a manual check against the original. The crop follows one continuous segment, uses the same frame rate, and never fills in an occlusion. Keep the original framing for behavioural interpretation. The output is a separate silent `follow.mp4`. OpenCV must support MPEG-4 output. The exporter can also use FFmpeg and ffprobe when OpenCV is absent.

## Manual setup inside the app folder

Use this alternative only if you prefer to manage your Python environment yourself. The home window handles installation from the Setup tab.

For camera preview, USB monitoring, calibration and the independent tape-measure check, the lighter installation is sufficient. Extract the complete ZIP first and run these commands inside the folder with Python 3.10+ and Tk.

```sh
python -m pip install -r requirements-bench.txt
python home.py
```

For YOLO and completed ULog imports, install the full package below.

Use Python 3.10 or later with Tk on a desktop. Extract the entire folder first. Install the packages in a dedicated Python environment and run the following in that folder. Installation requires access to the package repositories.

```sh
python -m pip install -r requirements.txt
python home.py
```

For repeat use, create a shortcut that launches **home.py** with that same Python interpreter. On Windows, **Open_Raptor_Bench.pyw** can be double-clicked if Python is associated with .pyw files and the packages are in that interpreter or a local .venv folder. The camera station also opens directly with `python station.py`. The app does not download weights.

On Jetson, choose NVIDIA's PyTorch and CUDA builds compatible with the installed JetPack release. Check the image-processing stack on the development bench first. The generic desktop packages do not provision a Jetson.

For ZED files or live ZED board tests, install the [ZED SDK](https://www.stereolabs.com/developers/release) and [matching Python API](https://docs.stereolabs.com/docs/development/python/install). Configure its neural depth module before field use. Ensure the NVIDIA device, SDK, Python, NumPy, CUDA and driver versions are compatible. No field videos, calibration data, model weights, hardware drivers or aircraft parameters are included.

For sensitive material use a local folder outside cloud sync. Prepare third-party software beforehand and disconnect networking as appropriate. The survey reads the onboard mission and streamed aircraft position locally and displays coordinates. Other analysis tools do not require GPS. Raptor Bench has no cloud upload step. Third-party software has its own installation and initialization procedures. Treat raw footage and ULogs as sensitive. Save only reviewed results for sharing.

## What is saved

Both windows share a local list under `~/.raptor_bench/models` for the current computer account. It contains paths, model fingerprints, original labels and the class numbers shown in the menu. Keep the model files in their original locations. The list stores references only. Opening a menu reads saved metadata without executing model files. **Edit labels… → Remove from list** leaves the original file alone. If a file moves or changes, check its origin and use **Add model…** again. The fingerprint check detects changes to a registered detector. It cannot establish trust in an unfamiliar file.

Check unfamiliar labels against the model’s training information. The app uses the original class numbers from the selected model. Editing the menu leaves the model itself unchanged.

For recording review, select an MP4, AVI, SVO or SVO2 file. Check **check_ids.csv** and the representative images under **crops** against the original footage. The image is selected by box area and detector confidence. It may not be the sharpest view. **birds.csv** has one row per detection. The `frame` column starts at zero. **frames.csv** includes frames with no accepted bird. **summary.json** is written only on completion. Cancelled jobs may leave partial files.

The reports record the original model filename, its SHA-256 fingerprint, the selected class number and its original label separately from any classifier suggestion. The `verified_species` field is for a human reviewer. In the camera station, enable **Save video and CSV logs** to record observations. Otherwise the live view is a preview.

## Which part does what?

| Question | Code in this folder | What it does |
| --- | --- | --- |
| Which file opens the main menu? | home.py | Desktop navigation and setup. The original task tabs are in start.py. |
| What records and reviews behaviour? | field_recorder.py, behaviour.py, study_report.py | Camera sightings, human annotations and printable summaries. |
| What makes example data? | example_study.py | Synthetic shapes and timestamps for practising the review. |
| What generates a connected survey? | search.py, search_geometry.py, search_plan.py | Area search and QGroundControl output. |
| Where do I check a scanner? | sensor_fit.py, search.py | Compare range against the generated route. |
| Where does Livox data go? | livox_input.py, livox_panel.py, livox_map.py, livox_guard.py | Read messages, inspect returns, draft fixed exclusions and restrict diversions. |
| What handles scanner diversions? | obstacle_feed.py, diversion.py, search_watch.py, survey_link.py | Check independent scanner data and request a later loaded survey item if eligible. |
| What draws sampling lines? | transects.py | Offline GeoJSON for a GIS. No flight commands. |
| What checks the study area? | study_area.py, field_area.py, area_preview.py, area_guard.py, area_readback.py | Display the area, compare the stored fence, check position and flag boundary conflicts. |
| Which code sends flight commands? | survey.py, survey_session.py, survey_link.py | Pilot controls, serial connection, mission review, mode requests and airspeed requests. |
| What changes airspeed? | survey_pace.py | Uses an interval around a range estimate to request small airspeed changes on one approved leg. |
| What checks the forward view? | scene_warning.py, scene_watch.py | Check sampled depth, warn the pilot and inhibit requests. |
| What checks mapped obstacles? | survey_map.py | Rejects intersecting horizontal route segments before launch. No in-flight sensing. |
| What receives USB messages? | px4_monitor.py, controller_panel.py | Receive heartbeat, attitude and unverified HUD speeds. No MAVLink commands are sent. |
| What aligns stereo images? | calibrate_pair.py, stereo.py | Estimate the per-device camera geometry, rectify each pair and compare textured regions. |
| How is the recorded bird linked to the aircraft log? | flight_review.py and postflight.py | Match valid detections by time with a completed PX4 speed export. |
| Where is the demonstration? | Flight_lab.html | Self-contained fictional exercise and report template. It has no aircraft interface. |
| What creates the moving crop? | follow_view.py | Write a silent video centred on a single reviewed segment. |
| Which bird did I choose? | model_picker.py, model_catalog.py | Read the selected model’s labels and match the menu choice to its class number. |
| Where is the bird on the screen? | perception.py, vision_support.py, review.py | Filter detections and keep provisional IDs between frames. |
| How far away is it? | stereo.py in the camera station, zed_reader.py and measurements.py for ZED review | Estimate range from compatible stereo data. An ordinary single video has no range reading. |
| How is my minimum used? | station.py | Compare the near end of the range estimate with your optional threshold and display a warning. A missing measurement stays unknown. |
| How fast was the aircraft moving? | flight_log.py | Read available air and ground speeds from an existing PX4 log. |
| What moves the aircraft? | External PX4 firmware | On a configured fixed wing, PX4 can coordinate throttle and pitch to regulate airspeed and altitude and command the aircraft’s servos. The standalone camera monitor is receive-only. |

The Live PX4 survey panel can request flight modes and airspeed. It does not set throttle directly or guarantee separation. The **Test a distance** field is a measured reference for a board test. The separate Raptor Lab 2 simulator uses fictional motion and does not model this aircraft.

### How recording review assigns measurements

- YOLO returns each detection and, for segmentation weights, a mask of the pixels assigned to that bird. BoT-SORT supplies provisional IDs across frames. The reader keeps separate histories for every accepted track. It filters low scores and may miss small or distant birds. Detections without a tracker ID are logged unconfirmed.
- A gap, overlapping tracks, a jump, or an ambiguous crossing breaks continuity. A new segment can be the same bird or a different one. The tracker cannot establish biological identity. Manual review remains important.
- A species suggestion requires three matching top labels sampled at least 0.25 seconds apart and scoring at least 0.85 each. This is a conservative display rule, not a calibrated probability. Unknown species and species omitted from training can be misclassified. Check examples from each relevant species, view, background and distance.
- Distances require SVO or SVO2 data with aligned depth plus the corresponding bird mask. The point cloud is measured from the left camera. The program erodes the mask edge, rejects invalid or mixed depth, and reports the median 3D range to the remaining surface points. At least 30 valid points and 70% depth coverage of the interior are required. The 10th to 90th percentile spread must be no more than 20% of the median. These are unvalidated analysis filters. Even a consistent patch can represent the background.
- The surface percentiles describe **variation across pixels**, not a confidence interval. Blank range means unknown. A high detection score cannot make up for missing depth. The depth SDK can be biased or out of range. Test it independently.
- Image motion is in pixels per second and includes camera motion. Range rate is the change in range divided by elapsed time within one uninterrupted track. It uses at least three valid estimates spanning 0.5 to 1.5 seconds and breaks on a gap over 0.6 seconds. A negative rate means the gap is closing. A bird flying across the field can have nearly zero range rate while moving rapidly. Near-zero differences can be noise.
- Ordinary video timing uses frame index divided by nominal FPS. Prefer constant-frame-rate recordings. SVO timing uses SDK IMAGE timestamps relative to the first sample. The reader rejects unavailable or non-increasing timestamps. Such timestamps do not prove exposure time or end-to-end delay.

## Test a distance

For a USB stereo pair, follow CALIBRATION.md. Select **USB stereo**, the camera number and the JSON profile. Measure from the lens midpoint to the board centre. This mode does not require ZED, YOLO or PX4.

### Separate ZED procedure

Use a stationary, textured, inanimate board. Position it across the central part of the view so the central 21 × 21 pixels lie on the board. Measure the straight-line distance from the left camera reference point to the centre of the board independently. A tape measure is sufficient for a first check if its precision and the reference point are documented. Do not copy the displayed estimate as ground truth.

Use an SVO recording or explicitly select **Live ZED 2i** with one ZED 2i connected to the computer. Enter that measured distance and start. Each run produces **observations.csv**, **reference.csv** and **report.json**. Check the number of usable frames, median error, 95th-percentile absolute error and bias. A large number of missing readings can coexist with a small average error. A stationary board also tests spurious apparent motion. It cannot validate tracking of flying birds.

Test several measured distances and backgrounds. Record how often measurements fail at each distance and whether error increases. For example, a 95th-percentile absolute error of 0.8 m would mean that at least 95% of the scored frames were within 0.8 m of the reference in that test. This is an example of interpreting a result, not a measured capability. Repeat with independent, held-out samples before drawing conclusions.

The included accuracy.py also accepts single-track camera station observations and a separate reference file. It takes one observation per frame, so do not feed a multi-bird birds.csv to it. The camera station matcher measures from the midpoint of the two lenses.

## Which speed is which?

| Quantity | Source | Meaning |
| --- | --- | --- |
| Image motion | Consecutive detections | Displacement across the image in pixels per second |
| Relative range rate | Successive camera distances | Change in distance to the visible surface in metres per second |
| Aircraft ground speed | PX4 horizontal velocity | Speed over the ground |
| Aircraft airspeed | Validated sensor data | Motion relative to the surrounding air. Indicated, calibrated and true airspeed are separate columns. |
| Bird ground speed | Unavailable | Requires independent information about camera pose, timing and full 3D motion |

With **PX4 speeds**, open a completed PX4 ULog. The CSV includes no coordinates. Streams are kept separate, ordered within each topic and instance. Positive vertical speed is upward. The ULog exporter rejects invalid or synthetic airspeed sources, flags publication-only timing and never fills in missing data. Log time is since PX4 boot. Do not assume it shares a clock with video.

## Optional alternatives from earlier versions

The **Stereolabs ZED 2i narrow 4.6 mm** provides a synchronized stereo pair over USB. Check the actual lens, as earlier narrow units differ. Stereolabs lists 1.5–20 m as the ideal depth range and 35 m as the maximum for the narrow lens. These are manufacturer specifications under their conditions, not bird tracking performance or recommended wildlife distances. If your study needs longer-range measurements, do not purchase it for that purpose based on this prototype. Prefer a ground-based telephoto observation setup for distant birds and validate any ranging system separately.

The **NVIDIA Jetson Orin Nano Super Developer Kit** is a candidate for evaluating image processing on a bench. It is not a validated airborne installation. The log reader targets PX4, including logs from supported flight controllers such as the **Holybro Pixhawk 6X**. PX4 lists the **Holybro MS5525DSO** differential airspeed sensor. Airframe compatibility, power, mass, balance, cooling and actual performance have not been verified.

A conventional V-tail pusher cannot hover or brake to a standstill in the air. A faster plane has a wider turning circle at the same bank angle. PX4's fixed-wing energy controller coordinates throttle and pitch for airspeed and altitude. The aircraft cannot always maintain a chosen distance to a bird that changes direction. The Raptor Lab 2 demonstration is not a model of this airframe. Never use its settings as real flight parameters.

## Optional command-line tools

The command-line review looks for a unique generic `bird` label. Use the desktop menus for custom labels. Use a new output directory for each run. The filenames below are examples. Provide your own recordings, trusted model files and measurements.

```sh
python review.py clip.mp4 --detector bird.pt --out review1
python review.py clip.svo2 --detector bird-seg.pt --classifier species.pt --out review2
python bench.py --svo board.svo2 --target-m 5 --frames 100 --out board1
python flight_log.py completed.ulg speeds.csv
python -m unittest discover -v
node test_exercise.js
```

The example board distance only applies to an independently measured 5 m board. The optional JavaScript checks use Node 18 or later. Tests use synthetic inputs, arrays and mocked APIs, including test doubles for UI fields. The video tests exercise a local encoder when available. The new tests include real MAVLink packet encoding, a POSIX virtual serial port, camera and detector test doubles, synthetic calibrated image pairs and a tape-measure fixture. No physical PX4 board, trained model, real camera, actual ZED SDK, ULog or airframe was available for end-to-end verification.

## References

- [Ultralytics model names](https://docs.ultralytics.com/reference/engine/model/), [PyTorch model file safety](https://docs.pytorch.org/docs/stable/generated/torch.load.html)
- [PX4 control allocation](https://docs.px4.io/main/en/concept/control_allocation), [PX4 actuators](https://docs.px4.io/main/en/config/actuators)

- [Ultralytics instance masks](https://docs.ultralytics.com/tasks/segment/), [tracking](https://docs.ultralytics.com/modes/track/) and [classification](https://docs.ultralytics.com/tasks/classify/)
- [ZED USB camera specifications](https://docs.stereolabs.com/docs/products/cameras/zed/specifications), [depth measurement](https://docs.stereolabs.com/docs/tutorials/depth-sensing) and [reference frames](https://docs.stereolabs.com/docs/development/zed-sdk/modules/positional-tracking/coordinate-frames)
- [Jetson Orin Nano Super](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/), [PX4 Pixhawk 6X support](https://docs.px4.io/main/en/flight_controller/pixhawk6x), [airspeed](https://docs.px4.io/main/en/sensor/airspeed) and [flight controllers](https://docs.px4.io/main/en/flight_stack/controller_diagrams)
- [Raptor-specific drone guidance from the US Fish and Wildlife Service](https://www.fws.gov/story/keeping-wildlife-safe-drones)
