# Camera experiments in Raptor Bench 5.5

A survey can lose a bird because it left the frame, the detector missed it, another bird crossed its path, or a stereo measurement failed. These tests keep those outcomes separate. All run offline. The synthetic scenes provide known reference positions for software tests. Their appearance and movement cannot establish how well a detector works on real species.

![Four examples from the virtual stereo camera, including a rejected match](vision55.svg)

## What is actually tested?

| Test | Inputs | Evidence |
| --- | --- | --- |
| [Analytic camera](vision55.py) | A known position in the aircraft camera frame plus a seeded disturbance | Sensitivity to measurement errors, missing frames and latency. This path does not run YOLO. |
| [Rendered views](scene55.py) | A left and right image at the same instant, plus separate reference labels | Tests image visibility, correspondence and range error. A scene may have several reference birds. |
| Contrast baseline | Left-image pixels only | How a simple untrained detector compares with the known boxes. It can mistake scenery for a bird. |
| YOLO replay | Left images, an explicitly trusted local detector and a selected label | Actual model results. If a model is omitted, the report records `yolo: null`. A missed detection stays a miss. |
| Local recording | A video file with optional independent labels and optional side-by-side stereo calibration | Detection, selected-label and range accuracy on annotated footage, with unlabelled frames excluded from scoring. |

The image tests run separately from the PX4 controller. No camera replay starts a vehicle or sends steering commands. A successful PX4 mission cannot establish vision accuracy. A generic model with the class *bird* cannot identify individual species.

## Reproduce the examples

From the repository root with the [application dependencies](../app/README.md#manual-setup-inside-the-app-folder) installed, generate twelve image pairs. Specify a new directory for the unannotated stereo images and their separate reference JSON files.

```bash
python3 sitl/vision55.py --seed 36 --frames 12 --save pairs36 > report36.json
python3 sitl/vision55_plot.py > examples.svg
```

The example figure crops the left view for display. It uses known reference boxes for the range test. The additional inset enlarges the selected bird. The example generator uses fixed positions so that the first two panels have exactly the same range.

Only use model weights whose origin you trust. A PyTorch checkpoint can execute code when opened. Supply an existing local file. The loader uses the [application catalog](../app/model_catalog.py) and the [application detection filter](../app/vision_support.py). A missing or ambiguous label raises an error. When running many tests, load once and reuse the detector.

```bash
python3 sitl/vision55.py --seed 69 --frames 12 --trusted-weights /path/to/weights.pt --label bird > model69.json
RAPTOR_TEST_TRUSTED_MODEL=/path/to/weights.pt python3 -m unittest discover -s sitl -p test_vision55.py
```

```python
from sitl import vision55

model = vision55.load_model('/path/to/weights.pt', label='bird')
samples = [(0.1, (52., 3., -2.)), (0.2, (51., 2., -2.)), (0.3, None)]
result = vision55.audit(11, frames=3, model=model, samples=samples)
```

Each sample is elapsed seconds and a position in metres, relative to the midpoint of the two lenses, with axes forward, right and down. An explicit `None` supplies a negative frame. The evaluator selects evenly spaced indices from longer records, including the first and last. That makes a sparse test of sampled images. It does not demonstrate continuous identification throughout the intervening flight. The model's CPU timings include any first-call costs and depend on host load.

### Inputs and assumptions

- The virtual optics use 1,024 × 800 pixels per eye, a 732-pixel focal length and 0.32 m baseline. Real mounting tolerances, lens distortion, exposure and synchronization remain to be measured.
- Habitat options include fields, a mountain valley, coastal cliffs, forest, wetlands, hills, rocks and mixed rural terrain. The layered backgrounds simulate parallax and visual clutter. They are separate from physical obstacles in the flight model.
- The bird has articulated wings and projected body, tail and feather polygons. Standalone scenes include gliding, soaring, flapping, circling, perching, migration, flocks and dives. A supplied trajectory replaces the primary bird's path. Secondary birds, branches and image effects remain part of the seeded scene. These trajectories are illustrative, without biological validation.
- Lighting and image disturbances include glare, low light, fog, rain, sun, overcast skies, vibration and motion blur. Some scenes include similar birds or reduced apparent size. The synthetic reference boxes describe projected birds before foreground occlusion. Hidden birds can therefore count as misses.
- `observe` uses ideal geometry with seeded disparity noise and shake. Its confidence score is synthetic. Unavailable frames return no position. A delay is metadata, including occasional 380 ms spikes. A caller must model delivery separately. An offline audit counts delayed frames even if it can still process the stored pixels.
- `detect` uses the pixels, a single model detection and stereo matching. It is an offline measurement diagnostic. The [live station](../app/bird_stream.py) applies different, stricter checks. In particular, the offline whole-box matcher can range a small rendered silhouette even if the live multi-patch matcher would decline it.

### Reading a report

| Field | Interpretation |
| --- | --- |
| `rendered`, `dropped`, `delayed` | Frames available, missing, or over 350 ms of simulated delay. A dropped frame never triggers inference. |
| `reference_crop_stereo` | Stereo results using the left reference box. No depth or right-hand reference is supplied to the matcher. This isolates range error from detection error. |
| `contrast_baseline`, `yolo` | Each detector is scored separately. A one-to-one left-box match requires at least 0.30 intersection over union, a test choice for small silhouettes. |
| `precision`, `recall` | Fractions of detections that match, and of reference birds found. A zero denominator is reported as null. Explicit empty scenes test false detections. |
| `linked_transitions`, `identity_switches` | Consecutive single detections with over 0.05 box overlap and a known match. A change of reference identity counts as a switch. Without eligible links this result is unknown. This simple measure is independent of the station's tracker. |
| `stereo` | Range statistics after a unique matched detection. Bias is measured minus reference distance. Errors exclude missing estimates, so check the estimate count as well. |
| `within_half_pixel_envelope` | Fraction of matched ranges inside an assumed ±0.5 pixel disparity interval. It excludes correspondence mistakes and calibration uncertainty. |

The rendered-image matcher searches a horizontal strip independently in each direction and checks agreement, texture and peak uniqueness. Another bird or the background can still produce a false correspondence. The camera test's species agreement field is always null for synthetic scenes.

## Evaluate real recordings privately

Use the [video reader](../app/capture_device.py) for ordinary local video. Pass `--calibration` only for side-by-side recordings, with a matching [station calibration](../app/calibrate_pair.py). The clip replay uses the station's own stereo estimator. A monocular file has no stereo range score. Device-native ZED recordings belong in the application's [ZED reader](../app/zed_reader.py).

```bash
python3 sitl/vision55.py --clip /path/to/recording.avi --trusted-weights /path/to/weights.pt \
  --label bird --annotations /path/to/references.json > clip-results.json
```

For example, the following file marks one positive frame and one confirmed empty frame. Use zero-based decoded frame numbers, unique nonnegative bird IDs within a frame, and the same ID when the same individual reappears. Boxes use left-image pixels with exclusive right and bottom edges. Supply measured slant range from the stereo midpoint only when independently available.

```json
[
  {"frame": 0, "birds": [{"id": 3, "label": "bird", "box": [320, 135, 393, 172], "range_m": 21.3}]},
  {"frame": 4, "birds": []}
]
```

Unlabelled frames break identity comparisons and never become negative examples. For a custom species detector, the independent labels should use that model's exact class names. The general box metrics count any annotated bird. The selected-label precision and recall additionally require the correct class. These metrics require independent annotations of every relevant bird in each scored frame. Use held-out sites, days and individuals where possible. Without a reference file, only timing, file fingerprints, detection and stereo estimate counts are available. No recording or checkpoint needs to leave the machine.

## Small birds in a wide frame

Use `--tiles` with `vision55.py --clip` or `replay55.py` to test an optional second method on recordings. It evaluates the whole frame and four overlapping 60% crops using the same model. It discards boxes touching the internal crop edges, translates the remaining boxes back to the full frame and removes overlaps above the configured 0.45 IoU threshold. It has no access to the true location for cropping. Each frame costs five detector calls. In this mode the inference counter in the underlying audit is the number of frame-level calls. Multiply by `detector_passes_per_frame` for model passes.

The [whole-frame results](scenes55.json) and [tiled results](tiles55.json) used the same 100 rendered sequences, 24 requested frames each, generic YOLO11n bird label and 640-pixel inference setting. All 100 pairs had the same stereo frame hashes. There were 2,372 rendered and 28 dropped frames. Of 3,668 synthetic bird instances, the ordinary method matched 586 and produced six false detections. Five passes matched 1,270 and produced 16 false detections. Recall rose from 16.0% to 34.6%. The median of sequence-level mean inference times rose from 320 to 1,445 ms on a heavily loaded CPU running PX4 experiments. The runs were sequential under changing load. These times are unsuitable for estimating flight-computer performance.

```bash
python3 sitl/replay55.py "$OUT/tiles" --model /trusted/yolo11n.pt --frames 24 --tiles
```

This comparison describes drawn silhouettes and their synthetic backgrounds. More detections on them do not validate field recall. Score independent annotated recordings and inspect switches and false positives before interpreting a sequence as one bird.
