# Bird continuity and digital framing

## During a survey

The integrated camera checks the colour, texture and image motion of a single, well-ranged detection. It compares the central portion of the rectified left-eye image with recent accepted pixels. A reused detector ID cannot by itself pass that check. The original, unannotated stereo video and raw detection log remain available for independent review.

The [continuity check](identity_guard.py) fits a short image velocity from recent centres to test the next measured location. Prediction ends at 0.35 seconds. It supplies no range, steering target or observations during a gap. When an actual detection returns after an interruption, a stricter check compares it against both the initial image and the most recent accepted image. A conflicting, weak or ambiguous observation withholds the position. A measured minimum-distance crossing still stops the camera stream before any appearance decision can hide it.

Open **association.csv** alongside **observations.csv** and **stereo_positions.csv**. Match rows by frame number. Every campaign starts its own encounter numbering.

| Decision | Interpretation |
| --- | --- |
| new | First usable appearance or a fresh encounter after more than one second without an accepted image. |
| continuous | The current measurement passed comparison with the previous image. |
| matched | Visual and motion evidence agree across a short break. Stereo motion history still restarts. |
| motion_conflict, appearance_conflict, weak_image | The image, box size or position does not support continuity. |
| no_measurement | No usable stereo reading. |
| minimum_crossing | The range check takes priority. |

The scores are heuristics. The thresholds have only been exercised on synthetic images. Lighting, wing pose, background, camera rotation or similar plumage can cause incorrect associations. A new encounter can be another bird of the same species. Treat even a match as a review candidate. Keep a separate verified individual identifier in your study data if one is available.

## Export a smooth close-up

Open the digital framing tool and choose a completed **survey_camera_…** folder recorded with this version. Running the following from the repository root also opens the chooser.

```bash
python3 app/framing_export.py
```

For batch use, supply the session folder and an optional maximum zoom between 1 and 4.

```bash
python3 app/framing_export.py "/path/to/survey_camera_session" --zoom 2
```

The exporter verifies the saved **stereo.json** calibration fingerprint, rectifies both recorded eyes and smooths a crop of the left eye. The frame expands to include large boxes. It returns to the full view on uncertain images and resets smoothing across breaks. The tool checks frame alignment and decodes the rendered result before reporting completion.

Each export creates a new **review_…** folder with **framed.avi** and **framing.csv**. Use **elapsed_s** for real timing and the pixel rectangle to locate the source region. The video plays at nominal FPS. Digital zoom changes composition and can enlarge blur. Keep the original recording for analysis. This tool cannot move the fixed camera or recover an animal outside its field of view.

## Live pointing for a separate recorder

**Secondary recorder** is an optional desktop tool. Keep the two calibrated stereo cameras fixed. This tool is for a third camera with a forward, level neutral position. It writes local angle suggestions to a private JSONL file. It has no connection to PX4, the gimbal or its electronics. A device-specific adapter, mounting calibration and physical testing are still needed.

1. Open the tool on the **same Linux computer** as the integrated survey. Enter the secondary camera’s symmetric yaw limit, lower and upper pitch limits, and maximum combined angular slew rate. The pitch range must include level.
2. Confirm the separate recorder. After recording begins, choose the active **survey_camera_…** folder. The desk panel displays the new **recorder_aim_…jsonl** file path. Closing the recorder tool leaves the survey running.
3. Review the file against the video and the camera’s physical limits. Check field of view, neutral alignment, latency, mechanical stops, camera offset and parallax separately.

To open the desktop window directly, run `python3 app/framing_live.py`. For unattended logging on the same host, supply your measured limits as shell variables.

```bash
python3 app/framing_live.py "$SESSION" --separate-recorder \
  --yaw-limit "$YAW_LIMIT" --pitch-low "$PITCH_LOW" \
  --pitch-high "$PITCH_HIGH" --rate "$SLEW_DEG_S"
```

The independent reader pairs the newest complete rows of **stereo_positions.csv** and **association.csv**. It starts with no angle and requires two consecutive fresh observations on one track. Lost, stale, conflicting or invalid readings produce no angle. A gap or identity change requires fresh confirmation. The output uses body-relative, forward-right-down measurements and assumes the recorder is aligned with the stereo midpoint. The initial proposed angles are referenced to zero. There is no feedback from actual servo positions or inertial stabilization.

Small pointing changes now pass through a time-based smoothing filter. Its time constant starts at 0.12 s and shortens for changes larger than two degrees. Losing confirmation clears the filter. Reacquisition still respects the combined angular speed limit from the last suggestion. No measured aircraft roll is available in these two files.

### Optional zoom preview

Leave **Suggest zoom for this recorder** unchecked to keep the original file format. For a zoom preview, first frame a reference object of the intended size at the widest lens setting. Enter the measured distance giving the desired composition, the maximum supported zoom up to 4× and the zoom change per second. These settings affect only the separate recorder preview. They do not set aircraft distance. For batch use, add all three options to the previous command.

```bash
--zoom-reference-m "$REFERENCE_M" --zoom-max "$MAX_ZOOM" --zoom-rate "$ZOOM_PER_S"
```

The preview narrows after three consecutive, confirmed angle suggestions within one degree of the measured direction and inside the mechanical limits. The range interval must span at most 15% of the measured distance. The desired zoom equals the near end of the range interval divided by the reference distance, bounded between 1× and the configured maximum. Small fluctuations inside the range are suppressed. This approximates a constant subject size for a given pose and lens. A turn, large uncertainty or loss of evidence gradually opens the preview back to 1×.

| JSON field | Meaning |
| --- | --- |
| format, seq | RaptorBench/secondary-recorder-v1 and a counter local to this file |
| capture_s, emitted_s, valid_until_s | Host monotonic seconds. A measured suggestion expires 0.25 seconds after image capture, including processing time. |
| frame, encounter | Reference to the source measurement when present |
| valid, reason | Abstentions have false validity and null angles. The reason records the rejection, acquisition or stop condition. |
| yaw_deg, pitch_deg | Bounded suggestions in degrees. Positive yaw points right and positive pitch points up. The slew limit applies to the combined change in both axes. |
| zoom_x | Optional magnification suggestion on a valid row. Null when the recorder abstains. |
| return_wide_x | Optional preview of the return to wide on an invalid row. For review only. Null on valid rows. |
| zoom_rate_x_s | Optional maximum zoom change in multiples of the widest setting per second. |

Only the newest complete row of the current run can be relevant. Discard invalid, expired or out-of-order samples. Treat silence and reader shutdown as loss of guidance. The file is for a single host and session. Replaying a historical file or comparing timestamps between computers is unsupported.

## Visual checks in 5.0

A selected label can describe many animals. The live controller still requires one unambiguous measured position. A passive group record or a match in an old recording never supplies a flight command.

- The guard compares each accepted crop to the initial appearance as well as the latest crop. This guards against a series of small image changes gradually switching to a different subject. A substantial change in pose or background can also cause a rejection.
- A strong texture match permits a bounded common brightness correction across all three channels. Saturation, low contrast or too little edge detail can withhold an observation. Neither the raw video nor the image used for detection is altered.
- Background keypoints outside the subject box can compensate the image location check for camera movement. The check needs at least twelve widely distributed inliers, at least 75% agreement, a small scale change and limited rotation. A small roll correction can also align the texture sampling grid if it still fits inside the box. When there is insufficient background evidence, the uncorrected image check remains in effect. A moving background, parallax or clouds can defeat this method.
- **association.csv** adds compensation_px_x and compensation_px_y for the change in predicted pixel position due to estimated camera motion. Blank values mean no reliable transform. Exposure_shift is the accepted common brightness change in 8-bit levels. Contrast is the standard deviation of sampled grey values. Edge_strength measures average neighbouring grey-level differences. Blank measurements are unavailable. These diagnostics do not measure exposure, attitude or blur in physical units.

## Review a group from one recording

The camera station now writes **detections.csv** when a detector and a recording folder are selected. Each row represents one selected-class box in the current inference result. The columns include frame, elapsed camera time, segment, optional tracker ID, count, confidence, the box coordinates on the left image, class index and label. Empty frames and subsequent frames of a latched halt have no rows. The controller does not reuse an old count when the tracker is halted. Missing rows do not prove that the scene was empty.

Open **Analysis → Flock review** and choose a completed integrated camera recording made with 5.0. Alternatively, run this from the repository root.

```bash
python3 app/flock_review.py "/path/to/survey_camera_session"
```

The new **flock_…csv** lists selected-class detections on group frames. A fragment number joins a short series of mutually unique compatible boxes across consecutive images even if the detector restarted. The analysis uses rectified crops, colour, texture, displacement and size. Source tracker IDs are local to the segment. Check the original frames before interpreting changes in group size or membership.

No fragment is assigned when boxes overlap, paths appear to cross, IDs duplicate, appearance is ambiguous, or the evidence is weak. Frames with more than 16 detections preserve all positions and abstain from matching. Missing frames, transitions to single birds and gaps longer than 0.35 seconds break the previous group history. Recorded centres are image pixels. Aircraft motion can make apparently stationary birds move across the image.

## Compare two recordings

Open **Analysis → Compare encounters** and select two different completed integrated recordings made with the same model and class. The desktop tool opens the comparison locally. For batch review, run

```bash
python3 app/encounter_review.py "/path/to/session_a" "/path/to/session_b"
```

Both archives must include the original side-by-side video, timestamps, observations, association rows, calibration and session manifest. The comparison checks the saved calibration fingerprint and frame alignment. Check recording provenance separately. The tool cannot detect every substituted video.

The comparison uses up to three usable views separated by at least 0.15 s for each accepted single-bird encounter. Each comparison requires two different frames on **both** sides with compatible colour and texture. A session can contain up to 128 accepted encounters. Different camera angles, wing positions, weather, compression or similar plumage can cause false matches and missed matches.

A new **encounters_…** folder in the first session contains two files.

- **review.html** displays up to three candidate comparisons for each encounter in session A. Each preview identifies the source frame and time. The page embeds the thumbnails and should remain private.
- **review.csv** contains every candidate and any abstentions. Multiple candidates are marked ambiguous. A single candidate remains unverified. Separate sightings can refer to the same individual. Fill in the individual ID and observer fields only with independent evidence, such as a readable tag. Neither file changes the original recording or future tracking.

## Verification

Run the following checks from the app directory. The cases include a camera pan, changing light, a temporary occlusion, a reused tracker ID, gradual identity drift, ambiguous flock crossings and comparisons of synthetic MJPEG recordings.

```bash
python3 -m unittest test_tracking_review test_identity_guard test_perception test_station test_bird_stream test_framing_live test_framing_zoom
```

Before interpreting the outputs as biological observations, measure missed detections, erroneous switches, incorrect matches, abstentions, false group counts and image-processing delays on labelled, held-out recordings from the intended cameras and viewing conditions.
