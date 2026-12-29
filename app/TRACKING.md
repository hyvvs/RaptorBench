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

| JSON field | Meaning |
| --- | --- |
| format, seq | RaptorBench/secondary-recorder-v1 and a counter local to this file |
| capture_s, emitted_s, valid_until_s | Host monotonic seconds. A measured suggestion expires 0.25 seconds after image capture, including processing time. |
| frame, encounter | Reference to the source measurement when present |
| valid, reason | Abstentions have false validity and null angles. The reason records the rejection, acquisition or stop condition. |
| yaw_deg, pitch_deg | Bounded suggestions in degrees. Positive yaw points right and positive pitch points up. The slew limit applies to the combined change in both axes. |

Only the newest complete row of the current run can be relevant. Discard invalid, expired or out-of-order samples. Treat silence and reader shutdown as loss of guidance. The file is for a single host and session. Replaying a historical file or comparing timestamps between computers is unsupported.
