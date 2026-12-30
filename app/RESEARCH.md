# Raptor Bench field notebook

In the top folder, open **Open_Raptor_Bench.pyw** with Python and Tk. The **Setup** tab can install video support. This workflow does not use a flight controller.

## Try it with no equipment

1. Open **Start here → Practice study**. Pick a parent folder. This creates a fresh Raptor_Practice folder for synthetic data. If video support is unavailable, you can still practise with timestamps.
2. Press **Play** to watch the circle move in the first sighting. Type **Straight motion** in Behaviour. Leave the species blank and press **Save**.
3. Select the second sighting. Type **Turn** and save. For a shorter interval, mark its beginning and end with the frame controls. Double-click a saved annotation to edit it.
4. Open **Record & review → Study report**. Choose **observations.behaviour.csv** from that practice folder. A printable HTML report and **study_summary.csv** are written in a new study folder. Each new export creates another copy. To resume annotation later, open **observations.csv** in **Behaviour journal**.

## Use your own footage

- For an existing recording, go to **Record & review → Review & calibration → Review recording**. Add a trusted detector, choose a label, select a video and run the review. The Journal reads **birds.csv**. Keep the matching summary.json and original video. A review of a supported MP4 or AVI can verify a stored video fingerprint. A recorded stereo session in SVO format can be annotated from timestamps, but the journal cannot play SVO video.
- For a local camera, choose **Camera setup**, select the correct device and add the trusted model. Full setup is needed for YOLO. A .pt file may execute code. The Bird menu shows labels from the detector. A generic bird class cannot distinguish species. If needed, restrict the menu with Edit labels. Choose a stereo calibration only for the pair and resolution that produced it. Use **Camera setup → Save camera setup as…** and close the camera window to release the device.
- Choose **Field recorder**. Pick the saved setup, an existing local output folder and an optional duration. Only choose a forward warning distance for calibrated stereo. Confirm the trusted weights and record. Stop normally and let the recorder close the files. Do not have a second program using the same camera. A folder named field_… is created for each session.
- For this camera workflow the Journal reads **observations.csv**. Keep the original **capture.avi** in the same folder. The journal matches this camera video by file name and frame index. It does not authenticate which camera made it. Never swap in an edited clip. The .behaviour.csv journal is saved separately and checked against the detection log when reopened.

## Review a session in 5.0

Open **Analysis → Session dashboard** and choose **observations.csv** from a finished camera session or **birds.csv** from a recording review. For a recording review keep **frames.csv** alongside it. Empty frames are essential for calculating coverage. You can also try the practice study above. The dashboard opens a local HTML file in your browser and leaves the original files unchanged.

1. Check the first and last times, processing delays, long frame intervals and the largest number of simultaneous detections. No confirmed sightings is a valid result.
2. Read the timeline from left to right. The strip shows the share of frames with a single track, several detections, uncertain evidence or no detection. Below it, the dots show median range and bars show the minimum and maximum of the measured ranges in that time bin. Empty bins remain blank. The goal is the recorded observation distance. A difference from this goal is distinct from camera measurement error.
3. Filter the queue by source. **Observed** means a saved journal entry. **Movement** suggests visible turns, straight paths or changes in separation. **Group** identifies frames with several selected-label boxes. Use the original frame numbers in the journal to inspect and annotate the sequence. A box count does not establish a population or a unique individual count.
4. **Proximity** marks the first clear transition from above to below the selected goal in each continuous track, plus any minimum-distance alerts from the appearance log. A crossing needs a near bound above the goal within the last two seconds and a current far bound below it. The comparison uses up to two seconds on either side. Each side needs at least ten frames spanning 1.5 seconds and at least 70% of its range intervals clearly on the expected side. A missing comparison remains unknown. Review observer labels, camera movement, occlusion and independent baseline footage. An observed change cannot establish that the aircraft caused it.

The motion screen uses non-overlapping windows up to four seconds, with at least ten frames over 0.75 seconds. It stops at gaps over 350 ms, ambiguity, multiple detections and identity changes. Image motion uses the same five-window checks as the journal. Missing stereo evidence remains missing. Percentages describe recorded frames, so changing frame rates can affect them. Use elapsed timestamps for durations. Processing measures host time through image analysis and excludes later guidance and vehicle response.

### Camera quality and highlights

If the original **capture.avi** is present, you can optionally include camera checks and a short review reel. Only opt in for trusted recordings. Thumbnails can identify the site or people. Keep reports private. The companion timing, detection and appearance logs are checked when present. Frame count and decoding checks cannot authenticate which camera made the video.

- Image checks sample up to 36 evenly spaced recorded frames. At 320 pixels wide, they measure dark and bright pixel percentages at grayscale values of 5 or below and 250 or above. The edge score measures Laplacian variance. A featureless sky, colour, compression, darkness and motion can all influence the score. Compare frames visually within a recording.
- **highlights.avi** contains up to eight non-overlapping excerpts of up to three seconds, sampling the different event types. Cuts between events are discontinuous. The full view is scaled to fit 960 × 720 pixels and uses the source's nominal frame rate. **highlight_frames.csv** links each frame back to its original number, timestamp and excerpt. The original source remains the scientific record.
- For a close-up from a calibrated integrated recording, open **Digital framing**. The optional gradual zoom widens during the half-second before a gap or change of identity and tightens after a new observation begins. It never fills in a missed observation. The actual crop is recorded for each frame in **framing.csv**.

Each export creates a new **session_review_…** folder. **Session_review.html** displays up to 2,000 markers. **events.csv** contains the complete queue. **frame_checks.csv** includes counts, accepted ranges, timing and available appearance measurements. The camera correction in pixels is the magnitude of the image prediction adjustment. **sources.json** records input log file hashes. Free-text journal notes, absolute paths and geographic coordinates are excluded from the generated summary.

From the app folder, these examples analyse a completed session, optionally check a camera recording and export a gradual close-up from an integrated survey.

```sh
python session_dashboard.py path/to/observations.csv
python session_dashboard.py path/to/observations.csv --sample-video --highlights
python framing_export.py path/to/survey_camera_session --ease --zoom 2
```

## Suggest a behaviour

Open **Behaviour journal** and mark a continuous interval with **Set start** and **Set end**. Select **Suggest…**. You can try it on either practice sighting. The circle gives a straight path and the triangle gives a turn.

- **Image motion** uses the centre of the detection box. The journal divides elapsed time into five windows and compares median positions. It checks for a straight path or a consistent turn. The camera can also cause apparent movement.
- **Changing separation** uses stereo range. The five range medians must move consistently and the total change must exceed both 10% of median range and twice the largest median gap to the near estimate.
- **Estimated ground motion** additionally uses matching records in `stereo_positions.csv` and `guidance.jsonl` from an integrated survey. The journal combines aircraft position and attitude with the measured bird position. The result can suggest a turn, straight motion, ascent or descent. Matching uses the frame, generation, track, model and host times. Only poses within 40 ms of the camera read qualify. Exposure timing, alignment and aircraft position errors can distort these estimates. Ground-motion analysis requires the full desktop dependencies.
- **Classify behaviour with model…** applies a trusted, locally trained YOLO classification model to the marked interval. Choose a checkpoint trained on behaviour crops, separate from the detector that finds the species. Only load a trusted `.pt` file because it may run code. A label such as feeding should be present in the training data and verified against the surrounding video.

The model uses up to 15 evenly spaced frames from the interval. At least 80% of sampled crops must agree on one label with a top score of at least 0.80. These are review criteria. The scores do not estimate the probability that a behaviour occurred. The model recognises visual patterns in single images and can miss actions that depend on the sequence or surrounding context.

The journal requires at least ten frames spanning 0.75 seconds with no gap over 0.35 seconds. If the integrated survey includes `association.csv`, stay within a single visual encounter. For a classifier, open the matching recording first. Supported inputs include verified reviewed video, a single-camera field recording with its manifest or an integrated stereo survey with its manifest and original `stereo.json`. The classifier rectifies the left image before cropping stereo detections. If evidence is insufficient, the journal can decline to suggest a label.

**Use draft** copies a suggestion into the editable form, appends the evidence to Notes, and resets observer confidence to Unrated. Species stays unchanged. Check the original video, edit the proposal, rate your own confidence and select **Save** or **Update**. The report counts saved annotations only.

### Review longer flight patterns

Select **6 to 24 seconds** from one uninterrupted sighting in the behaviour journal and choose **Suggest…**. The longer-pattern checks use only the estimated 3D ground track from paired stereo and aircraft poses. They run after the session. No proposal changes flight control or automatically becomes an observation.

The paired record must cover at least 90% of the selected interval, span 6 to 24 seconds and have no gap over 350 ms. Each of 12 equal time windows needs at least three matched positions. The screen uses the median time, east, north and height of each window. It sets a distance threshold to the larger of 1 m and twice the widest one-sided stereo range error. Each horizontal step must exceed this threshold. Very steep near-vertical trajectories can therefore remain unclassified.

| Candidate | What the trajectory must show |
|---|---|
| Sustained circling | At least 270° of net turning, accounting for at least 90% of total absolute turn. At least eight of ten turns reach 8° and none exceeds 90°. The first and last median positions are within a quarter of the horizontal path length. |
| Climbing circle | The circling checks pass, every height step rises and total gain exceeds three distance thresholds. Compare with local wind and independent observations before interpreting possible thermal soaring. |
| Steep descent | Height falls at every step by a combined total exceeding three distance thresholds. The overall descent angle is at least 30° below horizontal and each step descends at least 20°. |
| Accelerating descent | The same sustained height loss, with a median descent of at least 25° over the final three steps. Downward speed increases by at least 4 m/s from the first to the last of three consecutive groups of four medians. Each group's speed exceeds the preceding speed after allowing one distance threshold divided by each group's duration on both estimates. |
| Glide-like trajectory | The same sustained height loss over a shallow 2–15° descent. Each step stays within 5° of the overall slope and within 20% of median horizontal speed. No turn exceeds 12° and net horizontal displacement covers at least 98% of the path length. |

These are screening criteria for reviewing footage. A descending path cannot establish hunting intent. Check for wingbeats before coding gliding. Sideslip, wind, pose error and camera alignment can distort apparent trajectories. No species-specific accuracy has been established.

## Train or validate a bird detector or behaviour classifier

This optional technician workflow uses local data and the full Python installation. Keep different recording sessions, sites and individuals in training and validation wherever possible. Near-duplicate frames from the same flight can inflate the measured accuracy. The tool rejects byte-identical images, checks class coverage and makes a working copy so the originals remain untouched. Reserve a separate set of unseen recordings for final field-performance estimates.

For **species detection**, create a `birds` folder. Put one species name per line in `classes.txt`, starting at class 0. Put JPG or PNG images in `images/train` and `images/val`. Supply a matching `.txt` file in `labels/train` or `labels/val` for every image. Each box occupies one line with the class number, horizontal centre, vertical centre, width and height separated by spaces. Normalize coordinates to the image dimensions. Use empty annotation files only for verified negative examples.

For **behaviour classification**, create a separate `crops` folder with one subfolder per behaviour in both `train` and `val`, such as `train/Gliding`, `train/Feeding`, `val/Gliding` and `val/Feeding`. Each image should show one manually checked bird crop, consistent with the crop used in the journal. Include examples of uncertainty and distractors where appropriate. A class needs examples in both splits.

Run from the app folder with the full environment active. Use a fresh output folder outside the dataset for each run. These examples train the two models from scratch using a YOLO11 nano architecture, then evaluate saved detector weights on another prepared dataset. Replace the paths and training durations as appropriate.

```sh
python science_train.py detect birds detector_run --epochs 30
python science_train.py classify crops behaviour_run --epochs 30 --size 224
python science_train.py detect second_dataset detector_check --trust-weights detector_run/fit/weights/best.pt
```

With a positive epoch count, `--trust-weights` starts from the supplied checkpoint. Without epochs it only evaluates an existing model and requires identical class names and order. The default device is the CPU. Review the class counts, checkpoint fingerprint and validation metrics in `validation.json`. Detection metrics cover box matches and classification metrics cover labelled crops. Neither measures end-to-end tracking performance. Add the trained detector from `detector_run/fit/weights/best.pt` in Camera setup. Select the separate `behaviour_run/fit/weights/best.pt` from the journal's model button.

## What the outputs mean

| Output | How to use it |
| --- | --- |
| capture.avi and timestamps.csv | Inspect recorded frames and host times. Use the timestamps to analyse intervals. An AVI’s nominal frame rate can differ from actual capture timing. |
| observations.csv | One processed camera frame per row. An empty distance means there was no usable measurement. A single camera alone does not provide calibrated metric range here. |
| sightings.csv | Summary of each uninterrupted field recorder track. A lost or ambiguous track ends the segment. A later sighting can be the same individual. |
| manifest.json | Check the field recorder session settings, completion information and counts. Keep it with the original session. |
| forward.csv | Optional sampled stereo warnings. Neither a warning nor a lack of warning establishes a safe path. |
| observations.behaviour.csv or birds.behaviour.csv | Observer-defined intervals, species if confirmed, confidence, behaviour and notes. Label what is visible. Leave uncertain identities blank. |
| Study_report.html and study_summary.csv | Summaries by species, behaviour and sighting. The CSV has several levels of totals. Select one level before analysis. |

A sighting is a continuous image track. One animal can contribute several sightings. Separate subjects can be visible at the same time. The report merges overlaps for a behaviour within the same sighting. Different behaviours can occur at the same time, so their durations may sum to more than the footage. The report separates totals across sightings from elapsed annotated footage. Single-frame annotations have zero elapsed span. No duration is inferred between sightings. Missing observations, track switches, model errors, sampling bias and observer disagreement still require human review.

## Optional command line

Run from the app folder using the installed Python environment. In the top folder on Linux or macOS this interpreter is .venv/bin/python. On Windows it is .venv/Scripts/python.exe. These examples assume the interpreter is active.

```sh
python example_study.py
python field_recorder.py --setup camera.json --output existing_folder --trust-models --duration-s 120
python behaviour.py existing_folder/field_session/observations.csv
python study_report.py existing_folder/field_session/observations.behaviour.csv
```

Replace the example paths with your own. The command-line recorder is the same camera-only recording workflow. It requires a working local device, a compatible saved setup and trusted local model files. It does not install a background service, transmit video, control a gimbal or send flight requests. A slow detector, full disk or faulty camera can interrupt the record. Test the complete recording workflow on a desk before collecting data.
