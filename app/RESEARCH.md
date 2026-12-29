# Raptor Bench 4.5 field notebook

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
