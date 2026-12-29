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

## Suggest a behaviour

Open **Behaviour journal** and mark a continuous interval with **Set start** and **Set end**. Select **Suggest…**. You can try it on either practice sighting. The circle gives a straight path and the triangle gives a turn.

- **Image motion** uses the centre of the detection box. The journal divides elapsed time into five windows and compares median positions. It checks for a straight path or a consistent turn. The camera can also cause apparent movement.
- **Changing separation** uses stereo range. The five range medians must move consistently and the total change must exceed both 10% of median range and twice the largest median gap to the near estimate.
- **Estimated ground motion** additionally uses matching records in `stereo_positions.csv` and `guidance.jsonl` from an integrated survey. The journal combines aircraft position and attitude with the measured bird position. The result can suggest a turn, straight motion, ascent or descent. Matching uses the frame, generation, track, model and host times. Only poses within 40 ms of the camera read qualify. Exposure timing, alignment and aircraft position errors can distort these estimates. Ground-motion analysis requires the full desktop dependencies.
- **Classify behaviour with model…** applies a trusted, locally trained YOLO classification model to the marked interval. Choose a checkpoint trained on behaviour crops, separate from the detector that finds the species. Only load a trusted `.pt` file because it may run code. A label such as feeding should be present in the training data and verified against the surrounding video.

The model uses up to 15 evenly spaced frames from the interval. At least 80% of sampled crops must agree on one label with a top score of at least 0.80. These are review criteria. The scores do not estimate the probability that a behaviour occurred. The model recognises visual patterns in single images and can miss actions that depend on the sequence or surrounding context.

The journal requires at least ten frames spanning 0.75 seconds with no gap over 0.35 seconds. If the integrated survey includes `association.csv`, stay within a single visual encounter. For a classifier, open the matching recording first. Supported inputs include verified reviewed video, a single-camera field recording with its manifest or an integrated stereo survey with its manifest and original `stereo.json`. The classifier rectifies the left image before cropping stereo detections. If evidence is insufficient, the journal can decline to suggest a label.

**Use draft** copies a suggestion into the editable form, appends the evidence to Notes, and resets observer confidence to Unrated. Species stays unchanged. Check the original video, edit the proposal, rate your own confidence and select **Save** or **Update**. The report counts saved annotations only.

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
