# Calibrating one stereo pair on a bench

Use this optional wizard when one synchronized camera delivers two **raw views side by side**, with the left view first. It fits an ordinary pinhole lens model to each eye and aligns the views before detection or range estimation. It cannot synchronize two webcams or certify the range to a moving bird. For a camera that already rectifies its images, use the manufacturer's matching parameters and the original flat JSON format described in CAMERA_SETUP.md. Do not rectify twice.

## Before you start

- Check the camera documentation for hardware synchronization. Cover the left lens briefly and confirm the left half darkens. Then uncover it. A frozen checkerboard cannot establish whether the two eyes exposed each frame simultaneously.
- Mount the pair rigidly. Lock focus, zoom, cropping and resolution. A different mode needs a separate profile. No PX4 board, motor or bird is needed.
- Use the Raptor Bench desktop installation with Tk, Pillow and OpenCV. In the camera station, stop observation and select **Camera setup → Calibrate stereo pair…**. You can also run `python calibrate_pair.py` from the application folder. Close other software using the camera first.

## Collect and fit

1. Choose **Save board**. Open the resulting SVG in a browser. Print it on a flat sheet, preferably landscape A4 without margins, page headers or footers. Use the same scale along both axes. Attach the print to a rigid flat backing. It has 10 by 7 squares and 9 by 6 inner corners.
2. Measure the actual print. The distance between the first and last **inner** corners along a row spans eight squares. Divide that distance by eight. Check the same value vertically using five squares. If the results disagree materially, reprint without stretching. Enter the actual **one-square** size and the physical distance between the lens centres, both in millimetres. Neither field takes pixels.
3. Choose an empty photo folder. Enter the camera number and a combined image size supported by the device. Select **Capture pairs**. For 2560 × 720, each eye must be 1280 × 720. If the requested size is unavailable, choose a supported mode and recalibrate at that resolution.
4. Save 25–35 pairs using **Save pair**, then **Done**. Hold the board still for each capture. Move it between photos, covering the image centre, corners and edges. Vary distance and tilt it in both axes. Keep all corners visible in both views. Aim for the board to fill roughly a third to two thirds of each view. Avoid glare, motion blur, repetitive backgrounds and extreme angles.
5. For existing pairs, skip capture and choose the folder of raw, unscaled side-by-side PNG, JPEG or BMP images. Use one size and one device throughout. The folder should contain only calibration photos. Confirm hardware synchronization and left-first order. Choose **Fit and save…** and a new JSON filename.
6. In the camera station, select the new JSON under **Stereo calibration**. Open the same raw left-right source at the calibrated size. The profile includes the camera matrices and the derived measurement settings. The station reconstructs both alignment maps and applies them before finding the bird in the left view. This profile is for the station only. ZED recording review has a separate depth pipeline.

## What the checks mean

The wizard needs at least 20 usable, distinct pairs. Every fifth accepted pose is reserved for an independent image-alignment check. It rejects insufficient pose variation, implausible lens order, baseline disagreement over 12%, calibration RMS at or above 1 pixel, or large held-out residuals. The vertical residual is the difference in row position between corresponding corners. The horizontal check projects the board from its estimated left-camera pose into the right image. Its 95th-percentile residual plus a pixel-rounding allowance informs the provisional disparity error. The algorithm uses the calibrated baseline, with the physical measurement as a consistency check.

These are software rejection thresholds. Passing them does not establish a physical range error, time synchronization, wildlife-safe distance or usable obstacle detection. Integer disparity estimates become especially sensitive to single-pixel errors at longer distances. A sharp nearby board and a distant small bird present very different measurement problems.

## Independent tape-measure test

1. Print **Range_panel.svg** in landscape orientation. This is a separate irregular texture, not the checkerboard used in fitting. Use a larger textured surface if the printed pattern cannot cover the central area of the image. Keep the surface flat and perpendicular to the camera. Minimize reflections.
2. In **Camera + PX4 USB**, load the fitted JSON and use **Preview only** to centre the panel. Make sure the textured area covers the central 51 × 51 pixels in the rectified left view and appears in both eyes. Stop observation before using the camera in the next step.
3. Tape-measure from the midpoint of the two lenses to the centre of the panel. In the main window choose **Test a distance → USB stereo**. Use the same camera number and calibration JSON. Enter that measured distance in metres and the number of frames. Leave the panel and camera stationary. Choose **Start board camera**.
4. The app discards the first 10 frames and attempts to match the central region of each remaining pair. It reports the fraction of frames with a usable estimate, median absolute error and the 95th percentile of absolute error. It writes observations.csv, reference.csv and report.json in a fresh folder. Data from a missing frame cannot contribute a small error. They reduce coverage.
5. Repeat at several independently measured distances under representative lighting. Judge coverage and measurement error together. Record model detection quality separately. Do not generalize a board result to a distant bird, flight conditions or obstacle detection.

The test does not use a bird model or issue aircraft commands. The app cannot verify that the textured surface truly covers the intended area. An aligned background can still give a convincing but incorrect reading.
