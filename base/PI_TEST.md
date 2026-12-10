# Camera test on the Pi

Do the steps in order and stop at the first one that fails. Set up the Pi first
([SETUP.md](SETUP.md) sections 1-3: OS, camera overlays, packages).

**Bring:** the Pi, both OV9281 cameras and cables, an 850 nm LED powered on its own (with a
resistor), a flat printed checkerboard with 10 x 7 squares, and a ruler.

All commands run from the repo root.

## 1. Cameras are visible

    rpicam-hello --list-cameras

Expect 2 cameras. If not, check the cables and `/boot/firmware/config.txt`.

## 2. Get the code and build it

    git fetch && git checkout CameraVisionDev && git pull
    cmake -S base -B base/build
    cmake --build base/build --target syndex_capture_test syndex_calibrate

The camera code has never been compiled against libcamera. If it fails, save the whole output.

## 3. Take one picture pair

Turn the LED on, hold it above both cameras (about 30 cm), then:

    ./base/build/syndex_capture_test

Check:

- `left.png` and `right.png` are mostly black with a small white dot.
- One LED candidate is reported for each image.
- Cover one camera and run again: the covered one must be the image you expect. If left and right
  are swapped, note it.
- The left/right time difference is under 5 ms. Write it down.

Tune with `./base/build/syndex_capture_test <exposureUs> <gain>`:

| What you see | Try |
|---|---|
| No dot, or brightest pixel under 200 | `300 1.0`, then `1000 2.0` |
| A large flat white patch | `50 1.0` |
| Extra candidates (lamps, windows) | shorter exposure, or turn off the source |

## 4. Calibrate

Measure one checkerboard square in millimeters (do not trust the print scale).

    mkdir -p calib_images
    ./base/build/syndex_calibrate capture calib_images
    ./base/build/syndex_calibrate solve calib_images 9 6 <squareMm> base/calibration/stereo.yml

During capture, take about 20 pairs, holding the board still each time, at different distances,
angles and positions, fully visible to **both** cameras.

If the board is too dark, add light or pass a longer exposure:
`capture calib_images 30000 4.0`. If the cameras have an 850 nm filter, room light will not be
enough: use sunlight or an IR lamp.

Good result: reprojection error below 0.5 px and a baseline close to 40 mm.

## 5. What to report back

- Output of steps 1, 3 and 4 (and any build errors).
- `left.png` and `right.png`.
- The exposure and gain that worked.
