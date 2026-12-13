# Camera

Downward camera: calibration and localisation.

## Constraints

- **Latency: under 150 ms per frame on the Raspberry Pi 5.**
- **Lighting robustness**: must work under glare and in low light.
- **Accuracy: 3 mm is sufficient** — no need for anything more precise.

The implementation choices are consequences of these, not requirements: the
1.5 mm/px grid and 0.85 crop are what fit the latency budget at 3 mm, and the
high-pass + CLAHE normalisation is what delivers lighting robustness.

## Hardware and files

- OV9281 mono, 1280×800, driven through **libcamera** on the Pi 5.
- `data/OV9281_1280_800.yaml` — OpenCV intrinsics.
- `data/FieldBW.png` — top-down map, **1.00000 px/mm**, 2000×3000 mm, origin at
  image centre, greyscale. Rendered from the print file (`table.svg`, Inkscape,
  3000×2000 mm) at 1 px/mm, rotated 90° CCW, desaturated — so it is the printed
  vinyl, metric by construction: the landmark tags land at exactly
  (±400, ±900) mm.

## Localisers

`Cam::workerLoop` runs both; use `cameraToRobot()` for the robot pose. `Cam` owns
the capture device through the `CaptureDevice` interface (V4L2 on x86_64,
libcamera on the Pi), so it never sees the backend; `ArucoDetector` only takes a
grayscale frame and returns the markers.

- **ArUco** (`ArucoDetector`): tags **20–23**, 100 mm, at (±400, ±900) mm. One
  tag is enough (averaged if several); a single tag is only good to ~5–15 mm.
- **Features** (`FeaturesLocalizer`), per frame:
  1. one folded capture→patch `remap` (undistort + ground warp, precomputed);
  2. crop to `kPatchCrop` of the footprint (it is ~45 % black);
  3. illumination normalise — box high-pass + CLAHE, on map *and* patch;
  4. AKAZE (MLDB 486, 2 scale layers) at `kAkazeThreshold`;
  5. match against the odometry-prior window (BF + ratio + mutual);
  6. RANSAC partial affine, gated by min inliers, scale, inlier span and
     heading vs the prior — prefer no fix over a wrong one.

Filter **after** the warp: a fixed kernel only has uniform scale there.

## `calibrateCamera()`

Manual (`calibration.cpp`): the robot rotates in place to view the two
colour-side tags, then logs the camera offset (x, y, a), height and Euler
rotation. Run after moving the camera; update `OFFSET_CAM_*` from the output.

## Tests

`tests/data/{aruco_loc,features,aruco_blocs}`; `./build.sh test` (or
`robot_tests aruco|features`). The localiser tests are strict: **every** capture
must localise (**features 42/42**, **ArUco 11/11**), so a single miss is a
failure. `tests/data/features_no_field` holds two bare-table frames deliberately
not in the set — they show only a sliver of field, where a fix cannot be
supported.

The `aruco_blocs` captures exercise the stone placement: flat stones (level 0),
a single vertical stone, a three-stone wall (levels 0–2) and a door (two vertical
pillars + a level-3 lintel). Each capture carries its expected stones; every
visible face must match exactly one and every stone must be seen (camera height
and pitch come from the filename).

The features test runs whole-map (no prior); without a prior the near-symmetric
field texture admits a 180° mise-match, so one of the fixes is one. The test
checks coverage, not pose sanity.
