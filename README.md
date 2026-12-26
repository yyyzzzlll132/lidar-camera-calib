# LiDAR-Camera Extrinsic Calibration (Interactive)

[![Tests](https://github.com/yyyzzzlll132/lidar-camera-calib/actions/workflows/tests.yml/badge.svg)](https://github.com/yyyzzzlll132/lidar-camera-calib/actions/workflows/tests.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.8+](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](https://www.python.org/)

A small toolkit to visually refine the extrinsic between a 3D LiDAR and a
camera. It projects a single LiDAR scan into the camera image, colors the
points by depth (near = red, far = blue), and lets you adjust the 6-DoF
transform — and optionally the distortion coefficients — with the keyboard in
real time until the points sit on the corresponding objects. Press `Esc` to
print the resulting `manual_T`.

![demo](docs/demo.jpg)

*Synthetic demo frame (`examples/demo_frame`, no ROS or bag needed). The
colored dots are the LiDAR point cloud projected with `examples/demo_calib.json`
— they land exactly on the rendered objects.*

## Features

- **Offline / online**: use `image.jpg + cloud.npy` extracted from a bag, or
  subscribe to live ROS 1 topics.
- **Pinhole and fisheye**: `plumb_bob` (k1, k2, p1, p2, k3) and `equidistant`
  (Kannala-Brandt k1..k4).
- **Interactive tuning**: translation + rotation with coarse/fine steps;
  optional distortion coefficient adjustment; optional `--fix-rotation` for
  an ideal level forward-facing mounting.
- **Frame extraction**: `extract_frame.py` picks the best-synchronized pair
  from a rosbag.
- **Quantitative evaluation**: `eval_extrinsic_edge.py` projects LiDAR
  depth-discontinuity points onto image Canny edges and reports pixel errors.
- **Self-contained demo + unit tests**: try the tool without ROS or data.
- No ROS dependency for the offline interactive mode.

中文说明见 [README.zh-CN.md](README.zh-CN.md)。

## Requirements

- Python 3.8+.
- Offline mode: `numpy`, `opencv-python` (`pip install -r requirements.txt`).
- Online mode / `extract_frame.py` / `eval_extrinsic_edge.py`: ROS 1 Noetic
  Python packages (`rospy`, `rosbag`, `cv_bridge`, `sensor_msgs`). Use the
  system Python (`/usr/bin/python3`) with `/opt/ros/noetic/setup.bash` sourced.
- A display for the interactive window (Linux/X11 tested). On headless
  machines use `--preview-out` to render one frame to a file.

## Installation

```bash
git clone https://github.com/yyyzzzlll132/lidar-camera-calib.git
cd lidar-camera-calib
pip install -r requirements.txt
```

## Quick start: synthetic demo (no ROS)

```bash
# 1. (optional) regenerate the demo frame + demo_calib.json
python3 examples/make_demo_frame.py

# 2. run the interactive tool
./run_calib_interactive.sh --frame examples/demo_frame \
    --calib-json examples/demo_calib.json

# or directly
python3 interactive_calib.py --offline-dir examples/demo_frame \
    --calib-json examples/demo_calib.json

# headless preview (writes one rendered frame and exits)
python3 interactive_calib.py --offline-dir examples/demo_frame \
    --calib-json examples/demo_calib.json --preview-out preview.jpg
```

Move the transform with the keyboard and watch the projected points slide off
the objects; press `R` to reset, `Esc` to print the final `manual_T`.

## Real-data workflow

### 1. Prepare `calib.json`

```bash
cp calib.example.json calib.json
```

Fill in your camera intrinsics and an initial extrinsic. See
[calib.json format](#calibjson-format) below. `calib.json` is in
`.gitignore`; keep your own calibrations out of the repository.

### 2. Extract a synchronized frame from a bag (ROS 1)

```bash
source /opt/ros/noetic/setup.bash
/usr/bin/python3 extract_frame.py --bag your.bag \
    --image-topic /usb_cam0/image_raw \
    --cloud-topic /point_cloud_raw \
    --out frame
```

Without `--time`, the script scans the bag and picks the image/cloud pair with
the smallest timestamp difference. With `--time 5.0` it picks the pair closest
to 5 s after the bag start.

Output: `frame/image.jpg`, `frame/cloud.npy` (Nx3 float32, LiDAR frame) and
`frame/meta.json`.

### 3. Interactive adjustment

```bash
./run_calib_interactive.sh --frame frame
# or: python3 interactive_calib.py --offline-dir frame --calib-json calib.json
```

Projected points are colored by depth (near red, far blue). Align them with
the real objects (cones, walls, poles, ...), then press `Esc`.

### 4. Use the result

The tool prints:

```
manual_T (lidar -> camera, paste into your launch/config):
  [tx, ty, tz, qx, qy, qz, qw]
```

The convention is `p_cam = R * p_lidar + t`, quaternion `(x, y, z, w)`.
Pass it to your fusion/coloring node, or evaluate it quantitatively (below).

### Online mode (ROS 1)

```bash
# terminal 1
rosbag play --loop your.bag
# terminal 2
source /opt/ros/noetic/setup.bash
./run_calib_interactive.sh --online \
    --image-topic /usb_cam0/image_raw \
    --point-topic /point_cloud_raw \
    --calib-json calib.json \
    --manual-t "[tx,ty,tz,qx,qy,qz,qw]"
```

## Controls

| Key | Action |
|---|---|
| `A` / `D` | camera X translation (coarse 0.02 m / fine 0.005 m) |
| `Q` / `E` | camera Y translation |
| `W` / `S` | camera Z translation |
| `Left` / `Right` | yaw around Z (coarse 0.5° / fine 0.1°) |
| `Up` / `Down` | pitch around Y |
| `Z` / `C` | roll around X |
| `P` | cycle projected point size (0 = single pixel, 1..4 = larger dots) |
| `1`..`5` | select distortion coefficient (equidistant: k1..k4; plumb_bob: k1, k2, p1, p2, k3) |
| `[` / `]` | decrease / increase the selected distortion coefficient (coarse 0.005 / fine 0.0005) |
| `0` | reset distortion coefficients |
| `+` / `-` / `=` | toggle coarse / fine step |
| `R` | reset all corrections (translation, rotation, distortion) |
| `Esc` | quit and print `manual_T` (`q` is a translation key, not quit) |

Arrow keys are the OpenCV/X11 key codes (tested on Linux). With
`--fix-rotation` the rotation is locked to `R_x(90°)` in the LiDAR frame (ideal
level forward mounting) and only translation is adjustable.

## `calib.json` format

```json
{
  "camera": {
    "camera_model": "plumb_bob",
    "intrinsics": [fx, fy, cx, cy],
    "distortion_coeffs": [k1, k2, p1, p2, k3]
  },
  "meta": {
    "image_topic": "/usb_cam0/image_raw",
    "points_topic": "/point_cloud_raw"
  },
  "results": {
    "T_lidar_camera": [tx, ty, tz, qx, qy, qz, qw]
  }
}
```

- `camera_model`: `plumb_bob` (5 distortion coefficients, OpenCV convention) or
  `equidistant` (4 coefficients `[k1, k2, k3, k4]`, Kannala-Brandt fisheye).
- `intrinsics`: `[fx, fy, cx, cy]` in pixels, matching the image resolution.
- `T_lidar_camera`: **LiDAR → camera**, `p_cam = R * p_lidar + t`.
  Quaternion order is `(x, y, z, w)`.
- The `meta` block is optional and only informational.
- The `results` layout is compatible with the JSON output of
  [koide3/direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration)
  (whose `results.T_lidar_camera` is already lidar→camera).
- If your calibration tool gives the **inverse** (camera → LiDAR), invert it
  before writing `T_lidar_camera`:

```python
import numpy as np
from calib import pose_vector_to_matrix, matrix_to_pose_vector

vec_cam_to_lidar = [...]  # from your tool

T = np.linalg.inv(pose_vector_to_matrix(vec_cam_to_lidar))
print(matrix_to_pose_vector(T).round(6).tolist())  # paste into T_lidar_camera
```

## CLI reference

### `interactive_calib.py`

| Option | Default | Meaning |
|---|---|---|
| `--calib-json` | `./calib.json` | intrinsics + initial extrinsic |
| `--manual-t` | from `calib.json` | initial `[tx,ty,tz,qx,qy,qz,qw]` |
| `--offline-dir` | — | read `image.jpg` + `cloud.npy` from this directory |
| `--image-topic` | `/usb_cam0/image_raw` | online camera image topic |
| `--point-topic` | `/point_cloud_raw` | online PointCloud2 topic |
| `--max-depth` | `20.0` | depth used to normalize the color map (m) |
| `--view-width` | `1280` | displayed image width (px) |
| `--point-size` | `1` | projected point size (0 = single pixel) |
| `--dist-k` | from `calib.json` | initial distortion coefficients (comma/space separated) |
| `--fix-rotation` | off | lock rotation to `R_x(90°)`, translation only |
| `--preview-out` | — | render one frame to an image file and exit (no GUI) |

### `extract_frame.py` (ROS 1)

| Option | Default | Meaning |
|---|---|---|
| `--bag` | required | input rosbag |
| `--time` | auto | target time (s); omitted = best synchronized pair |
| `--out` | `<repo>/frame` | output directory |
| `--image-topic` | `/usb_cam0/image_raw` | camera image topic |
| `--cloud-topic` | `/point_cloud_raw` | PointCloud2 topic |

### `eval_extrinsic_edge.py` (ROS 1)

| Option | Default | Meaning |
|---|---|---|
| `--bag` | required | input rosbag |
| `--calib-json` | `<repo>/calib.json` | intrinsics/distortion |
| `--manual-t` | from `calib.json` | extrinsic to evaluate |
| `--dist-k` | from `calib.json` | override distortion coefficients |
| `--max-frames` | `8` | number of scans to evaluate |
| `--max-dist-px` | `30` | residual outlier threshold (px) |
| `--min-height` | `0.30` | keep points above ground by this height (m, assumes +z up) |
| `--out-vis` | `eval_vis.jpg` | output visualization |

## Quantitative evaluation

`eval_extrinsic_edge.py` estimates the error without a calibration target:

1. Build a range image from the LiDAR scan in its own polar grid and select
   depth-discontinuity points (object silhouettes). This selection uses no
   extrinsic, so it does not bias the result.
2. Remove ground points.
3. Project the edge points into the image using the extrinsic and intrinsics.
4. Compute each projected point's distance to the nearest Canny edge via a
   distance transform.
5. Report mean / RMS / median / P95 in pixels and an approximate angular error
   (`px / f`).

```bash
python3 eval_extrinsic_edge.py --bag your.bag \
    --image-topic /usb_cam2/image_raw --cloud-topic /point_cloud_raw \
    --calib-json calib.json \
    --manual-t "[tx,ty,tz,qx,qy,qz,qw]" \
    --out-vis eval_vis.jpg
```

The visualization marks Canny edges in green, projected points within 3 px in
red, and larger residuals in magenta.

## How it works

- The current transform is `T = T_correction @ T_base`, where `T_base` comes
  from `--manual-t` or `calib.json`; the keyboard modifies `T_correction`
  (translation, rotation in camera axes, optional distortion coefficients).
- LiDAR points are transformed to the camera frame (`p_cam = T * p_lidar`),
  kept when `z > 0`, and projected with `K` and the selected distortion model.
- Colors map depth to a red→blue gradient; the HUD shows the current
  correction and distortion coefficients.
- Pressing `Esc` composes `T`, converts it to `[tx, ty, tz, qx, qy, qz, qw]`
  and prints it.

## Troubleshooting

| Problem | Fix |
|---|---|
| `ModuleNotFoundError: cv2` | `pip install -r requirements.txt`, or use a Python that has OpenCV |
| `--help` of `extract_frame.py` fails | it should not require ROS; make sure you use the updated script (ROS imports are lazy) |
| `ModuleNotFoundError: rosbag` / `cv_bridge` | source `/opt/ros/noetic/setup.bash` and use `/usr/bin/python3` |
| conda Python cannot import ROS | run with `PYTHON=/usr/bin/python3 ./run_calib_interactive.sh ...` |
| `cv2.imshow` fails / no display | use `--preview-out out.jpg` (headless), or check `DISPLAY` |
| arrow keys do not rotate | Linux/X11 key codes are used (81–84); try `--fix-rotation` or adjust translation, see **Controls** |
| points do not appear | check `T_lidar_camera` is LiDAR→camera, `z > 0`, intrinsics match the image resolution, and `camera_model` matches the distortion vector |
| projection moves the wrong way | the keyboard correction is in the camera frame; check the convention in **`calib.json` format** |
| slow with many points | use `--point-size 0` (vectorized single-pixel rendering) |

## Repository layout

```
lidar-camera-calib/
├── interactive_calib.py        # interactive projection + keyboard tuning
├── extract_frame.py            # ROS 1: extract image + cloud from a bag
├── eval_extrinsic_edge.py      # ROS 1: quantitative edge-alignment evaluation
├── run_calib_interactive.sh    # offline/online launcher
├── calib.example.json          # template calib.json
├── calib/
│   ├── calib_loader.py         # transform helpers + calib.json loader
│   └── projection.py           # plumb_bob / equidistant projection
├── examples/
│   ├── make_demo_frame.py      # synthesize a demo frame + demo_calib.json
│   ├── demo_frame/             # image.jpg, cloud.npy, meta.json
│   └── demo_calib.json
├── tests/
│   ├── test_calib.py           # calibration math and synthetic demo
│   └── test_frame_pairing.py   # timestamp-pair selection
├── docs/demo.jpg               # screenshot of the synthetic demo
├── requirements.txt
├── LICENSE                     # MIT
└── .github/workflows/tests.yml # CI: unit tests on Python 3.8 / 3.10 / 3.12
```

## License

MIT — see [LICENSE](LICENSE).

## Acknowledgements

- The `calib.json` layout follows the output of
  [koide3/direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration).
- Built with ROS 1 Noetic, OpenCV and NumPy.
