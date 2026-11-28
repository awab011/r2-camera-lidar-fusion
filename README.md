# R2 Perception: Camera–LiDAR Fusion for ABU Robocon 2026

> **The camera knows _what_. The LiDAR knows _where_. Fusion gives you both.**

ROS 2 perception stack for **R2**, UTM Robotics Club's autonomous robot at
**ABU Robocon 2026 "Kung Fu Quest" (Hong Kong)**. It detects Kung Fu Scrolls (KFS)
with a camera, measures their 3D position with a Livox Mid-360 LiDAR, and maps each
one to a block in the Meihua Forest or a slot on the Tic-Tac-Toe rack in real time.

<!-- TODO: replace with the full-resolution original -->
![Fusion output](docs/fusion_output.png)

---

## How it works

```mermaid
flowchart LR
    CAM[USB camera<br/>1280x720] --> DET[kfs_camera_node<br/>YOLO + tracker + authenticity vote]
    LID[Livox Mid-360] --> FUS
    DET -- /kfs/detections --> FUS[kfs_fusion_node]
    CAM -- /camera1/image_raw --> FUS
    LOC[r2_localization_node<br/>map to imu TF] -- /r2/map_pose --> FUS
    FUS -- /r2/forest/confirmed_grid --> OUT[Mission logic]
    FUS -- /r2/arena/status --> OUT
```

1. **Detect (camera knows WHAT).** A YOLO model finds `BLUE_KFS` / `RED_KFS`.
   Each detection is tracked (ByteTrack by default, StrongSORT optional) and a second
   classifier votes on whether it is a **Fake**, **R1** or **R2** KFS. A class is only
   published once enough votes agree.
2. **Project (LiDAR knows WHERE).** LiDAR points are transformed into the camera frame
   using the camera–LiDAR extrinsic calibration and projected onto the image with the
   camera intrinsics.
3. **Select.** Only points that land inside a (slightly padded) detection box are kept,
   then filtered to the nearest depth cluster so the wall behind the KFS is ignored.
4. **Localize.** The cluster centroid is moved from the robot frame into the world frame
   using the robot pose, then snapped to the nearest forest block or rack slot.
5. **Publish.** Class + position + block/slot, as JSON (forest) or `r2_msgs/ArenaStatus`
   (arena), plus a debug image.

---

## Packages

| Package | Type | Contents |
|---|---|---|
| `src/r2` | `ament_python` | Detection, LiDAR preprocessing, fusion and localization nodes |
| `src/r2_msgs` | `ament_cmake` | Custom messages: `ArenaStatus`, `KfsSlot`, `CustomMsg` |

### Nodes

| Executable | Source | Subscribes | Publishes |
|---|---|---|---|
| `kfs_camera_node` | `kfs_camera_detection.py` | camera device (OpenCV) | `/kfs/detections`, `/kfs/debug_image`, `/camera1/image_raw` |
| `kfs_fusion_node` | `lidar_camera_fusion.py` | `/livox/lidar`, `/kfs/detections`, `/camera1/image_raw`, `/r2/map_pose` | `/r2/forest/confirmed_grid`, `/r2/arena/status`, `/kfs/fusion_debug`, `/kfs/distances`, `/r2/rack_markers` |
| `lidar_preprocess_node` | `lidar_preprocessing.py` | `/livox/lidar`, `/r2/pose` | `/r2/lidar/preprocessed` |
| `r2_localization_node` | `r2_localization.py` | TF `map → imu` (from LiDAR SLAM) | `/r2/pose`, `/r2/map_pose` |
| `r1_localization_node` | `r1_localization.py` | preprocessed cloud | `/r1/position`, `/r1/status`, debug clouds/markers |

**LiDAR preprocessing:** voxel downsample (3 cm) → field range filter → RANSAC ground
removal → statistical outlier removal.

### Helpers (`src/r2/r2/helpers`)

- `pt_to_engine.py`: export YOLO `.pt` to TensorRT `.engine` (fp32 / fp16 / int8)
- `tune_config.py`: interactive sliders to tune preprocessing on `gamefield.pcd`
- `pcd_view.py`: quick point-cloud viewer

---

## Hardware

| Part | Notes |
|---|---|
| Livox Mid-360 | Mounted 0.80 m high, 15° forward tilt, Ethernet via `livox_ros_driver2` |
| Global-shutter USB camera | 1280×720 |
| Laptop | Ubuntu 22.04, ROS 2 Humble, NVIDIA GPU (RTX 3060 used) |

## Requirements

- ROS 2 Humble, `livox_ros_driver2`
- ROS packages: `cv_bridge`, `vision_msgs`, `visualization_msgs`, `tf2_ros`, `sensor_msgs_py`
- Python: `numpy`, `opencv-python`, `open3d`, `pyyaml`, `torch`, `ultralytics`, `strongsort`
- A LiDAR SLAM / odometry source publishing the `map → imu` transform

<!-- TODO: pin versions in a requirements.txt -->

## Build

```bash
mkdir -p ~/r2_ws && cd ~/r2_ws
git clone <this-repo-url> src_repo
ln -s $PWD/src_repo/src src
colcon build --symlink-install
source install/setup.bash
```

## Calibration

Fusion needs two files:

1. **Camera intrinsics** (`camera_yaml`): standard ROS camera calibration YAML
   (`camera_matrix`, `distortion_coefficients`), calibrated at 1280×720.
2. **Camera–LiDAR extrinsics** (`calib_json`): produced with
   [koide3/direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration).
   The node reads `results.T_lidar_camera_matrix` (4×4) or the legacy
   `results.T_lidar_camera` quaternion. If neither is present it falls back to a
   hard-coded default and prints a warning.

<!-- TODO: add example calib.json and camera_calibration.yaml under config/ -->

## Run

```bash
# 1. LiDAR driver + SLAM (publishes /livox/lidar and the map -> imu TF)
# 2. Camera detection + fusion + localization
ros2 launch r2 test_fusion.launch.py playing_as:=Red starting_zone:=Default
```

Key parameters can be overridden at launch, e.g.:

```bash
ros2 run r2 kfs_fusion_node --ros-args \
  -p calib_json:=$PWD/config/calib.json \
  -p camera_yaml:=$PWD/config/camera_calibration.yaml \
  -p in_arena:=false
```

Field geometry (block spacing, rack slot heights, assignment distances, depth margin)
lives in `FusionConfig` at the top of `lidar_camera_fusion.py`.

## Tests

```bash
colcon test --packages-select r2 && colcon test-result --verbose
```

`test_lidar_camera_fusion.py` covers the grid assignment and point/bbox helpers.

## Results

<!-- TODO: fill in -->
- Detector: YOLO trained on ~2,000 labelled KFS images (mAP50 ≈ 0.98)
- Fusion rate: ~10 Hz on the competition laptop
- Used live at ABU Robocon 2026, Hong Kong

---

## Project status / TODO

- [ ] **Weights:** add download link and file names (`weights/README.md`)
- [ ] **Hard-coded paths:** replace `/home/utmrbc/...` defaults in `kfs_camera_detection.py`
      (lines ~105–109, 507), `lidar_camera_fusion.py` (~397) and all launch files with
      package-relative paths or launch arguments
- [ ] **Example config:** add `config/calib.json` and `config/camera_calibration.yaml`
- [ ] **Missing module:** `setup.py` registers `kfs_lidar_node = r2.kfs_lidar_detection:main`
      but that file is not in the repo (it was merged into the fusion node). Remove the
      entry point, and drop `kfs_lidar_node` from `r2_demo4.launch.py`
- [ ] **External dependency:** `r2_demo4.launch.py` starts `aggregator_node` (CAN bridge),
      which is not part of this repo. Remove it from the launch file or document it
- [ ] **Docstring vs code:** the fusion node's docstring says it uses
      `/r2/lidar/preprocessed` and `/r2/pose`, but the code subscribes to `/livox/lidar`
      and `/r2/map_pose`. Pick one and make them match
- [ ] **Debug image dump:** `kfs_camera_detection.py` writes samples to
      `/home/utmrbc/auth_samples/`. Make the folder a parameter, off by default
- [ ] **Package metadata:** fill in `description` and `license` in `package.xml` and `setup.py`
- [ ] **License:** choose one (e.g. MIT / Apache-2.0) and add `LICENSE`
- [ ] **Media:** add `docs/fusion_output.png` and a short demo GIF/video
- [ ] **requirements.txt** with pinned versions
- [ ] Confirm with UTMRBC that this code can be published

## Credits

Built by **Awab Ismail** (Programming Head, UTMRBC 2025–2026) with the UTM Robocon team.

- Camera–LiDAR calibration: [direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration) by Kenji Koide
- Detection: [Ultralytics YOLO](https://github.com/ultralytics/ultralytics)
- LiDAR driver: [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)
