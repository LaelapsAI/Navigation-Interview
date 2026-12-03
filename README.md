# Ground segmentation / traversability exercise

A recorded run of a quadruped robot (2 min 20 s, 5 GB) and a ROS 2 Humble workspace to work on it.
The task is in [TASK.md](TASK.md). This file is how to get running.

## Get started

```bash
# 1. the bag (1.8 GB compressed -> 5.1 GB), once
tar --zstd -xf ground_seg_20261202_130740.tar.zst -C data/        # gives data/ground_seg_20261202_130740/

# 2. the workspace
docker compose build                       # ~5 min, once
docker compose run --rm ws                 # a shell: ROS sourced, ./data at /data, ./ws/src live-mounted

# in the shell (open more with `docker compose run --rm ws` in other terminals)
play                                       # the bag, looping, publishing /clock
ros2 run candidate segmenter --ros-args -p use_sim_time:=true      # your node
rviz                                       # linux with X11: `xhost +local:` first
```

No X11 (macOS, Windows, remote)? `docker compose up foxglove` and open Foxglove at `ws://localhost:8765`.
To bake the bag into an image instead of mounting it: `docker build --target with-data -t ground-seg:data .`

Everything runs with `use_sim_time:=true`. Don't use `ros2 bag play --start-offset`: it drops the one-shot
`/tf_static` and the sensor frames never appear. Seek with `-r`, or start the player and wait.

Offline, with no ROS graph (notebooks, quick experiments): [`tools/bag_reader.py`](tools/bag_reader.py)
gives clouds, images and a TF lookup as numpy.

## What is in the bag

| Topic | Type | Rate | Notes |
|---|---|---|---|
| `/platform/points/fused` | PointCloud2 | 5.2 Hz | ~77k pts, fields `x y z intensity ring(u16) timestamp(f64)`, frame `front_lidar_link`. Two lidars merged into one frame. |
| `/platform/camera/front/image_raw` | Image bgr8 | 4.7 Hz | 1280x720, fisheye |
| `/platform/camera/front/camera_info` | CameraInfo | 5 Hz | `equidistant` model (k1..k4 in `d`) |
| `/tf`, `/tf_static` | TF | 550 Hz | see below |
| `/perception/fused/ground_points`, `/obstacle_points` | PointCloud2 | 8.8 Hz | **baseline output**, `base_link`, xyz only |
| `/local_costmap/costmap` | OccupancyGrid | 2.5 Hz | baseline, `map` frame, 160x160 at 5 cm |
| `/global_costmap/costmap` | OccupancyGrid | 0.8 Hz | baseline, 1774x9001 at 5 cm (large) |

The baseline topics are what the existing pipeline produced on this run. They are there to compare against, not as ground truth.

**Frames:** `map -> odom -> base_link -> {front_lidar_link, camera_link -> front_camera_optical_frame, leg joints}`.
Things worth knowing before you start:
- The lidar is mounted rotated 90 degrees: its z axis points forward. Transform to `base_link` (x forward, z up) before doing anything with heights.
- `odom -> base_link` has roll and pitch (pitch reaches about +/-28 degrees on the slopes and stairs) but its **z is always 0**:
  there is no height estimate. Height has to come from the lidar.
- There is no IMU topic and no `/joint_states` topic; the leg joint angles are only in `/tf`.
- The camera-to-lidar extrinsics are in `/tf_static`. Treat them as approximate.

## Layout

```
TASK.md, README.md          the task and this file (also at /ws/ in the container)
Dockerfile, compose.yaml    the environment (ROS Humble, rviz2, foxglove, PCL, grid_map, numpy/scipy/open3d/opencv)
ws/src/candidate/           a ROS node with the plumbing done (TF, topics); `segment()` is yours to write
tools/bag_reader.py         bag -> numpy, no ROS graph
rviz/ground_seg.rviz        raw cloud, baseline vs candidate ground/obstacles, costmaps, camera
scripts/play, scripts/rviz  helpers (on PATH inside the container)
data/                       the bag (git-ignored)
```
