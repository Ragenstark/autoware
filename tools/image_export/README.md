# Autoware six-camera dataset export

`export_autoware_dataset.py` reads a ROS 2 MCAP bag and exports six cameras and odometry into fixed-length clips. It reads the original bag directly. The defaults skip the first 6 seconds and export six 20-second clips at 20 FPS. The requested range is `[6, 126)` seconds after the start recorded in `metadata.yaml`.

## Requirements

Use the Autoware ROS 2 Jazzy devcontainer with the MCAP storage plugin, `nav_msgs`, `rclpy`, and `rosbag2_py`. The exporter reads `safead_ros2_msgs/msg/RawImage` from serialized data, so it can run without the SafeAD Python message package. It supports four 8-bit Bayer patterns and preserves each camera's recorded resolution and distortion.

The exporter also needs FFmpeg with `libx264`, FFprobe, and Python packages `numpy`, `opencv` (`cv2`), `scipy`, `PyYAML`, and `pyarrow`. For the supplied devcontainer, install the tested PyArrow version into the writable workspace if PyArrow is missing.

```bash
cd /home/aw/autoware
source /opt/ros/jazzy/setup.bash
python3 -m pip install --target "$PWD/.autoware-export-deps" 'pyarrow==19.0.1'
export PYTHONPATH="$PWD/.autoware-export-deps${PYTHONPATH:+:$PYTHONPATH}"
python3 -c 'import cv2, numpy, pyarrow, rosbag2_py, scipy, yaml'
command -v ffmpeg ffprobe
```

## Export the recorded bag

Run this from the repository root in the same shell after loading the ROS environment. The bag directory is `data/bags/autowareRecord1`. If `data/dataset` already exists, use a new path such as `data/dataset_new` for the export.

```bash
python3 tools/image_export/export_autoware_dataset.py \
  data/bags/autowareRecord1 data/dataset \
  --trim-start 6 --clip-seconds 20 --num-clips 6 --fps 20
```

## Output

The example writes `data/dataset/inference_samples.json` and six clip directories under `data/dataset/clips/`, starting at `clip_000001`. Each clip contains one H.264 MP4 and one `.timestamps.parquet` per camera, plus `egomotion.parquet`. The devcontainer mounts the repository at `/home/aw/autoware`, so the export is also available under `data/` in the host checkout.

| ROS camera | Filename stem |
| --- | --- |
| `camera_fl` | `camera_cross_left_120fov` |
| `camera_f` | `camera_front_wide_120fov` |
| `camera_fr` | `camera_cross_right_120fov` |
| `camera_bl` | `camera_rear_left_120fov` |
| `camera_br` | `camera_rear_right_120fov` |
| `camera_fz` | `camera_front_tele_60fov` |

The camera names use the requested dataset slots. The exporter omits `camera_b`. It assigns messages to clips using the ROS acquisition stamps. For each clip, the output includes the following fields.

- `timestamp` is the microsecond offset from the same clip boundary across all six cameras and odometry.
- `timestamp_ns` preserves the absolute ROS header stamp in nanoseconds. `bag_timestamp_ns` preserves the receive time recorded in the bag.
- `frame_index` starts at zero in each video. Each timestamp row corresponds to one decoded frame.
- `egomotion.parquet` uses `/localization/kinematic_state` for pose and velocity and derives acceleration and curvature from the odometry. Frame IDs and the clip origin in nanoseconds are stored in the Parquet metadata.
- `inference_samples.json` contains `clip_id` and `t0_us` for valid one-second anchors. An anchor selects four distinct frames per camera at or before four 100 ms sample times ending at `t0_us`. It requires at least 1.9 seconds of odometry history and 6.4 seconds of future odometry. Short clips can have no valid anchors.
