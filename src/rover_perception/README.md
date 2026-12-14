# rover_perception

🤖 **Perception of the rover (Python package): coloured samples, seen by both cameras with the same
detector node, and the ArUco markers of the container, seen by Armando's camera through the
official `aruco_ros`.**

![Debug images of the two sample detectors, from a recorded mission](../media/results_cameras.png)

Dependencies: `rclpy`, `cv_bridge`, `image_geometry`, `message_filters`, `tf2_ros`,
`tf_transformations`, `vision_msgs`, `sensor_msgs`, `aruco_ros`, `aruco_msgs`, `python3-opencv`,
`python3-numpy`. OpenCV and numpy come from apt; do not install them with pip (numpy 2 breaks
`cv_bridge`).

---

## 🗂️ Layout

```text
rover_perception/
├── rover_perception/sample_detector_node.py   sample detector (one node per camera)
├── config/sample_detector.yaml                HSV ranges and per-camera settings
└── launch/
    ├── samples.launch.py                      one detector: camera:=armando | camera:=fra2mo
    └── aruco.launch.py                        aruco_ros marker_publisher on Armando's camera
```

---

## 🎨 Sample detector

Same logic for both cameras; only the camera geometry changes:

1. **Synchronise** image, `camera_info` and (with depth) the depth image with
   `message_filters.ApproximateTimeSynchronizer`.
2. **Segment** with one HSV mask per colour (red: two ranges combined with
   `np.bitwise_or.reduce`), then morphological opening and closing.
3. **Keep the largest blob of each colour**: one sample per colour per image, so a detector never
   publishes duplicate poses.
4. **Back-project** the blob centroid to a camera ray (`image_geometry`).
5. **Estimate the position**, depending on the camera:

   | Camera | Position estimate | `target_frame` |
   |---|---|---|
   | Armando (eye-in-hand, no depth) | ray ∩ horizontal plane of the sample centres (z = 1.5 cm of the ground frame) | `fra2mo_base_footprint` |
   | Fra2mo D435 (RGB-D) | median depth of the blob + half a sample, along the ray | `odom` |

6. **Transform** to `target_frame` with TF at the image stamp.

💡 **Why these frames:** for Armando's camera the ground is the plane z = 0 of
`fra2mo_base_footprint`, and its detections are valid only with the arm in HOME (enforced by the
mission). For the D435 the odometry TF is available at the image stamp, while the SLAM
`map → odom` lags the images; the sample registry transforms to `map` with the latest
`map → odom`.

| Topic | Type | Direction |
|---|---|---|
| `image_raw`, `camera_info`, `depth/image_raw` (remapped to the camera) | `sensor_msgs/Image`, `CameraInfo` | subscribed |
| `/<camera>_sample_detector/sample` | `vision_msgs/Detection3D`: one message per sample, `results[0].hypothesis.class_id` = colour, pose = sample centre | published |
| `/<camera>_sample_detector/debug_image` | `sensor_msgs/Image` with the blob contours | published |

### ⚙️ Parameters (`config/sample_detector.yaml`)

| Key | Node | Value | Meaning |
|---|---|---|---|
| `colors` | both (`/**`) | `[red, green, blue, yellow]` | colours searched in every image |
| `hsv.<colour>` | both | e.g. `green: [45, 150, 40, 75, 255, 255]` | OpenCV HSV range `[h_min, s_min, v_min, h_max, s_max, v_max]` (H 0–180); red has two ranges because it wraps around H = 0; ground (S ≈ 75) and shadows (low V) stay below the S/V thresholds |
| `sample_size` | both | 0.03 m | side of the cubic samples |
| `target_frame` | `/armando_sample_detector` / `/fra2mo_sample_detector` | `fra2mo_base_footprint` / `odom` | frame of the published positions |
| `use_depth` | armando / fra2mo detector | `false` / `true` | ray-plane intersection or median depth |
| `morphology_kernel` | armando / fra2mo detector | 5 / 3 | opening/closing kernel [px]; 3 keeps a 3×3 px blob, about 3 m away |
| `min_area`, `max_area` | armando / fra2mo detector | 100, 60000 / 2, 20000 px² | accepted blob areas |
| `max_depth` | fra2mo detector | 4.0 m | valid depths of the blob |

📊 **Measured accuracy (Gazebo):** D435 at 320×240: error 0.17–0.60 cm up to 2 m, no detection
at 2.5 m; at 640×480 with reliable QoS: below 0.6 cm up to 4 m. The current resolution is 424×240.

---

## 🏷️ ArUco markers

`aruco.launch.py` starts `aruco_ros` `marker_publisher` on Armando's camera for the container
markers 23–26 (2.8 cm), with `camera_frame` = `reference_frame` = `armando_camera_optical_frame`;
the mission transforms the poses with TF at the image stamp. All four markers are visible from
the SRDF pose `marker_view`, not from HOME.

| Topic | Type |
|---|---|
| `/aruco_marker_publisher/markers` | `aruco_msgs/MarkerArray` (poses in `armando_camera_optical_frame`) |
| `/aruco_marker_publisher/result` | `sensor_msgs/Image` (markers drawn) |

---

## 🚀 Launch files

| Launch | Arguments (default) | Starts |
|---|---|---|
| `samples.launch.py` | `camera` (`armando` \| `fra2mo`), `use_sim_time` (`true`) | `<camera>_sample_detector` with the camera topics remapped |
| `aruco.launch.py` | `marker_size` (`0.028`), `use_sim_time` (`true`) | `aruco_marker_publisher` |

With the simulation (`rover_bringup sim.launch.py`) running:

```bash
ros2 launch rover_perception samples.launch.py camera:=armando
ros2 launch rover_perception samples.launch.py camera:=fra2mo
ros2 launch rover_perception aruco.launch.py
ros2 topic echo /fra2mo_sample_detector/sample
ros2 run rqt_image_view rqt_image_view /fra2mo_sample_detector/debug_image
```
