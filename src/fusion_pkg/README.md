Here’s your doc updated to match the current `colorize_cones` node and YAML defaults you’re using (no invented params; aligned names, values, logs, and tables; added `y_bias_px`; removed `sync_slop` from `colorize_cones` since it’s not a parameter there).

---

# UWE-AI Cone Fusion (LiDAR + Camera)

End-to-end ROS 2 stack that fuses **Hesai Pandar40P LiDAR** cone positions with **ZED2i camera** colors to publish a single, colored cone array for Formula Student AI.

* LiDAR provides long-range, stable **geometry**.
* Camera provides **color** (blue / yellow / orange / big\_orange) when visible.
* Unmatched LiDAR cones are published as **unknown\_color**.
* All outputs are expressed in the **Cam\_F** frame for consistency with sim and RViz.

> **What’s new (2025-09-13):**
>
> * Standardised topics (use **`/front_camera_rgb/camera_info_fixed`** intrinsics).
> * Defaults now match code: `roi_half=24`, `min_pixels=30`, `s_min=50`, `v_min=50`, `big_orange_min_roi_px=440`, `y_bias_px=-12`.
> * Documented HSV ranges and troubleshooting for “fusion not happening”.
> * Ready-made launch: **`fusion_with_rviz.launch.py`**.

---

## Packages & Nodes

### `adapters_pkg`

**`cones_to_posearray`**

* **In:** `/carmaker/Pandar40p/cone_detections` (sim)
* **Out:** `/cones/poses` (`geometry_msgs/PoseArray`) in **Cam\_F**

**`colorize_cones`**

* **In:** `/front_camera_rgb/image_raw`, `/front_camera_rgb/camera_info_fixed`, `/cones/poses`
* **Out:** `/camera_cones_coloured` (`bristol_msgs/ConeArrayWithCovariance` groups)
* **Role:** Projects LiDAR cones into the image (pinhole) and classifies color from an ROI patch; publishes class + simple covariance placeholders for downstream fusion.

**`cones_markers`** (visualisation helper)

* **In:** `/cones/poses`, `/camera_cones_coloured`, `/fused/cones`
* **Out:** `/viz/poses`, `/viz/camera_cones`, `/viz/fused_cones` (all `visualization_msgs/MarkerArray`, RELIABLE + TRANSIENT\_LOCAL)

### `fusion_pkg`

**`fusion_node`**

* **In:** `/cones/poses` (LiDAR), `/camera_cones_coloured` (camera colors)
* **Out:** `/fused/cones` (`bristol_msgs/ConeArrayWithCovariance`) and `/fused/cones_poses` (`geometry_msgs/PoseArray`, geometry-only fallback)
* **Role:** Associates LiDAR cones to camera-colored cones; copies color when matched, else marks as `unknown_color`.

---

## Build

```bash
cd ~/uwe-ai/MSC-WS
# optional clean
rm -rf build/ install/ log/

colcon build --symlink-install --packages-select adapters_pkg fusion_pkg
source install/setup.bash
```

---

## Quick Start (with RViz)

```bash
# Keep FastRTPS logs tidy in all terminals
export RMW_FASTRTPS_TRANSPORT_SHARED_MEM=0

# Launch full pipeline with RViz preconfigured (Fixed Frame: Cam_F)
ros2 launch fusion_pkg fusion_with_rviz.launch.py
```

You should see logs like:

```
[colorize_cones] img=/front_camera_rgb/image_raw ci=/front_camera_rgb/camera_info_fixed cones=/cones/poses → /camera_cones_coloured | roi_half=24 min_pixels=30
[fusion_node] Subscribing RELIABLE: poses=/cones/poses, camera_cones=/camera_cones_coloured → /fused/cones
[fusion_node] Fused publish: in_bounds=180 B:7 Y:0 O:0 BO:23 U:150
[cones_markers] Publishing MarkerArray to /viz/camera_cones, /viz/fused_cones, /viz/poses. Frame: Cam_F
```

### Playing a rosbag

In a separate terminal:

```bash
export RMW_FASTRTPS_TRANSPORT_SHARED_MEM=0
ros2 bag play <your_bag> --clock --loop
```

---

## Parameters

### `adapters_pkg/colorize_cones` (runtime)

| Param                       | Type       |                                   Default | Notes                                        |
| --------------------------- | ---------- | ----------------------------------------: | -------------------------------------------- |
| `image_topic`               | string     |             `/front_camera_rgb/image_raw` | Camera RGB image (rgb8)                      |
| `camera_info_topic`         | string     | **`/front_camera_rgb/camera_info_fixed`** | Use fixed intrinsics                         |
| `cones_topic`               | string     |                            `/cones/poses` | LiDAR cone poses in Cam\_F                   |
| `output_topic`              | string     |                  `/camera_cones_coloured` | Classified cone array                        |
| `fx, fy, cx, cy`            | doubles    |        1108.7333, 1108.7333, 640.0, 360.0 | **Fallbacks** until `CameraInfo` arrives     |
| `image_width, image_height` | ints       |                                 1280, 720 | Fallbacks until `CameraInfo`                 |
| `roi_half`                  | int        |                                    **24** | Half-size (px) of square ROI                 |
| `min_pixels`                | int        |                                    **30** | Minimum ROI area (px) to accept              |
| `min_z_opt`                 | double (m) |                                      0.20 | Ignore very near cones                       |
| `in_bounds_margin_px`       | double     |                                       4.0 | Require ROI center inside image              |
| `max_image_age_sec`         | double (s) |                                      0.50 | Reject stale camera frames                   |
| `y_bias_px`                 | int        |                                   **-12** | Vertical bias applied to ROI center (pixels) |
| `h_blue_min/max`            | ints       |                                  70 / 140 | Hue range for blue (OpenCV 0..179)           |
| `h_yel_min/max`             | ints       |                                   10 / 50 | Hue range for yellow                         |
| `h_org_min/max`             | ints       |                                     1 / 8 | Hue range for orange                         |
| `s_min`                     | int        |                                    **50** | Shared S threshold                           |
| `v_min`                     | int        |                                    **50** | Shared V threshold                           |
| `big_orange_min_roi_px`     | int        |                                   **440** | ROI-area split for big\_orange               |

**Example run overriding a few params:**

```bash
ros2 run adapters_pkg colorize_cones --ros-args \
  -p camera_info_topic:=/front_camera_rgb/camera_info_fixed \
  -p roi_half:=24 -p min_pixels:=30 \
  -p s_min:=50 -p v_min:=50 \
  -p big_orange_min_roi_px:=440 \
  -p y_bias_px:=-12
```

**HSV thresholds summary (OpenCV hue 0..179, shared S/V):**

| Class  | `H_min` | `H_max` | `S_min` | `V_min` |
| ------ | ------: | ------: | ------: | ------: |
| blue   |      70 |     140 |      50 |      50 |
| yellow |      10 |      50 |      50 |      50 |
| orange |       1 |       8 |      50 |      50 |

### `fusion_pkg/fusion_node` (runtime)

| Param                | Type       |                  Default | Notes                               |
| -------------------- | ---------- | -----------------------: | ----------------------------------- |
| `queue_size`         | int        |                       20 | Increase if messages drop           |
| `sync_slop`          | double (s) |                     0.15 | Timestamp tolerance for association |
| `poses_topic`        | string     |           `/cones/poses` | LiDAR geometry                      |
| `camera_cones_topic` | string     | `/camera_cones_coloured` | Camera classes                      |
| `fused_topic`        | string     |           `/fused/cones` | Output (bristol\_msgs)              |
| `fused_poses_topic`  | string     |     `/fused/cones_poses` | Geometry-only fallback              |

> **QoS:** Use **RELIABLE** end-to-end (CarMaker publishes RELIABLE).

---

## Intrinsics (important)

Use **`/front_camera_rgb/camera_info_fixed`** at 1280×720 with **fx ≈ fy ≈ 1108.7333**, **cx = 640**, **cy = 360**.
The node **prefers** `CameraInfo` values; the numeric params are only **fallbacks** until a `CameraInfo` arrives.

---

## RViz (preconfigured by launch)

* **Fixed Frame:** `Cam_F`
* Displays (MarkerArray):

  * `/viz/fused_cones` → “Fused Cones”
  * `/viz/camera_cones` → “Camera Cones”
  * `/viz/poses` → “LiDAR Poses”

> Prefer `Cam_F` as Fixed Frame. If you need `map`, publish:
> `ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map Cam_F`

---

## Sanity / Debug

Rates:

```bash
ros2 topic hz /cones/poses
ros2 topic hz /camera_cones_coloured
```

Timestamps snapshot:

```bash
ros2 topic echo -n 1 /cones/poses           | sed -n '1,12p'
ros2 topic echo -n 1 /camera_cones_coloured | sed -n '1,12p'
```

RViz subscriptions:

```bash
ros2 topic info -v /viz/fused_cones
```

Silence FastRTPS shared-memory warnings:

```bash
echo 'export RMW_FASTRTPS_TRANSPORT_SHARED_MEM=0' >> ~/.bashrc
```

---

## Troubleshooting (“fusion is not happening”)

1. **Topic names:** Confirm producers exist.

   ```bash
   ros2 topic info -v /cones/poses
   ros2 topic info -v /camera_cones_coloured
   ```
2. **QoS mismatch:** Ensure **RELIABLE** on publishers/subscribers.
3. **Timing skew (fusion):** If association drops, increase `fusion_node.sync_slop` to \~`0.18` and `queue_size` to `20–30`.
4. **Empty/too small ROI (camera):** Use `roi_half=24`, `min_pixels=30`, and ensure `camera_info_topic` is **/front\_camera\_rgb/camera\_info\_fixed**.
5. **Frame IDs:** All messages should be in **Cam\_F**; check TF and the launch file.
6. **Stale camera frames:** Keep `max_image_age_sec` ≥ `0.5`.
7. **HSV too strict:** Start with `s_min=50`, `v_min=50`; tighten only if needed.
8. **Big-orange split:** For large cones, verify `big_orange_min_roi_px=440` suits your ROI size at 1280×720.

---

## Known Limits

* Small camera–LiDAR timing skew in sim; handled via `fusion_node.sync_slop`.
* Minor projection bias at very close range; `y_bias_px` helps keep patches centred.
* If `bristol_msgs` isn’t installed, use `/fused/cones_poses` for geometry-only consumers.

---

## Quick Checklist

* [x] LiDAR cone positions → `/cones/poses` in **Cam\_F**
* [x] Camera colors → `/camera_cones_coloured` using **fixed intrinsics**
* [x] Fusion → `/fused/cones` with colored groups + unknowns
* [x] RViz → markers on `/viz/*`, Fixed Frame **Cam\_F**
* [x] QoS RELIABLE end-to-end
* [x] `fusion_node` `sync_slop` + `queue_size` tuned to smooth skew
