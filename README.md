# RaLiLoc2

**4D mmWave Radar-Inertial Relocalization under a LiDAR Point Cloud Prior Map**

RaLiLoc2 is a ROS1 (Noetic) C++ localization backend that estimates the 6-DOF pose of a 4D mmWave radar + IMU rig inside a prebuilt LiDAR point-cloud map. It fuses the sparse, noisy radar geometry with the dense LiDAR map structure to stay stable in the degenerate environments where pure radar odometry drifts, and publishes a corrected odometry stream in the map frame.

---

## Why RaLiLoc2?

- **Radar–LiDAR fused degeneracy analysis** — instead of treating radar as a drop-in LiDAR replacement, it fuses the radar covariance with the LiDAR map covariance (`C_f = ω·C_r + (1−ω)·C_l`) to classify each frame as `normal`, `line_like` or `point_like`, and adapts the ICP degrees of freedom accordingly.
- **Degeneracy-aware correction** — `point_like` frames skip ICP entirely and `line_like` frames freeze the unobservable lateral direction, preventing the "sudden big step" caused by ill-conditioned updates.
- **Hysteresis stabilization** — a threshold band keeps the degeneracy type from flapping between keyframes.
- **Robust point-to-plane ICP** — planarity/reliability weighting, prior regularization and reduced-DOF updates.
- **Point-wise refinement** — KNN local-plane projection alternates with rigid ICP for finer registration.
- **1-D Z search** — an explicit height refinement stage around the ICP result.
- **Reloadable prior map** — thread-safe map snapshots with local submap cropping, so the backend can run online against a large map.

---

## Pipeline

```text
┌─────────────┐   odometry   ┌──────────────────────────────┐
│  Frontend   │──────────────▶                              │
│ (DopRIOLoc /│  radar cloud │        RaLiLoc2 backend      │
│  irio, …)   │──────────────▶                              │
└─────────────┘              │  load prior map /Laser_map   │
                             │  crop local submap           │
┌─────────────┐   /Laser_map │  merge radar sliding window   │
│ prior map   │──────────────▶  denoise + local-height filter│
│ publisher   │              │  degeneracy analysis (fused)  │
└─────────────┘              │  coarse→fine ICP              │
                             │  point-wise correction        │
                             │  Z-axis refinement            │
                             │  candidate acceptance         │
                             │                              │
                             │  corrected odometry + clouds  │
                             └──────────────┬───────────────┘
                                            ▼
                                    /odom_correct_0
                                    /corrected_path
                                    /merged_scan_icp_correct
```

1. Read ROS parameters and register publishers / subscribers.
2. Load the prior LiDAR map and crop a local submap around the current pose.
3. Merge the radar frames into a sliding window; apply local-height and denoising filters.
4. Classify the scan geometry with the fused radar–LiDAR degeneracy analyzer.
5. Measure the odometry / predicted candidate against the submap.
6. Run coarse-to-fine ICP with planarity analysis, robust point-to-plane residuals and point-wise correction.
7. Apply acceptance thresholds and rank yaw / Z search candidates.
8. Publish corrected clouds, odometry, path and diagnostics.

---

## Topics

| Direction | Topic | Type | Purpose |
|---|---|---|---|
| subscribe | `/doprio/odometry` | `nav_msgs/Odometry` | front-end odometry (world → body) |
| subscribe | `/doprio/points` | `sensor_msgs/PointCloud2` | radar points in the body frame |
| subscribe | `/Laser_map` | `sensor_msgs/PointCloud2` | prior LiDAR map (latched) |
| subscribe | `/smoke_state` | `std_msgs/String` | optional LiDAR ↔ mmWave handover flag |
| publish | `/odom_correct_0` | `nav_msgs/Odometry` | corrected odometry |
| publish | `/corrected_path` | `nav_msgs/Path` | corrected trajectory |
| publish | `/raw_path` | `nav_msgs/Path` | raw front-end trajectory |
| publish | `/merged_scan_icp` | `sensor_msgs/PointCloud2` | merged radar window |
| publish | `/merged_scan_icp_correct` | `sensor_msgs/PointCloud2` | ICP-corrected radar window |
| publish | `/submap_points` | `sensor_msgs/PointCloud2` | cropped local submap |
| publish | `/merged_scan_icp_nonrigid_final` | `sensor_msgs/PointCloud2` | point-wise refined cloud |
| publish | `/merged_scan_icp_downsampled` | `sensor_msgs/PointCloud2` | downsampled scan |
| publish | `/corrected_pose_incremental` | `geometry_msgs/PoseStamped` | per-frame corrected pose |
| publish | `/raw_pose_incremental` | `geometry_msgs/PoseStamped` | per-frame raw pose |

Topic names and frames are ROS parameters and can be remapped in the launch files.

---

## Repository layout

```text
RaLiLoc2/
├── include/raliloc2/     # public headers
├── src/                  # implementation
├── launch/               # indoor.launch / outdoor.launch
├── CMakeLists.txt
└── package.xml
```

| Module | Responsibility |
|---|---|
| `raliloc2_common` | shared Eigen/PCL types, point-cloud conversion, SE(3) utilities, voxel downsampling, sampling, numerical helpers |
| `robust_point_to_plane_icp` | robust point-to-plane residuals, planarity/reliability weighting, prior regularization, degeneracy-aware reduced-DOF updates |
| `pointwise_correction` | KNN local-plane fitting and point-wise projection |
| `planarity_analyzer` | KNN covariance analysis for local normals and planarity |
| `map_manager` | global-map loading/reloading, thread-safe snapshots, local submap cropping |
| `degeneracy_analyzer` | 3D/2D covariance eigenvalue analysis, spread/axis-ratio checks, direction classification |
| `alignment_evaluator` | nearest-neighbor matching statistics, match ratio, mean correspondence distance |
| `candidate_evaluator` | candidate acceptance thresholds and comparison |
| `icp_optimization_pipeline` | coarse-to-fine ICP and rigid / point-wise alternating refinement |
| `ros_interface` | ROS parameters, pub/sub, buffers, callbacks, output publication, orchestration |
| `world_frame_cloud_merger_icp` | minimal executable entry point |

---

## Download and Build

The frontend and backend are built together in one catkin workspace named **`RELOC`**.

### 1. Create the workspace

```bash
mkdir -p ~/RELOC/src
cd ~/RELOC/src
```

### 2. Clone DopRIOLoc and RaLiLoc2

```bash
git clone https://github.com/everaright/DopRIOLoc.git
git clone https://github.com/everaright/RaLiLoc2.git
```

### 3. Build the workspace

Return to the workspace root and run `catkin_make`:

```bash
cd ~/RELOC
source /opt/ros/noetic/setup.bash
catkin_make
```

### 4. Source the workspace

After the build succeeds:

```bash
source ~/RELOC/devel/setup.bash
```

---

## Run

For a complete relocalization run, start the frontend, backend, and rosbag in **three separate terminals**. In each terminal, source the ROS and workspace environments first:

```bash
source /opt/ros/noetic/setup.bash
source ~/RELOC/devel/setup.bash
```

Before starting, configure the prior LiDAR map path and the initial world-to-map alignment in the frontend's `config/reloc.yaml` as required by your setup.

### 1. Start the DopRIOLoc frontend and prior-map publisher

**Terminal 1:**

```bash
roslaunch doprio reloc.launch
```

### 2. Start the RaLiLoc2 backend

**Terminal 2 — choose the launch profile for your environment:**

```bash
roslaunch raliloc2 outdoor.launch
```

For an indoor prior map, use:

```bash
roslaunch raliloc2 indoor.launch
```

### 3. Play the rosbag

**Terminal 3:**

```bash
rosbag play <your_bag_file.bag>
```

The corrected localization outputs are published on `/odom_correct_0` and `/corrected_path`.

### Run the frontend without prior-map relocalization

To run DopRIOLoc as a standalone radar-inertial odometry frontend, use:

```bash
roslaunch doprio normal.launch
```

---

## Launch profiles

Each profile pins its own parameter set and can be overridden from the command line:

```bash
roslaunch raliloc2 outdoor.launch crop_range:=60.0
```

| Parameter | `indoor.launch` | `outdoor.launch` |
|---|---:|---:|
| `crop_range` | 15.0 | 40.0 |
| `window_size` / `radar_submap_count` | 10000 / 40 | 30 / 30 |
| `mmwave_frame_voxel_size` / `mmwave_voxel_size` | 0.0 / 0.0 | 0.45 / 0.45 |
| `icp_max_points` | 5000 | 200000 |
| accept | 200 pts, ratio 0.4, 2 m / 15° | 200 pts, ratio 0.5, 8 m / 25° |
| `icp_accept_max_rmse` | 0.15 | 0.4 |
| `icp_min_spread` | 15.0 | 25.0 |

---

## Key parameters

- `crop_range` — radius of the local submap around the current pose.
- `icp_degenerate_ratio_thresh(_2d)` — degeneracy ratio thresholds (3D / 2D).
- `degeneracy_fuse_radar_weight` (ω) — radar vs LiDAR weight in the fused covariance.
- `icp_accept_min_matched` / `icp_accept_min_match_ratio` / `icp_accept_max_rmse` — ICP acceptance gates.
- `kf_dist_thresh` / `kf_angle_thresh` — keyframe spacing.
- `world_to_map_matrix` — initial world → map alignment (identity by default).

---

## License

See `package.xml`.
