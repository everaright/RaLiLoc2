# RaLiLoc2


<p align="center">
  <img src="picture/snail.png" width="72%" alt="RaLiLoc2 snail mascot">
</p>


**Map-Aided 4D mmWave Radar-Inertial Odometry under a LiDAR Point Cloud Prior Map**

RaLiLoc2 is a ROS1 (Noetic) C++ localization backend that estimates the 6-DOF pose of a 4D mmWave radar + IMU rig inside a prebuilt LiDAR point-cloud map. It fuses the sparse, noisy radar geometry with the dense LiDAR map structure to stay stable in the degenerate environments where pure radar odometry drifts, and publishes a corrected odometry stream in the map frame.

---

## Why RaLiLoc2?

- **Radar–LiDAR fused degeneracy analysis** — instead of treating radar as a drop-in LiDAR replacement, it fuses the radar covariance with the LiDAR map covariance to classify each frame as `normal`, `line_like` or `point_like`, and adapts the ICP degrees of freedom accordingly.
- **Degeneracy-aware correction** — `point_like` frames skip ICP entirely and `line_like` frames freeze the unobservable lateral direction, preventing the "sudden big step" caused by ill-conditioned updates.
- **Radar–LiDAR Distribution Feature Matching** — we extract spatial distribution features from the synthesized radar point cloud and leverage them to establish feature-level correspondences with the LiDAR point cloud. 😊
- **Point-wise refinement** — KNN local-plane projection alternates with rigid ICP for finer registration.

---

## Pipeline

<p align="center">
  <img src="picture/solution.png" width="92%" alt="RaLiLoc2 system pipeline">
</p>

<p align="center"><em>Overall pipeline of the proposed RaLiLoc2 system.</em></p>

---

## Experimental Results

### Relocalization results on the NTU dataset

<p align="center">
  <img src="picture/ntu.png" width="100%" alt="Relocalization trajectory comparison on the NTU dataset">
</p>

<p align="center"><em>Trajectory comparison on the NTU dataset. The figure compares GT, RaLiLoc, RaLiLoc2, DopRio and FastLioLoc.</em></p>

### Ablation study

<p align="center">
  <img src="picture/ablation.png" width="100%" alt="RaLiLoc2 ablation study">
</p>

<p align="center"><em>Ablation study comparing the full method, the method without fused covariance, and RaLiLoc alone against ground truth.</em></p>

---

## Topics

| Direction | Topic | Type | Purpose |
|---|---|---|---|
| subscribe | `/doprio/odometry` | `nav_msgs/Odometry` | front-end odometry (world → body) |
| subscribe | `/doprio/points` | `sensor_msgs/PointCloud2` | radar points in the body frame |
| subscribe | `/Laser_map` | `sensor_msgs/PointCloud2` | prior LiDAR map (latched) |
| publish | `/odom_correct_0` | `nav_msgs/Odometry` | corrected odometry |
| publish | `/corrected_path` | `nav_msgs/Path` | corrected trajectory |
| publish | `/merged_scan_icp_nonrigid_final` | `sensor_msgs/PointCloud2` | point-wise refined cloud |

Topic names and frames are ROS parameters and can be remapped in the launch files.

---

## Download and Build


**Environment:** Ubuntu 20.04 and **ROS Noetic**. Install ROS Noetic first, including the ROS packages required by both DopRIOLoc and RaLiLoc2.

Then install the non-ROS system dependencies:

```bash
sudo apt update

sudo apt install -y \
    git \
    build-essential \
    cmake \
    libeigen3-dev \
    libopencv-dev \
    libboost-all-dev \
    libpcl-dev \
    libfmt-dev \
    libtbb-dev \
    libgomp1
```

Notes:
- `libpcl-dev` provides the PCL components used by the two packages, including common, features, filters, I/O, k-d tree, and visualization.
- `libboost-all-dev` provides the Boost components required by DopRIOLoc.
- OpenMP support is provided by the GCC toolchain and its runtime.
- DopRIOLoc uses the compatible header-only Sophus version bundled in its `third_party/` directory, so a separate Sophus installation is not required.


The frontend and backend are built together in one catkin workspace named **`RELOC`**.

In this guide, we use **DopRIO** as the example frontend. We recommend using our tested and integrated DopRIOLoc frontend, as its ROS topic names, message interfaces, and visualization settings have been configured and verified to work with RaLiLoc2. You can find the frontend repository here: [DopRIOLoc](https://github.com/everaright/DopRIOLoc).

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
catkin_make
```

After the build succeeds:

---

## Run

For a complete relocalization run, start the frontend, backend, and rosbag in **three separate terminals**. In each terminal, source the ROS and workspace environments first:

```bash
cd ~/RELOC
source devel/setup.bash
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

If you only want to run the frontend in normal mode, without prior-map relocalization, use:

```bash
roslaunch doprio normal.launch
```

---

This runs the frontend in the same way as the original **DopRIO**, without starting the RaLiLoc2 backend or applying prior-map correction. We sincerely thank the authors of [DopRIO](https://github.com/chengrui7/DopRIO) for making their work open source.



---

## Contact us

For questions, suggestions, or collaboration, please contact us at:

- [2320613026@qq.com](mailto:2320613026@qq.com)

---

## License

This project is licensed under the BSD 3-Clause License.
See the [LICENSE](LICENSE) file for details.
