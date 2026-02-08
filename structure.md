# SparseGSLAM Project Structure

This document describes the layout, key components, responsibilities, and external dependencies of the **Efficient 2D Graph SLAM for Sparse Sensing** (SparseGSLAM) project: a standalone 2D graph SLAM system that uses line segments as landmarks and supports sparse range sensors (e.g., few beams, ultrasonic). The project has been refactored to run without ROS, PCL, or Cartographer.

---

## 1. Top-Level Layout

```
sparse-gslam/
├-- CMakeLists.txt              # Standalone build (no ROS); builds from repo root
├-- CMakeLists_standalone.txt   # Copy of standalone build for reference
├-- README.md                   # Installation, prerequisites, running instructions
├-- structure.md                # This file
├-- ros_removal_plan.md         # Plan used for ROS/Cartographer removal
├-- my_convert.py               # Utility script (e.g. log conversion; may use rosbag)
├-- scripts/                    # Shell utilities
│   └-- setup.sh
├-- graphs/                     # Output or assets for graphs (e.g. evaluation)
└-- src/                        # Source packages
    ├-- CMakeLists.txt          # Legacy catkin toplevel (optional; for ROS build)
    ├-- ls_extractor/           # Line-segment extraction (algorithm + optional ROS node)
    └-- sparse_gslam/           # Main SLAM library and log_runner
```

The **primary build** is standalone from the repo root: `mkdir build && cd build && cmake -DCMAKE_BUILD_TYPE=Release .. && make`. This produces the **log_runner** executable with no ROS, PCL, or Cartographer. The legacy **catkin** workspace under `src/` is retained for reference but the current codebase targets the standalone build.

---

## 2. Package: `ls_extractor`

**Purpose:** Extract line segments from 2D laser/range scans. Used by SparseGSLAM to get landmark observations (ρ–θ line segments) from sparse or dense scans. The standalone build uses only the algorithm libraries (**smc**, **smf**); ROS nodes and visualizers are optional (catkin build).

### 2.1 Directory Layout

| Path | Role |
|------|------|
| `include/ls_extractor/` | Headers: defs, utils, visualizer, ros_utils, matplotlibcpp |
| `include/ls_extractor/impl/` | Algorithm headers: **smc.h**, **smf.h**, **hough.h** |
| `src/` | Implementations: **laser_node.cpp**, **visualizer.cpp**, **ls_test.cpp** |
| `src/impl/` | **smc.cpp**, **smf.cpp** (split/merge and related logic) |
| `msg/` | ROS messages (used only with catkin): LineSegment.msg, LineSegmentList.msg, etc. |
| `config/` | example.yaml, example.rviz |
| `launch/` | laser.launch (ROS) |

### 2.2 Key Components

- **LineSegmentExtractor** (`impl/smc.h`, `impl/smc.cpp`): Core algorithm. Takes a point cloud (range + angle or Cartesian) and produces a list of line segments. Parameters are set from **ls_extractor::Params** (e.g. loaded via **load_line_extractor_config** from YAML in standalone).
- **SegmentVisualizer** / **PCVisualizer** (`visualizer.cpp`): ROS-based visualization (markers); not used in standalone build.
- **laser_node** (`laser_node.cpp`): ROS node for live LaserScan; not built in standalone.
- **ls_test**: Standalone test executable for the extractor (built with catkin; not in root CMake).
- **Standalone build:** Only **smc** and **smf** libraries are built and linked by **log_runner**; **LineSegmentExtractor** and **Params** are used with YAML config.

---

## 3. Package: `sparse_gslam`

**Purpose:** Run 2D graph SLAM using line segments as landmarks (ρ–θ parameterization), with pose graph and landmark graph. Supports multiple file-based dataset formats. Loop closure (submaps) is currently stubbed (no Cartographer); the pipeline runs landmark SLAM and pose graph only.

### 3.1 Directory Layout (summary)

| Path | Role |
|------|------|
| `include/` | Core headers: **slam_types.h**, **config_loader.h**, **data_provider.h**, **drone.h**, **graphs.h**, **submap.h**, **visualizer.h**, **multicloud2.h**, **pose_with_observation.h**, **range_data_2d.h**, **odom_error_propagator.h**, **delta_vector.h**, etc. |
| `include/loop_closer/` | **submap_loop_closer.h** (stub: precompute/match no-op) |
| `include/g2o_bindings/` | Custom g2o types: **vertex_rhotheta.h**, **edge_se2_rhotheta.h** |
| `src/` | **log_runner.cpp**, **data_provider.cpp**, **drone.cpp**, **graphs.cpp**, **submap.cpp**, **submap_loop_closer.cpp**, **visualizer.cpp**, **multicloud2.cpp**, **pose_with_observation.cpp**, **range_data_2d.cpp**, **config_loader.cpp**; **converter.cpp** (ROS node, not in standalone) |
| `src/g2o_bindings/` | g2o custom vertex/edge implementations |
| `src/cartographer_bindings/` | Legacy Cartographer wrappers; **not built** in standalone (loop closure disabled) |
| `msg/` | RawData.msg (used only with ROS/catkin) |
| `launch/` | ROS launch files (log_runner.launch, etc.; for catkin) |
| `config/` | gamepad.yaml, swarm.yaml |
| `datasets/` | Per-dataset dirs with **slam*.yaml**, **line_extractor.yaml**, and optional **.log** / **.txt** data |
| `rviz_config/` | RViz configs (for ROS visualization) |
| `scripts/` | Python: controller.py, takeoff.py (ROS; optional) |
| `cmake/` | FindG2O.cmake |

### 3.2 Main Executables and Libraries (Standalone Build)

- **log_runner**: Main entry point. Loads SLAM and line_extractor config from YAML via CLI; creates **DataProvider**; builds **MulticloudConverter**, **LineSegmentExtractor**, **Drone**, **Visualizer** (no-op). Main loop: pull data from provider → build **Scan** → convert → extract segments → **Drone::msgCallback** → optional periodic **SubmapLoopCloser::precompute** / **match** (no-op). Writes **landmarks.txt** at exit. Linked with **sparse_slam**, **smc**, **smf**, G2O, Boost, Eigen, yaml-cpp, OpenCV, absl.
- **sparse_slam**: Library containing **graphs**, **visualizer** (no-op), **drone**, **submap** (stub), **submap_loop_closer** (stub), **pose_with_observation**, **range_data_2d** (slam::RangeData2D), **multicloud2**, **config_loader**.
- **g2o_bindings**: Custom g2o **VertexRhoTheta** and **EdgeSE2RhoTheta** for the landmark graph.

---

## 4. Key Components and Responsibilities

### 4.1 Types and Config (`slam_types.h`, `config_loader.h` / `config_loader.cpp`)

- **Scan**: Replaces sensor_msgs::LaserScan in the pipeline. Fields: `ranges`, `angle_min`, `angle_max`, `angle_increment`, `range_min`, `range_max`, `stamp`.
- **OdomPose**: Optional pose + stamp struct.
- **SlamConfig**: Struct holding all SLAM parameters (std_x/y/w, scan_size, multicloud_size, landmark_*, match_interval, data_provider, etc.).
- **load_slam_config(path)**: Loads a YAML file into **SlamConfig** (yaml-cpp).
- **load_line_extractor_config(path, ls_extractor::Params& out)**: Loads line-extractor YAML into **ls_extractor::Params**.

### 4.2 Data Provider (`data_provider.h` / `data_provider.cpp`)

- **Role:** Abstract interface `get_data(time, pose, full_range)` for one frame at a time.
- **Implementations (file-based, used in standalone):**
  - **CarmenLogDataProvider**: CARMEN FLASER log format.
  - **FR079DataProvider**: FR079 format (odom + FLASER).
  - **StanfordLogDataProvider**, **IntelOregonLogDataProvider**, **USCDataProvider**: Dataset-specific text logs (position + laser).
  - **EV3DataProvider**: Ultrasonic-style data; calibration and filtering for sparse range.
- **ROSBagDataProvider**: Reads from ROS bag; compiled only when **USE_ROS** is defined (not used in standalone).
- **Factory:** `create_data_provider(name, fpath)` selects provider by name (e.g. `"carmen"`, `"ev3"`). Dataset YAML specifies the name.

### 4.3 Drone (`drone.h` / `drone.cpp`)

- **Role:** Central state and logic for one “robot”: odometry correction, landmark graph, pose graph, loop closer (stub).
- **Constructor:** Takes **SlamConfig** only (no ROS NodeHandle). Sets **odom_map_tf** to identity (map = odom).
- **msgCallback(segments, odom_pose, stamp, scan):** Updates **PoseWithObservation** (slam::RangeData2D), runs line-segment association/creation (ρ–θ landmarks), adds pose–landmark edges, runs landmark optimization. No TF or topic publishing.
- Holds **LandmarkGraph**, **PoseGraph**, **SubmapLoopCloser** (stub), **OdomErrorPropagator**.

### 4.4 Graphs (`graphs.h` / `graphs.cpp`)

- **LandmarkGraph:** Vertices **g2o::VertexSE2** (poses), **g2o::VertexRhoTheta** (line landmarks). Edges **g2o::EdgeSE2** (odometry), **g2o::EdgeSE2RhoTheta** (pose–landmark). Levenberg–Marquardt optimizer; **boost::shared_mutex**; save/load of landmarks.
- **PoseGraph:** Vertices **g2o::VertexSE2**; edges **g2o::EdgeSE2** (odometry; loop closures currently none). Gauss–Newton optimizer; tracks closures and false positives.

### 4.5 Submap and Loop Closure (stub)

- **Submap** (`submap.h` / `submap.cpp`): Stub. Only holds `g2o::VertexSE2* pose`; **fix_submap** is a no-op. No occupancy grid or scan matcher (Cartographer removed).
- **SubmapLoopCloser** (`submap_loop_closer.h` / `submap_loop_closer.cpp`): Stub. **precompute()** and **match()** do nothing; **match()** always returns false. Config params and thread pool remain for API compatibility. No loop closures are added.

### 4.6 PoseWithObservation (`pose_with_observation.h` / `pose_with_observation.cpp`)

- **Role:** One node in the trajectory: g2o **VertexSE2** + **EdgeSE2** (odometry) + **slam::RangeData2D** (scan in map frame) + odom deltas.
- Constructs range data from **Scan** and cos/sin table. Static methods **construct_multicloud_with_correct** and **construct_multicloud_with_correct_returns_only** build combined range/point sets from a window of poses (for potential future submap use).

### 4.7 RangeData2D (`range_data_2d.h` / `range_data_2d.cpp`)

- **Namespace:** **slam** (no Cartographer dependency).
- **Role:** Multi-range 2D data: `points_`, `meta_data_` (return_end, end, origin). **insert_data(Scan, table, trans, rot)**, **transform_to**, **get_returns_pointcloud**, **clear**. Used by **PoseWithObservation** and previously by submap building; standalone uses it only in the pose trajectory.

### 4.8 MulticloudConverter (`multicloud2.h` / `multicloud2.cpp`)

- **Role:** Converts odometry deltas and current scan pose into a sliding-window point set for the pipeline. Uses **OdomErrorPropagator** for uncertainty; outputs **ls_extractor::PointVector** (**pcv**) and **Scan** for the rest of the stack.
- **Constructor:** Takes **SlamConfig**. No ROS or PCL. Internal clouds are **std::vector<Eigen::Vector3f>**; transforms applied with Eigen (no pcl::transformPointCloud).
- **update(stamp, deltas, current_scan_pose)** with **g2o::SE2** for the current scan pose.

### 4.9 Odometry Error Propagation (`odom_error_propagator.h`)

- **Role:** Propagate pose and covariance under odometry motion model (Jacobian-based). Used by **Drone** and **MulticloudConverter**.

### 4.10 Visualizer (`visualizer.h` / `visualizer.cpp`)

- **Role:** No-op in standalone. Constructor takes **Drone&** and **SlamConfig**; **visualize_landmarks(stamp)** does nothing. Kept for API compatibility with **log_runner**.

### 4.11 Log Runner (`log_runner.cpp`)

- **Role:** Main entry point (standalone). Parses CLI: **--dataset_dir**, **--dataset_name**, **--slam_config**, **--line_extractor_config**, **--rate**, **--realtime**. Loads **SlamConfig** and **ls_extractor::Params** from YAML. Creates **DataProvider**, **MulticloudConverter**, **LineSegmentExtractor**, **Drone**, **Visualizer**. Main loop: **get_data** → build **Scan** and **g2o::SE2** pose → **MulticloudConverter::update** → **extract_lines** → **Drone::msgCallback** → every **match_interval** call **loop_closer.precompute()** and **loop_closer.match()** (no-op). Rate limiting via **std::this_thread::sleep_for**. On exit: optional final cleanup (pose-graph optimize), **visualize_landmarks** (no-op), **save_landmarks("landmarks.txt")**.

### 4.12 G2O Bindings (`g2o_bindings/`)

- **VertexRhoTheta:** Landmark parameterized by (ρ, θ) in 2D; stores segment endpoints and distance.
- **EdgeSE2RhoTheta:** Binary edge between **VertexSE2** (pose) and **VertexRhoTheta** (line); error in (ρ, θ). Ties ls_extractor line segments to the g2o landmark graph.

### 4.13 Legacy / Unused in Standalone

- **cartographer_bindings/**: Cartographer-based 2D types (range_data_inserter_2d, fast_correlative_scan_matcher_2d, etc.). **Not built** in standalone; **include/cartographer_bindings/** and **src/cartographer_bindings/** remain on disk for reference. **RangeData2D** used by the pipeline is **slam::RangeData2D** in **include/range_data_2d.h** and **src/range_data_2d.cpp**.
- **converter.cpp**: ROS node for live RawData topics; not built in standalone.
- **submap_test.cpp**: Test that depended on Cartographer; not built in standalone.

### 4.14 Datasets (`datasets/`)

- Each subdir (e.g. **intel-lab/**, **mit-killian/**, **ev3/**) contains **slam.yaml** (or **slam-4.yaml**, **slam-30.yaml**, etc.), **line_extractor.yaml**, and optionally **.log** / **.txt** data. **log_runner** is invoked with paths to these YAML files and dataset dir/name so that **dataset_dir + dataset_name + ".log"** points to the log file.

---

## 5. Execution (Standalone)

1. **Build:** From repo root, `mkdir build && cd build && cmake -DCMAKE_BUILD_TYPE=Release .. && make`.
2. **Run:**  
   `./log_runner --dataset_dir <path_to_dataset_dir> --dataset_name <name> --slam_config <path_to_slam.yaml> --line_extractor_config <path_to_line_extractor.yaml> [--rate 100000] [--realtime false]`  
   Example: `./log_runner --dataset_dir src/sparse_gslam/datasets/ev3/ --dataset_name ev3-69 --slam_config src/sparse_gslam/datasets/ev3/slam.yaml --line_extractor_config src/sparse_gslam/datasets/ev3/line_extractor.yaml`
3. **Output:** Console output and **landmarks.txt** in the current directory. No RViz, no ROS, no loop closures.

---

## 6. External Dependencies (Standalone Build)

### 6.1 Eigen3

- **Use:** Linear algebra: poses, covariances, points, Jacobians (OdomErrorPropagator), aligned containers for g2o.

### 6.2 g2o (General Graph Optimization)

- **Use:** Sparse graph optimization for landmark and pose graphs. **VertexSE2**, **EdgeSE2**; custom **VertexRhoTheta**, **EdgeSE2RhoTheta**. Eigen-based linear solver; Levenberg–Marquardt (landmark), Gauss–Newton (pose). Found via **FindG2O.cmake**.

### 6.3 Boost

- **Use:** **boost::shared_mutex** for graph locking; **Boost.LIBRARIES** (e.g. iostreams, thread).

### 6.4 yaml-cpp

- **Use:** Load `slam*.yaml` and `line_extractor.yaml` in `config_loader.cpp`.

### 6.5 OpenCV

- **Use:** Required by sparse_gslam (e.g. matrix utilities).

### 6.6 absl (Abseil)

- **Use:** Required by `sparse_gslam` (base, strings).

### 6.7 Python3

- **Use:** Optional (Development component); dataset scripts (e.g. sweep.py, gen_*_table.py) may use Python.

### 6.8 Not Used in Standalone

- **ROS / Catkin:** Not used; optional legacy build under `src/` with catkin.
- **PCL:** Removed; multicloud uses **std::vector<Eigen::Vector3f>** and Eigen transforms.
- **Cartographer:** Removed; loop closure and submaps stubbed.
- **Lua:** Not used (was for Cartographer).

---

## 7. Summary Diagram (Standalone)

```
Data (log file)
        │
        ▼
  DataProvider -------------------------------------------► get_data(time, pose, full_range)
        │
        ▼
  MulticloudConverter (Scan, g2o::SE2) -------------------► pcv, Scan
        │
        ▼
  LineSegmentExtractor (ls_extractor) ---------------------► segments (ρ–θ)
        │
        ▼
  Drone::msgCallback(segments, odom_pose, stamp, scan)
        │
        ├-- PoseWithObservation (slam::RangeData2D + pose)
        ├-- LandmarkGraph (VertexRhoTheta + EdgeSE2RhoTheta) ► g2o optimization
        ├-- PoseGraph (VertexSE2 + EdgeSE2) ---------------► g2o optimization
        └-- SubmapLoopCloser (stub: precompute/match no-op)
```

---

This file should be kept in sync with the codebase when adding or removing components or changing the build. For build and run instructions, see **README.md**.
