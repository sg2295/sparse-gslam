# SparseGSLAM Project Structure

This document describes the layout, key components, responsibilities, and external dependencies of the **Efficient 2D Graph SLAM for Sparse Sensing** (SparseGSLAM) project-a ROS-based SLAM system that uses line segments as landmarks and supports sparse range sensors (e.g., few beams, ultrasonic).

---

## 1. Top-Level Layout

```
sparse-gslam/
├-- .catkin_workspace          # Marks this as a catkin workspace
├-- README.md                  # Installation, prerequisites, running instructions
├-- structure.md               # This file
├-- my_convert.py              # Utility script (e.g. log conversion)
├-- scripts/                   # Shell utilities
│   ├-- mem.sh
│   ├-- no_subscribers.sh
│   └-- setup.sh
├-- graphs/                    # Output or assets for graphs (e.g. evaluation)
└-- src/                       # All ROS packages and toplevel CMake
    ├-- CMakeLists.txt         # Catkin toplevel; Release/Debug flags
    ├-- ls_extractor/         # Line-segment extraction package
    └-- sparse_gslam/          # Main SLAM package
```

The workspace is built with **catkin** (`catkin_make -DCMAKE_BUILD_TYPE=Release`). The two main packages are **ls_extractor** (line-segment extraction from scans) and **sparse_gslam** (graph SLAM, submaps, loop closure).

---

## 2. Package: `ls_extractor`

**Purpose:** Extract line segments from 2D laser/range scans and optionally visualize them. Used by SparseGSLAM to get landmark observations (ρ–θ line segments) from sparse or dense scans.

### 2.1 Directory Layout

| Path | Role |
|------|------|
| `include/ls_extractor/` | Headers: defs, utils, visualizer, ros_utils, matplotlibcpp |
| `include/ls_extractor/impl/` | Algorithm headers: **smc.h**, **smf.h**, **hough.h** |
| `src/` | Implementations: **laser_node.cpp**, **visualizer.cpp**, **ls_test.cpp** |
| `src/impl/` | **smc.cpp**, **smf.cpp** (split/merge and related logic) |
| `msg/` | ROS messages: `LineSegment.msg`, `LineSegmentList.msg`, `PointWithCov.msg`, `PointCloudWithCov.msg` |
| `config/` | `example.yaml`, `example.rviz` |
| `launch/` | `laser.launch` (run line extraction on live scan topic) |

### 2.2 Key Components

- **LineSegmentExtractor** (`impl/smc.h`, `impl/smc.cpp`): Core algorithm. Takes a point cloud (range + angle or Cartesian) and produces a list of line segments. Uses split/merge (and related) logic; parameters come from ROS `line_extractor` namespace (e.g. from YAML).
- **SegmentVisualizer** (`visualizer.cpp`): Publishes line segments for RViz (e.g. markers).
- **laser_node** (`laser_node.cpp`): ROS node that subscribes to `sensor_msgs/LaserScan` (`scan`), converts ranges to points, runs `LineSegmentExtractor`, and visualizes segments. Used for live laser data.
- **ls_test**: Test/standalone executable for the extractor (no ROS dependency for core logic).
- **Libraries:** `smc`, `smf` (algorithm), `ls_visualizer` (visualization). `log_runner` in sparse_gslam links against `ls_visualizer` and the extractor.

### 2.3 ROS Usage (ls_extractor)

- **Topics:** Subscribes to `scan` (LaserScan); can publish line-segment markers.
- **Parameters:** `~config` (XmlRpc), `~frame_id`.
- **Messages:** Defines and uses `PointWithCov`, `PointCloudWithCov`, `LineSegment`, `LineSegmentList`.
- **Dependencies:** `roscpp`, `message_generation` / `message_runtime`, `tf`, `pcl_ros`. Build also uses **Python3** (NumPy) and **catkin**.

---

## 3. Package: `sparse_gslam`

**Purpose:** Run 2D graph SLAM using line segments as landmarks (ρ–θ parameterization), with pose graph, submaps, and loop closure. Supports multiple dataset formats and an embedded-friendly “thin” runner.

### 3.1 Directory Layout (summary)

| Path | Role |
|------|------|
| `include/` | Core headers: `data_provider.h`, `drone.h`, `graphs.h`, `submap.h`, `visualizer.h`, `multicloud2.h`, `pose_with_observation.h`, `odom_error_propagator.h`, `delta_vector.h`, etc. |
| `include/loop_closer/` | `submap_loop_closer.h` |
| `include/cartographer_bindings/` | Cartographer-based 2D types: range_data_2d, range_data_inserter_2d, fast_correlative_scan_matcher_2d, etc. |
| `include/g2o_bindings/` | Custom g2o types: `vertex_rhotheta.h`, `edge_se2_rhotheta.h` |
| `src/` | Core implementation: `log_runner.cpp`, `data_provider.cpp`, `drone.cpp`, `graphs.cpp`, `submap.cpp`, `submap_loop_closer.cpp`, `visualizer.cpp`, `multicloud2.cpp`, `pose_with_observation.cpp`, `converter.cpp` |
| `src/cartographer_bindings/` | Cartographer wrapper implementations (.cc) |
| `src/g2o_bindings/` | g2o custom vertex/edge implementations |
| `msg/` | `RawData.msg` (used by converter / ROS bag provider) |
| `launch/` | `log_runner.launch`, `thin_runner.launch`, `mapviz.launch`, plus controller, physical, virtual, takeoff |
| `config/` | `gamepad.yaml`, `swarm.yaml` |
| `datasets/` | Per-dataset dirs (e.g. `intel-lab/`, `mit-killian/`, `ev3/`) with `slam*.yaml`, `line_extractor.yaml`, and sometimes `.log` / `.txt` data references |
| `rviz_config/` | RViz configs for landmark, pose graph, odom, etc. |
| `scripts/` | Python: `controller.py`, `takeoff.py` |
| `cmake/` | `FindG2O.cmake` |

### 3.2 Main Executables and Libraries

- **log_runner** (main SLAM app): Reads data via a **DataProvider**, runs line extraction (ls_extractor), builds landmark and pose graphs, runs loop closure (submaps), and publishes corrected pose and TF. Linked with `sparse_slam`, `ls_visualizer`, `cartographer_bindings`, G2O, Boost.
- **sparse_slam** (library): Contains `graphs`, `visualizer`, `drone`, `submap`, `submap_loop_closer`, `pose_with_observation`, `multicloud2`.
- **cartographer_bindings**: Library wrapping Cartographer’s 2D probability grid, range data insertion, and fast correlative scan matching (used for submap building and matching).
- **g2o_bindings**: Custom g2o vertex (ρ–θ landmark) and edge (pose–landmark) for graph optimization.

---

## 4. Key Components and Responsibilities

### 4.1 Data Provider (`data_provider.h` / `data_provider.cpp`)

- **Role:** Abstract interface to get one frame at a time: `get_data(time, pose, full_range)`.
- **Implementations:**
  - **CarmenLogDataProvider**: CARMEN FLASER log format.
  - **FR079DataProvider**: FR079 format (odom + FLASER).
  - **StanfordLogDataProvider**, **IntelOregonLogDataProvider**, **USCDataProvider**: Dataset-specific text logs (position + laser).
  - **EV3DataProvider**: Ultrasonic-style data; calibration and filtering (e.g. average/median) for sparse range; used for embedded/EV3.
  - **ROSBagDataProvider**: Reads from ROS bag (e.g. Crazyflie state + ranger); synchronizes two RawData topics and fills pose + 4D range.
- **Factory:** `create_data_provider(name, fpath)` selects provider by name (e.g. `"carmen"`, `"ev3"`, `"drone_bag"`). Dataset YAML specifies which name to use.

### 4.2 Drone (`drone.h` / `drone.cpp`)

- **Role:** Central state and logic for one “robot”: odometry correction, landmark graph, pose graph, loop closer, TF.
- **Responsibilities:**
  - Holds **LandmarkGraph** and **PoseGraph** (g2o optimizers).
  - **SubmapLoopCloser**: Builds submaps and runs loop closure.
  - **OdomErrorPropagator**: Propagates odometry uncertainty (covariance).
  - On each scan + odom: applies `odom_map_tf`, computes corrected pose, updates **PoseWithObservation** (range data in map frame), runs line extraction (ls_extractor), associates/creates landmarks (ρ–θ), adds pose–landmark edges, runs landmark optimization, triggers submap matching and pose-graph optimization when needed.
  - Publishes corrected pose and TF (`odom` ↔ `base_link` with map-based correction).

### 4.3 Graphs (`graphs.h` / `graphs.cpp`)

- **LandmarkGraph:**
  - Vertices: **g2o::VertexSE2** (poses), **g2o::VertexRhoTheta** (line landmarks).
  - Edges: **g2o::EdgeSE2** (odometry), **g2o::EdgeSE2RhoTheta** (pose–landmark).
  - Optimizer: Levenberg–Marquardt (Eigen linear solver).
  - Thread-safe access with `boost::shared_mutex`; supports save/load of landmarks.

- **PoseGraph:**
  - Vertices: **g2o::VertexSE2**; edges: **g2o::EdgeSE2** (odometry + loop closures).
  - Optimizer: Gauss–Newton.
  - Tracks which edges are loop closures vs false positives.

### 4.4 Submap and Loop Closure (`submap.h` / `submap.cpp`, `submap_loop_closer.h` / `submap_loop_closer.cpp`)

- **Submap:**
  - Uses Cartographer’s **ProbabilityGrid** (and high-res grid) for 2D occupancy.
  - Built from **RangeData2D** (multi-range) inserted via **MultirangeDataInserter**.
  - After “fixing”, provides a **FastCorrelativeScanMatcher2D** for matching.
  - Can export to **nav_msgs::OccupancyGrid** for visualization (when `VISUALIZE_SUBMAP` is set).

- **SubmapLoopCloser:**
  - Builds submaps along the trajectory (length-based) from **PoseWithObservation** range data.
  - Tries to match current trajectory against previous submaps (fast correlative + Ceres refinement).
  - When a loop is found, adds **g2o::EdgeSE2** constraints to the pose graph and runs pose-graph optimization.
  - Uses a thread pool for parallel work; parameters (search windows, resolution, DCS kernel, etc.) come from SLAM config.

### 4.5 PoseWithObservation (`pose_with_observation.h` / `pose_with_observation.cpp`)

- **Role:** One node in the trajectory: g2o **VertexSE2** + **EdgeSE2** (odometry) + **sensor::RangeData2D** (scan in map frame) + odom deltas.
- **Responsibilities:**
  - Construct range data from **LaserScan** and cos/sin table.
  - Static method to build a combined multi-range point set from a window of poses (for submap building).

### 4.6 MulticloudConverter (`multicloud2.h` / `multicloud2.cpp`)

- **Role:** Converts odometry deltas + current scan TF into a unified representation (e.g. point cloud with covariance, or scan) for the pipeline; uses **OdomErrorPropagator** for uncertainty. Used by **log_runner** when building the scan/range input for the rest of the SLAM stack.

### 4.7 Odometry Error Propagation (`odom_error_propagator.h`)

- **Role:** Propagate pose and covariance under odometry motion model (Jacobian-based). Used by **Drone** and **MulticloudConverter** to maintain corrected pose and uncertainty.

### 4.8 Visualizer (`visualizer.h` / `visualizer.cpp`)

- **Role:** ROS-side visualization for SparseGSLAM: landmarks, pose graph, corrected pose, etc. Can be started/stopped at a given rate; used by **log_runner** when running with full visualization (e.g. `log_runner.launch`). In **thin_runner** mode, visualization can be reduced or disabled to save resources on embedded platforms.

### 4.9 Log Runner (`log_runner.cpp`)

- **Role:** Main entry point. Loads SLAM and line_extractor config from ROS params; creates **DataProvider** (from dataset name/path); constructs **MulticloudConverter**, **LineSegmentExtractor**, **Drone**, and **Visualizer**. Main loop: pull data from provider → update odom/scans → convert to scan → extract segments → feed **Drone::msgCallback** (logical equivalent) → periodic submap matching and optimization. Can optionally record topics to a bag (e.g. in **thin_runner.launch**).

### 4.10 G2O Bindings (`g2o_bindings/`)

- **VertexRhoTheta:** Landmark parameterized by (ρ, θ) in 2D; stores segment endpoints and distance; used in landmark graph.
- **EdgeSE2RhoTheta:** Binary edge between **VertexSE2** (pose) and **VertexRhoTheta** (line); error in (ρ, θ) from observed segment.
These tie the ls_extractor line segments to the g2o landmark graph.

### 4.11 Cartographer Bindings (`cartographer_bindings/`)

- **RangeData2D** / **RangeDataInserter**: 2D range data and insertion into Cartographer-style probability grids.
- **FastCorrelativeScanMatcher2D** / **CorrelativeScanMatcher2D**: Branch-and-bound scan matching.
- **CeresScanMatcher2D** (header only in tree): Used for refinement in loop closure.
These provide submap representation and scan matching without depending on full Cartographer pipeline.

### 4.12 Converter (`converter.cpp`)

- **Role:** Standalone node for real robot data: subscribes to RawData topics (e.g. Crazyflie state + ranger), publishes odometry and TF, and can feed a multi-range/point cloud. Used when data comes from live ROS topics instead of log files.

### 4.13 Datasets (`datasets/`)

- Each subdir (e.g. `intel-lab/`, `mit-killian/`, `ev3/`) typically contains:
  - **slam.yaml** (or **slam-4.yaml**, **slam-30.yaml**, etc.): SLAM parameters (data_provider name, scan size, range_max, match_interval, loop closure, etc.).
  - **line_extractor.yaml**: Parameters for ls_extractor.
  - Optional **.log** / **.txt** data files referenced by dataset name.
- **sweep.py**, **eval.sh**, **gen_*_table.py**, etc.: Evaluation and plotting (e.g. error vs number of beams, comparison with GMapping).

---

## 5. Launch Flows

- **log_runner.launch:** Full run with RViz (landmark + pose graph). Loads dataset-specific `slam*.yaml` and `line_extractor.yaml`, runs `log_runner` and static TF `map` → `odom`.
- **thin_runner.launch:** Same `log_runner` with reduced or no visualization; records selected topics (e.g. `/pose_map`, `/corrected_pose`, `/landmarks`, …) to `bagfiles/out.bag` for later inspection on a machine with a GUI.
- **mapviz.launch:** Plays back `bagfiles/out.bag` and opens RViz configs to visualize saved pose graph and landmarks (no SLAM computation).

---

## 6. External Dependencies (Libraries and ROS)

### 6.1 ROS (Robot Operating System)

- **Build / middleware:** Catkin workspace; packages use `catkin_make`.
- **roscpp:** C++ nodes (log_runner, laser_node, converter), publishers, subscribers, parameters (XmlRpc), timing.
- **rospy:** Used by sparse_gslam for scripts (e.g. controller, takeoff).
- **std_msgs, geometry_msgs, sensor_msgs, nav_msgs:** Standard message types (Odometry, LaserScan, PoseStamped, OccupancyGrid, etc.).
- **tf / tf2_ros:** Transform tree (`map` → `odom` → `base_link`), TransformBroadcaster, TransformListener; static TF for map↔odom.
- **message_generation / message_runtime:** Custom messages (RawData, LineSegment, PointCloudWithCov, etc.).
- **visualization_msgs:** Markers for landmarks, poses, and other RViz overlays.
- **pcl_ros:** Point cloud types and ROS conversion (e.g. in multicloud2).
- **rosbag:** Play/record in thin_runner and mapviz; ROSBagDataProvider reads RawData from bags.
- **Optional (from README):** `jsk-rviz-plugins`, `navigation`, `joy` for full demo/UI.

### 6.2 Google Cartographer

- **Use:** 2D occupancy grid (ProbabilityGrid), range data insertion, and **fast correlative scan matching** (branch-and-bound) for submap building and loop-closure matching.
- **Where:** `cartographer_bindings` wrap Cartographer’s C++ API (range_data_2d, range_data_inserter_2d, fast_correlative_scan_matcher_2d). Not the full Cartographer SLAM node-only grid + matcher.

### 6.3 g2o (General Graph Optimization)

- **Use:** Sparse graph optimization for both landmark and pose graphs.
- **Types used:** Standard **VertexSE2**, **EdgeSE2**; custom **VertexRhoTheta** and **EdgeSE2RhoTheta** for line landmarks.
- **Solvers:** Eigen-based linear solver; Levenberg–Marquardt for landmark graph, Gauss–Newton for pose graph.
- **Location:** Found via `FindG2O.cmake`; linked as G2O core, types_slam2d, solvers (e.g. slam2d_linear, structure_only, solver_eigen).

### 6.4 Eigen

- **Use:** Linear algebra everywhere: poses, covariances, points, Jacobians (e.g. OdomErrorPropagator), aligned containers for g2o and Cartographer types.

### 6.5 Boost

- **Use:** `boost::shared_mutex` for graph locking; `boost::optional` (e.g. submap matcher); possibly other utilities (e.g. bind in laser_node).
- **Build:** `find_package(Boost REQUIRED COMPONENTS iostreams)`.

### 6.6 OpenCV

- **Use:** Required by sparse_gslam (e.g. image or matrix utilities; exact usage is in OpenCV-dependent sources).

### 6.7 Lua

- **Use:** `find_package(Lua REQUIRED)` in sparse_gslam-likely for Cartographer option parsing or config (Cartographer uses Lua for config).

### 6.8 Python 3

- **Use:** ls_extractor (NumPy for algorithm or visualization); sparse_gslam scripts and possibly bindings; dataset scripts (e.g. sweep.py, gen_*_table.py).

### 6.9 PCL (Point Cloud Library)

- **Use:** Point cloud types and processing in multicloud conversion (pcl_ros brings PCL in).

### 6.10 absl (Abseil)

- **Use:** Required by sparse_gslam; Cartographer and related code often use Abseil for strings, logging, or containers.

### 6.11 Optional: matplotlib-cpp

- **Use:** Header in ls_extractor (`matplotlibcpp.h`) for optional plotting (e.g. debug or SHOW_MATCH in submap_loop_closer).

---

## 7. Summary Diagram (Conceptual)

```
Data (log / bag / live)
        │
        ▼
  DataProvider -------------------------------------------------► get_data(time, pose, full_range)
        │
        ▼
  MulticloudConverter (if needed) ------------------------------► scan / point cloud
        │
        ▼
  LineSegmentExtractor (ls_extractor) --------------------------► segments (ρ–θ)
        │
        ▼
  Drone::msgCallback
        │
        ├-- PoseWithObservation (range data + pose)
        ├-- LandmarkGraph (VertexRhoTheta + EdgeSE2RhoTheta) ----► g2o optimization
        ├-- PoseGraph (VertexSE2 + EdgeSE2) ---------------------► g2o optimization
        ├-- SubmapLoopCloser (submaps + scan matching) ----------► Cartographer bindings
        └-- TF + corrected pose ---------------------------------► ROS (tf2, topics)
```

---

This file should be kept in sync with the codebase when adding packages, nodes, or major dependencies. For build and run instructions, see **README.md**.
