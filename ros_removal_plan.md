# Plan: Remove ROS and Get MVP Running for Testing

This plan refactors ROS fully out of SparseGSLAM so you can build and run the SLAM pipeline without a ROS installation. The goal is a minimal viable path to run log-based SLAM (e.g. CARMEN logs) and start testing.

---

## 1. Scope: What Stays vs What Goes

**Keep (no ROS):**
- All **file-based DataProviders**: `CarmenLogDataProvider`, `FR079DataProvider`, `StanfordLogDataProvider`, `IntelOregonLogDataProvider`, `EV3DataProvider` (and any other that reads from disk).
- Core SLAM: `Drone`, `LandmarkGraph`, `PoseGraph`, `SubmapLoopCloser`, line extraction (`ls_extractor` algorithm), Cartographer bindings, g2o bindings.
- Dataset YAML configs under `datasets/*/` (slam*.yaml, line_extractor.yaml) as the single source of config.
- Existing log datasets (e.g. `ev3/*.log`, or any CARMEN/Stanford-style logs you add).

**Remove or isolate:**
- **ROSBagDataProvider** and any provider that uses `rosbag` / ROS topics. Either remove from the factory or guard with `#ifdef USE_ROS` and do not build when building standalone.
- **converter.cpp** (ROS node for live RawData topics). Do not build in standalone.
- **laser_node.cpp** (ROS node for live LaserScan). Do not build in standalone.
- **Visualizer** ROS publishers and RViz. Replace with a no-op or optional file/console output for MVP.
- **Python scripts** that depend on `rospy` (`controller.py`, `takeoff.py`). Leave as-is but do not require for MVP.
- **my_convert.py** (rosbag). Optional later or replace with a non-ROS export path.
- **Launch files, package.xml, rosparam**. Replace with CLI args + YAML loading.

**Replace with minimal types:**
- `sensor_msgs::LaserScan` → a small **Scan** struct (ranges, angle_min, angle_max, angle_increment, range_max, timestamp).
- `nav_msgs::Odometry` / pose usage → **Pose** or reuse **g2o::SE2** plus a timestamp where needed.
- `tf::Transform` → **Eigen::Isometry2f** or **g2o::SE2** (you already use g2o::SE2 for poses).
- `ros::Time` → **double** (seconds).
- ROS **XmlRpc** config → **YAML** (e.g. yaml-cpp) and simple structs or key lookup.

---

## 2. Replacement Types (Single Header)

Add a small header, e.g. `include/slam_types.h` (or under `sparse_gslam/include/`), used by all code that currently depends on ROS message types:

- **Scan**: `std::vector<float> ranges`; `double angle_min, angle_max, angle_increment, range_min, range_max`; `double stamp` (seconds). No frame_id for MVP.
- **PoseStamped** (or just pose + time): `g2o::SE2 pose`; `double stamp`.
- **Transform**: use **Eigen::Isometry2f** or **g2o::SE2** everywhere instead of `tf::Transform`.

Then:
- **PoseWithObservation**: construct from `Scan` + table + `g2o::SE2`; use `stamp` instead of `scan.header.stamp.toSec()`.
- **RangeData2D::insert_data**: take the new **Scan** type instead of `sensor_msgs::LaserScan`.
- **Drone::msgCallback**: take `Scan` and a pose+stamp (or a minimal **Odom** struct: pose + stamp).
- **MulticloudConverter::update**: take `double stamp`, `DeltaVector`, and `g2o::SE2` (or Eigen transform) instead of `ros::Time` and `tf::Transform`.

This keeps the rest of the algorithm unchanged while removing ROS message and TF types from the core path.

---

## 3. Config Loading

- **Input**: One or two YAML files (slam config + line_extractor config) and a few CLI arguments.
- **Mechanism**: Use **yaml-cpp** to load YAML. Expose config via a simple struct or a small wrapper (e.g. `SlamConfig`, `LineExtractorConfig`) populated from the YAML nodes. No XmlRpc.
- **CLI for log_runner**: e.g.
  - `--dataset_dir`, `--dataset_name`, `--slam_config` (path to slam*.yaml), `--line_extractor_config` (path to line_extractor.yaml), `--rate`, `--realtime`.
  - Or a single `--config` that points to a top-level YAML that includes paths to dataset_dir, dataset_name, slam YAML, line_extractor YAML, rate, realtime.

Dataset dir + name + ".log" is then used for `create_data_provider(..., dataset_dir + dataset_name + ".log")` as today. Prefer reusing existing `datasets/<name>/slam*.yaml` and `line_extractor.yaml` so one run could be: `--dataset_dir src/sparse_gslam/datasets/ev3/ --dataset_name ev3-69 --slam_config src/sparse_gslam/datasets/ev3/slam.yaml --line_extractor_config ...`.

---

## 4. Component-by-Component Changes

| Component | Change |
|-----------|--------|
| **data_provider.cpp** | Keep all file-based providers. Remove or `#ifdef USE_ROS` **ROSBagDataProvider** and its creation in `create_data_provider` for standalone build. |
| **log_runner.cpp** | No `ros::init`/`NodeHandle`. Load config from YAML + CLI. Build **Scan** and pose from **DataProvider** output; call **MulticloudConverter::update** and **Drone::msgCallback** with new types. Replace `ros::ok()` with a flag (e.g. run until provider exhausts). Replace `ros::Rate` with `std::this_thread::sleep_for`. |
| **Drone** | Constructor: no `NodeHandle`; take config struct. Do not create TF listener; set `odom_map_tf` to identity (map = odom). Do not create publishers; drop or no-op `cor_pose_pub`. **msgCallback** signature: segments, **Scan** (or pose+stamp), **Scan** again for the scan passed to PoseWithObservation. |
| **MulticloudConverter** | No `NodeHandle` or publishers. Constructor takes config struct. **update(stamp, deltas, pose)** with `g2o::SE2` (or Eigen) instead of `tf::Transform`. Internally use Eigen for transforms; replace `pcl_ros::transformPointCloud` with PCL + Eigen transform (no ROS). |
| **PoseWithObservation** | Construct from **Scan** + table + `g2o::SE2`; use `scan.stamp` instead of `scan.header.stamp.toSec()`. |
| **RangeData2D** | **insert_data** takes **Scan** (and table, trans, rot) instead of `sensor_msgs::LaserScan`. |
| **Submap** | Keep grid logic. **publish_without_compute** is only used from Visualizer; for MVP either remove the call or make it a no-op when built without ROS. |
| **Visualizer** | For MVP: implement a **NoOpVisualizer** or stub that satisfies the same interface but does nothing (or writes landmarks to file at the end). Alternatively keep the class but guard all ROS includes and publisher usage with `#ifdef USE_ROS` and in standalone build link a no-op implementation. |
| **ls_extractor** | **parseParams**: add an overload that takes a simple struct or YAML node (from yaml-cpp) instead of `XmlRpc::XmlRpcValue`. **SegmentVisualizer** / **PCVisualizer**: not needed for log_runner MVP; only **LineSegmentExtractor** is. So log_runner uses only the extractor and its params, not the ROS visualizer. |
| **ls_extractor/ros_utils.h** | Replace **parseParams(XmlRpc)** with **parseParams** from YAML or a config struct so the standalone build does not include `ros/ros.h`. |

---

## 5. Build System: Standalone CMake (No Catkin)

- **Top level**: New CMake root (e.g. `CMakeLists.txt` at repo root) that does **not** use catkin. It sets C++ standard, build type (Release/Debug), and adds two subdirectories: `src/ls_extractor` and `src/sparse_gslam` (or a single `src` that builds both).
- **ls_extractor**: Build as a library (algorithm + optional ls_test). No roscpp, no message_generation. Dependencies: Eigen, PCL (if any), and for ls_test optionally matplotlib-cpp. Remove or ifdef **laser_node** and ROS-dependent **visualizer** for the standalone build.
- **sparse_gslam**: Build as library (graphs, drone, submap, loop closer, pose_with_observation, multicloud2, cartographer_bindings, g2o_bindings) + one executable **log_runner**. Find packages: G2O, Eigen, Boost, PCL, Lua, OpenCV, yaml-cpp, absl. No catkin, no roscpp/tf2_ros/pcl_ros. Optional: **FindG2O.cmake** and similar.
- **Executable**: **log_runner** links sparse_gslam lib, ls_extractor lib, and uses the new config + types. No ROS.
- **Eviction**: Do not build converter, laser_node, and optionally submap_test (or adapt submap_test to not use ros::init). Do not build ROS messages.

Keep the existing `src/CMakeLists.txt` (catkin toplevel) in the tree if you want to restore a ROS build later; the new root `CMakeLists.txt` is used for the standalone MVP. You can use a single CMakeLists per package that supports both ROS and standalone via a option (e.g. `BUILD_STANDALONE`) if you prefer.

---

## 6. Execution Flow for MVP

1. Build: from repo root, `mkdir build && cd build && cmake -DCMAKE_BUILD_TYPE=Release .. && make` (or use the new CMake root).
2. Run:  
   `./log_runner --dataset_dir <path_to_dataset_dir> --dataset_name <name> --slam_config <path_to_slam.yaml> --line_extractor_config <path_to_line_extractor.yaml> [--rate 100000] [--realtime false]`  
   With dataset_dir + dataset_name + ".log" pointing to an existing CARMEN (or other file-based) log.
3. No roscore, no RViz. Pipeline runs until the log ends; then optional final loop closure and landmark save (e.g. `landmarks.txt`) as today.
4. Success criteria: same file-based providers run, same core SLAM and loop closure, landmarks saved; no ROS runtime.

---

## 7. Suggested Order of Implementation

1. **Add slam_types.h** with Scan, optional Odom/PoseStamped, and document where Transform is replaced by g2o::SE2/Eigen.
2. **Add YAML config loading** (yaml-cpp): load slam*.yaml and line_extractor.yaml into structs; add CLI parsing (e.g. with a small helper or getopt).
3. **Refactor MulticloudConverter** to drop ROS (NodeHandle, ros::Time, tf::Transform); use SlamConfig + Scan + g2o::SE2; replace pcl_ros with PCL + Eigen.
4. **Refactor PoseWithObservation and RangeData2D** to use Scan and double stamp.
5. **Refactor Drone** to take config struct, no TF listener (identity map–odom), no publishers; **msgCallback** with new types.
6. **Refactor log_runner**: YAML + CLI, build Scan/pose from provider, call MulticloudConverter and Drone with new types, replace ros::Rate/ros::ok.
7. **ls_extractor**: Add YAML-based (or struct) parseParams; log_runner uses it; avoid including ros_utils that pulls in ROS.
8. **DataProvider factory**: Remove or ifdef ROSBagDataProvider for standalone.
9. **Visualizer**: Stub or no-op for standalone; log_runner calls it only if enabled (or always call no-op).
10. **Standalone CMake**: New root CMakeLists, ls_extractor and sparse_gslam as non-ROS libs, log_runner executable, all deps found without catkin.
11. **Smoke test**: Build and run with one dataset (e.g. ev3 or a small CARMEN log) and confirm landmarks.txt and no ROS.

---

## 8. Files to Touch (Summary)

- **New**: `slam_types.h` (or equivalent), root `CMakeLists.txt` (standalone), possibly a small `config_loader.h/.cpp` for YAML.
- **Modify**: `data_provider.cpp` (ROSBagDataProvider), `log_runner.cpp`, `drone.h/cpp`, `multicloud2.h/cpp`, `pose_with_observation.h/cpp`, `range_data_2d.h/cc`, `visualizer.h/cpp` (stub/no-op path), `submap.cpp` (publish no-op or ifdef), `ls_extractor` params and ros_utils, `ls_extractor` and `sparse_gslam` CMakeLists for standalone build.

After this, you can run and test the SLAM pipeline locally without ROS and iterate on datasets and parameters using YAML and CLI only.
