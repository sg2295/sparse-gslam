#include "config_loader.h"
#include "data_provider.h"
#include "drone.h"
#include "multicloud2.h"
#include "slam_types.h"
#include "visualizer.h"

#include "g2o_bindings/vertex_rhotheta.h"
#include "ls_extractor/impl/smc.h"

#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

using namespace std::chrono;
constexpr float NaN = std::numeric_limits<float>().quiet_NaN();

static void parse_args(int argc, char** argv, std::string& dataset_dir, std::string& dataset_name,
                      std::string& slam_config_path, std::string& line_extractor_config_path, int& rate,
                      bool& realtime) {
    for (int i = 1; i < argc; i++) {
        if (std::strcmp(argv[i], "--dataset_dir") == 0 && i + 1 < argc) {
            dataset_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--dataset_name") == 0 && i + 1 < argc) {
            dataset_name = argv[++i];
        } else if (std::strcmp(argv[i], "--slam_config") == 0 && i + 1 < argc) {
            slam_config_path = argv[++i];
        } else if (std::strcmp(argv[i], "--line_extractor_config") == 0 && i + 1 < argc) {
            line_extractor_config_path = argv[++i];
        } else if (std::strcmp(argv[i], "--rate") == 0 && i + 1 < argc) {
            rate = std::stoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--realtime") == 0 && i + 1 < argc) {
            realtime = (std::strcmp(argv[++i], "true") == 0);
        }
    }
}

int main(int argc, char** argv) {
    std::string dataset_dir, dataset_name, slam_config_path, line_extractor_config_path;
    int rate = 100000;
    bool realtime = false;
    parse_args(argc, argv, dataset_dir, dataset_name, slam_config_path, line_extractor_config_path, rate, realtime);

    if (slam_config_path.empty() || line_extractor_config_path.empty() || dataset_dir.empty() || dataset_name.empty()) {
        std::cerr << "Usage: " << argv[0]
                  << " --dataset_dir DIR --dataset_name NAME --slam_config YAML --line_extractor_config YAML "
                     "[--rate N] [--realtime true|false]\n";
        return 1;
    }

    SlamConfig slam_config = load_slam_config(slam_config_path);
    ls_extractor::Params ls_params;
    load_line_extractor_config(line_extractor_config_path, ls_params);

    DeltaVector deltas;
    g2o::SE2 cur_pose, zero_pose, last_pose(NaN, NaN, NaN);
    double last_stamp = 0.0;
    Scan full_scan;
    full_scan.range_min = 0.0;
    full_scan.range_max = slam_config.range_max;
    full_scan.angle_min = slam_config.angle_min;
    full_scan.angle_max = slam_config.angle_max;
    std::vector<float>& full_range = full_scan.ranges;

    const int sample_size = slam_config.scan_size;
    const float range_max = static_cast<float>(slam_config.range_max);
    const int m_interval = slam_config.match_interval;

    MulticloudConverter pc_converter(slam_config);
    ls_extractor::LineSegmentExtractor extractor;
    extractor.params = ls_params;

    Drone drone(slam_config);
    Visualizer slam_vis(drone, slam_config);

    auto provider = create_data_provider(slam_config.data_provider, dataset_dir + dataset_name + ".log");
    double time = -1e10;

    auto callback = [&](int k) {
        full_scan.stamp = time;
        if (!std::isnan(last_pose[0])) {
            auto delta = last_pose.inverse() * cur_pose;
            zero_pose = zero_pose * delta;
            deltas.push_back({time - last_stamp, delta});
            last_pose = cur_pose;
        }
        last_pose = cur_pose;
        last_stamp = time;

        g2o::SE2 current_scan_pose(zero_pose[0], zero_pose[1], zero_pose[2]);

        full_scan.angle_increment =
            (full_scan.angle_max - full_scan.angle_min) / (full_range.size() > 1 ? static_cast<double>(full_range.size() - 1) : 1.0);
        if (sample_size == static_cast<int>(full_range.size())) {
            std::memcpy(pc_converter.scan.ranges.data(), full_range.data(), sample_size * sizeof(float));
            const double angle_inc = (full_scan.angle_max - full_scan.angle_min) / (sample_size > 1 ? sample_size - 1 : 1);
            for (int j = 0; j < sample_size; j++) {
                float angle = static_cast<float>(full_scan.angle_min + angle_inc * j);
                pc_converter.table[j].cos_v = cosf(angle);
                pc_converter.table[j].sin_v = sinf(angle);
            }
        } else {
            int increment = full_range.size() / (sample_size - 1);
            for (int j = 0, i = 0; j < sample_size - 1; j++, i += increment) {
                pc_converter.scan.ranges[j] = std::min(full_range[i], range_max);
                float angle = static_cast<float>(pc_converter.scan.angle_min + full_scan.angle_increment * i);
                pc_converter.table[j].cos_v = cosf(angle);
                pc_converter.table[j].sin_v = sinf(angle);
            }
            pc_converter.table.back().cos_v = cosf(static_cast<float>(pc_converter.scan.angle_max));
            pc_converter.table.back().sin_v = sinf(static_cast<float>(pc_converter.scan.angle_max));
            pc_converter.scan.ranges.back() = full_range.back();
        }
        pc_converter.scan.stamp = time;

        bool multicloud_ready = pc_converter.update(time, deltas, current_scan_pose);
        if (multicloud_ready)
            extractor.extract_lines(pc_converter.pcv);
        drone.msgCallback(extractor.segments, current_scan_pose, time, pc_converter.scan);
        if (multicloud_ready && k % m_interval == 0) {
            drone.loop_closer.precompute();
            drone.loop_closer.match();
        }
    };

    auto final_cleanup = [&drone, &slam_vis, &time]() {
        std::cout << "Number of landmarks: " << drone.lm_graph.landmarks.size() << " | "
                  << "Number of poses: " << drone.pose_graph.poses.size() << " | "
                  << "Loop closures: " << drone.pose_graph.closures.size() << std::endl;
        drone.loop_closer.loop_closure_min_score = 0.5;
        drone.loop_closer.precompute();
        drone.loop_closer.match();

        for (auto& edge : drone.pose_graph.all_closures) {
            edge.computeError();
            if (edge.chi2() > 11.345) {
                std::cout << "removing edge: " << edge.chi2() << std::endl;
                drone.pose_graph.opt.removeEdge(&edge);
                drone.pose_graph.closures.erase(&edge);
                drone.pose_graph.false_closures.insert(&edge);
            }
        }

        drone.pose_graph.opt.initializeOptimization();
        drone.pose_graph.opt.optimize(20);
        slam_vis.visualize_landmarks(time);
    };

    if (realtime) {
        std::cout << "using simulated realtime node" << std::endl;
        std::atomic<bool> flag{provider->get_data(time, cur_pose, full_range)};
        std::thread lc_thread([&]() {
            while (flag) {
                drone.loop_closer.precompute();
                drone.loop_closer.match();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            final_cleanup();
        });
        double prev_time = time;
        callback(-1);
        while (flag) {
            flag = provider->get_data(time, cur_pose, full_range);
            auto prev_clock = steady_clock::now();
            callback(-1);
            double time_diff = time - prev_time;
            double sleep_time = time_diff / rate - (steady_clock::now() - prev_clock).count() * 1e-9;
            prev_time = time;
            if (sleep_time > 0.0) {
                std::this_thread::sleep_for(std::chrono::duration<double>(sleep_time));
            }
        }
        lc_thread.join();
    } else {
        std::cout << "using fix rate node" << std::endl;
        int k = 0;
        if (!provider->get_data(time, cur_pose, full_range)) {
            std::cerr << "No data from provider.\n";
            return 1;
        }
        callback(k++);
        while (provider->get_data(time, cur_pose, full_range)) {
            callback(k);
            std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / rate));
            k++;
        }
        final_cleanup();
    }

    std::string landmarks_path = "landmarks.txt";
    std::string poses_path = "poses.txt";
    drone.lm_graph.save_landmarks(landmarks_path);
    drone.pose_graph.save_poses(poses_path);
    std::cout << "Saved landmarks to " << std::filesystem::absolute(landmarks_path).string() << " ("
              << drone.lm_graph.landmarks.size() << " landmarks)" << std::endl;
    std::cout << "Saved poses to " << std::filesystem::absolute(poses_path).string() << " ("
              << drone.pose_graph.poses.size() << " poses)" << std::endl;
    std::cout << "Visualize with: python scripts/visualize_slam_results.py " << poses_path << " " << landmarks_path << std::endl;
    std::cout << "Log runner finished." << std::endl;
    return 0;
}
