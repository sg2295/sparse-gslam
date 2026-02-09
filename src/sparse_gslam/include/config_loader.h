#pragma once

#include <string>

namespace ls_extractor {
struct Params;
}

struct SlamConfig {
    double std_x = 0.2;
    double std_y = 1.0;
    double std_w = 1.0;
    double std_r = 0.2;
    double angle_min = -1.5707963267948966;
    double angle_max = 1.5533430342749532;
    double range_min = 0.0;
    double range_max = 5.0;
    int scan_size = 30;
    int multicloud_size = 180;
    double min_translation_for_pose = 0.5;
    double min_rotation_for_pose = 0.5235987755982989;  // M_PI/6
    double landmark_max_gap = 0.5;
    double landmark_max_dist = 10.0;
    double landmark_assoc_thresh = 0.4;
    double last_traj_length = 5.0;
    double loop_closure_min_score = 0.55;
    double angular_search_window = 1.0;
    double linear_search_window = 5.0;
    int branch_and_bound_depth = 5;
    double hit_probability = 0.7;
    double miss_probability = 0.4;
    double max_match_distance = 10.0;
    double submap_resolution = 0.08;
    double submap_trajectory_length = 6.0;
    int submap_overlap_poses = 0;
    int last_submap_not_match = 3;
    int loop_closing_threads = 8;
    double dcs_phi = 10.0;
    int match_interval = 25;
    std::string data_provider = "carmen";
    int visualize_rate = 2;
    double map_resolution = 0.08;
};

SlamConfig load_slam_config(const std::string& path);

void load_line_extractor_config(const std::string& path, ls_extractor::Params& out);
