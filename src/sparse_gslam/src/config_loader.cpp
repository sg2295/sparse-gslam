#include "config_loader.h"
#include "ls_extractor/defs.h"

#include <yaml-cpp/yaml.h>

#include <stdexcept>

static double get_double(const YAML::Node& node, const char* key, double default_val) {
    const YAML::Node& n = node[key];
    return n ? n.as<double>() : default_val;
}

static int get_int(const YAML::Node& node, const char* key, int default_val) {
    const YAML::Node& n = node[key];
    return n ? n.as<int>() : default_val;
}

static std::string get_string(const YAML::Node& node, const char* key, const std::string& default_val) {
    const YAML::Node& n = node[key];
    return n ? n.as<std::string>() : default_val;
}

SlamConfig load_slam_config(const std::string& path) {
    YAML::Node root = YAML::LoadFile(path);
    if (!root) {
        throw std::runtime_error("Failed to load slam config: " + path);
    }
    SlamConfig c;
    c.std_x = get_double(root, "std_x", c.std_x);
    c.std_y = get_double(root, "std_y", c.std_y);
    c.std_w = get_double(root, "std_w", c.std_w);
    c.std_r = get_double(root, "std_r", c.std_r);
    c.angle_min = get_double(root, "angle_min", c.angle_min);
    c.angle_max = get_double(root, "angle_max", c.angle_max);
    c.range_min = get_double(root, "range_min", c.range_min);
    c.range_max = get_double(root, "range_max", c.range_max);
    c.scan_size = get_int(root, "scan_size", c.scan_size);
    c.multicloud_size = get_int(root, "multicloud_size", c.multicloud_size);
    c.min_translation_for_pose = get_double(root, "min_translation_for_pose", c.min_translation_for_pose);
    c.min_rotation_for_pose = get_double(root, "min_rotation_for_pose", c.min_rotation_for_pose);
    c.landmark_max_gap = get_double(root, "landmark_max_gap", c.landmark_max_gap);
    c.landmark_max_dist = get_double(root, "landmark_max_dist", c.landmark_max_dist);
    c.landmark_assoc_thresh = get_double(root, "landmark_assoc_thresh", c.landmark_assoc_thresh);
    c.last_traj_length = get_double(root, "last_traj_length", c.last_traj_length);
    c.loop_closure_min_score = get_double(root, "loop_closure_min_score", c.loop_closure_min_score);
    c.angular_search_window = get_double(root, "angular_search_window", c.angular_search_window);
    c.linear_search_window = get_double(root, "linear_search_window", c.linear_search_window);
    c.branch_and_bound_depth = get_int(root, "branch_and_bound_depth", c.branch_and_bound_depth);
    c.hit_probability = get_double(root, "hit_probability", c.hit_probability);
    c.miss_probability = get_double(root, "miss_probability", c.miss_probability);
    c.max_match_distance = get_double(root, "max_match_distance", c.max_match_distance);
    c.submap_resolution = get_double(root, "submap_resolution", c.submap_resolution);
    c.submap_trajectory_length = get_double(root, "submap_trajectory_length", c.submap_trajectory_length);
    c.submap_overlap_poses = get_int(root, "submap_overlap_poses", c.submap_overlap_poses);
    c.last_submap_not_match = get_int(root, "last_submap_not_match", c.last_submap_not_match);
    c.loop_closing_threads = get_int(root, "loop_closing_threads", c.loop_closing_threads);
    c.dcs_phi = get_double(root, "dcs_phi", c.dcs_phi);
    c.match_interval = get_int(root, "match_interval", c.match_interval);
    c.data_provider = get_string(root, "data_provider", c.data_provider);
    c.visualize_rate = get_int(root, "visualize_rate", c.visualize_rate);
    c.map_resolution = get_double(root, "map_resolution", c.map_resolution);
    return c;
}

void load_line_extractor_config(const std::string& path, ls_extractor::Params& out) {
    YAML::Node root = YAML::LoadFile(path);
    if (!root) {
        throw std::runtime_error("Failed to load line_extractor config: " + path);
    }
    out.max_line_gap = get_double(root, "max_line_gap", out.max_line_gap);
    out.min_line_length = get_double(root, "min_line_length", out.min_line_length);
    out.min_line_points = get_int(root, "min_line_points", out.min_line_points);
    out.cluster_threshold = get_double(root, "cluster_threshold", out.cluster_threshold);
    out.min_split_dist = get_double(root, "min_split_dist", out.min_split_dist);
    out.outlier_dist = get_double(root, "outlier_dist", out.outlier_dist);
    out.rmse_thresh = get_double(root, "rmse_thresh", out.rmse_thresh);
}
