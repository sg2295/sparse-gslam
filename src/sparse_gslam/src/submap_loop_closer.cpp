#include "loop_closer/submap_loop_closer.h"

#include "drone.h"

SubmapLoopCloser::SubmapLoopCloser(Drone& drone_ref, const SlamConfig& config)
    : drone(drone_ref),
      loop_closure_min_score(config.loop_closure_min_score),
      max_match_distance(config.max_match_distance),
      last_traj_length(config.last_traj_length),
      submap_resolution(config.submap_resolution),
      submap_trajectory_length(config.submap_trajectory_length),
      last_submap_not_match(config.last_submap_not_match),
      submap_overlap_poses(config.submap_overlap_poses),
      pool(config.loop_closing_threads) {}

void SubmapLoopCloser::precompute() {}

bool SubmapLoopCloser::match() {
    return false;
}
