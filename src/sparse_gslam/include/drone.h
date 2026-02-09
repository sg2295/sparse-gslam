#pragma once

#include "config_loader.h"
#include "graphs.h"
#include "loop_closer/submap_loop_closer.h"
#include "odom_error_propagator.h"

#include "slam_types.h"

namespace ls_extractor {
class LineSegment;
using SegmentVector = std::vector<LineSegment>;
}

constexpr int LANDMARK_BASE_ID = 10000000;

class Drone {
   public:
    g2o::SE2 odom_map_tf;

    OdomErrorPropagator<double> odom_prop;
    std::vector<Eigen::Vector2f> table;
    Delta prev_pose;

    LandmarkGraph lm_graph;
    PoseGraph pose_graph;
    SubmapLoopCloser loop_closer;

    bool need_reinit = true;
    int vertex_id = 0;
    int landmark_id = LANDMARK_BASE_ID;
    const double min_translation_for_pose;
    const double min_rotation_for_pose;
    const double landmark_assoc_thresh;
    const double landmark_max_gap;
    const double landmark_max_dist;
    double chi2_before = 0.0;
    double traveled_dist = 0.0;

    explicit Drone(const SlamConfig& config);

    void msgCallback(const ls_extractor::SegmentVector& segments_in, const g2o::SE2& odom_pose, double stamp,
                    const Scan& scan);

    void addLandmarkObservations(g2o::VertexRhoTheta* landmark, const ls_extractor::LineSegment& bl_line,
                                g2o::VertexSE2* new_vertex);

    g2o::VertexRhoTheta* mergeLine(const Eigen::Vector2f& start, const Eigen::Vector2f& end);
    void submap_matching();
};
