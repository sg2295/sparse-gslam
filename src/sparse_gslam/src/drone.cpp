#include "drone.h"

#include <boost/math/distributions/chi_squared.hpp>
#include <cmath>
#include <unordered_set>

#include "g2o_bindings/edge_se2_rhotheta.h"
#include "ls_extractor/impl/smc.h"
#include "ls_extractor/utils.h"

using chi2_distribution = boost::math::chi_squared_distribution<double>;

static double norm_angle(double angle) {
    if (angle > M_PI) {
        return angle - 2 * M_PI;
    } else if (angle < -M_PI) {
        return angle + 2 * M_PI;
    }
    return angle;
}

Drone::Drone(const SlamConfig& config)
    : odom_map_tf(0.0, 0.0, 0.0),
      odom_prop(config.std_x, config.std_y, config.std_w),
      loop_closer(*this, config),
      min_translation_for_pose(config.min_translation_for_pose),
      min_rotation_for_pose(config.min_rotation_for_pose),
      landmark_assoc_thresh(config.landmark_assoc_thresh),
      landmark_max_gap(config.landmark_max_gap),
      landmark_max_dist(config.landmark_max_dist) {}

void Drone::msgCallback(const ls_extractor::SegmentVector& bl_lines, const g2o::SE2& odom_pose, double stamp,
                        const Scan& pc) {
    g2o::SE2 new_pose = odom_map_tf * odom_pose;

    if (!lm_graph.poses.size()) {
        table.resize(pc.ranges.size());
        for (size_t i = 0; i < pc.ranges.size(); i++) {
            float angle = static_cast<float>(pc.angle_min + pc.angle_increment * static_cast<double>(i));
            table[i] = {cosf(angle), sinf(angle)};
        }

        boost::unique_lock<boost::shared_mutex> lm_lock(lm_graph.mu);
        lm_graph.poses.emplace_back(pc, table, new_pose);
        auto* initialPose = &lm_graph.poses.back().pose;
        initialPose->setId(vertex_id++);
        initialPose->setEstimate(new_pose);
        initialPose->setFixed(true);
        lm_graph.opt.addVertex(initialPose);
        lm_graph.new_vset.insert(initialPose);

        boost::unique_lock<boost::shared_mutex> pose_lock(pose_graph.mu);
        pose_graph.poses.emplace_back();
        auto* ip = &pose_graph.poses.back().pose;
        ip->setId(initialPose->id());
        ip->setEstimate(initialPose->estimate());
        ip->setFixed(true);
        pose_graph.opt.addVertex(ip);
        Eigen::Vector2f trans = new_pose.translation().cast<float>();
        Eigen::Rotation2Df rot = new_pose.rotation().cast<float>();
        for (const auto& line : bl_lines) {
            auto* landmark = mergeLine(rot * line.start_ + trans, rot * line.end_ + trans);
            addLandmarkObservations(landmark, line, initialPose);
        }
        prev_pose.dt = stamp;
        prev_pose.dpose = new_pose;
        return;
    }

    auto delta_pose = prev_pose.dpose.inverse() * new_pose;
    odom_prop.step({stamp - prev_pose.dt, delta_pose});
    prev_pose.dt = stamp;
    prev_pose.dpose = new_pose;

    auto* prev_vertex = &lm_graph.poses.back().pose;
    g2o::SE2 cor_pose = prev_vertex->estimate() * odom_prop.pose;

    double disp = odom_prop.pose.translation().norm();
    bool add_pose = (disp > min_translation_for_pose || std::abs(odom_prop.pose[2]) >= min_rotation_for_pose)
                    || (min_translation_for_pose == 0 && min_rotation_for_pose == 0);
    if (add_pose) {
        traveled_dist += disp;

        boost::unique_lock<boost::shared_mutex> lm_lock(lm_graph.mu);
        lm_graph.poses.emplace_back(pc, table, new_pose);
        auto* new_vertex = &lm_graph.poses.back().pose;
        auto* odom_edge = &lm_graph.poses.back().edge;

        new_vertex->setEstimate(cor_pose);
        new_vertex->setId(vertex_id++);
        lm_graph.opt.addVertex(new_vertex);
        lm_graph.new_vset.insert(new_vertex);

        odom_edge->vertices()[0] = prev_vertex;
        odom_edge->vertices()[1] = new_vertex;
        odom_edge->setMeasurement(odom_prop.pose);
        odom_edge->information().noalias() = odom_prop.cov.inverse();
        lm_graph.opt.addEdge(odom_edge);
        lm_graph.new_eset.insert(odom_edge);

        Eigen::Vector2f trans = cor_pose.translation().cast<float>();
        Eigen::Rotation2Df rot = cor_pose.rotation().cast<float>();
        for (const auto& line : bl_lines) {
            auto* landmark = mergeLine(rot * line.start_ + trans, rot * line.end_ + trans);
            addLandmarkObservations(landmark, line, new_vertex);
        }
        odom_prop.reset();

        if (need_reinit) {
            lm_graph.opt.initializeOptimization();
            lm_graph.opt.push();
            lm_graph.opt.optimize(15, false);
            need_reinit = false;
        } else {
            lm_graph.opt.updateInitialization(lm_graph.new_vset, lm_graph.new_eset);
            lm_graph.opt.push();
            lm_graph.opt.optimize(15, true);
        }

        lm_graph.new_eset.erase(odom_edge);

        int dof = 0;
        for (auto* edge : lm_graph.opt.activeEdges()) {
            dof += static_cast<g2o::OptimizableGraph::Edge*>(edge)->dimension();
        }
        lm_graph.opt.computeActiveErrors();
        double chi2_after = lm_graph.opt.activeChi2();
        if (chi2_after > boost::math::quantile(chi2_distribution(dof), 0.99)) {
            while (lm_graph.pose_landmarks.size() > lm_graph.last_landmark_edge) {
                auto* edge = &lm_graph.pose_landmarks.back();
                lm_graph.opt.removeEdge(edge);
                auto* lm = edge->vertex(1);
                if (lm->edges().size() == 0) {
                    lm_graph.opt.removeVertex(lm);
                }
                lm_graph.pose_landmarks.pop_back();
            }
            lm_graph.opt.pop();
            need_reinit = true;
        } else {
            chi2_before = chi2_after;
            lm_graph.opt.discardTop();
            for (auto& lm : lm_graph.landmarks) {
                lm->updateEndpoints();
            }
        }
        lm_graph.last_landmark_edge = lm_graph.pose_landmarks.size();
        lm_graph.new_vset.clear();
        lm_graph.new_eset.clear();
    } else if (delta_pose.translation().norm() > 0.01 || std::abs(delta_pose[2]) >= M_PI / 180) {
        lm_graph.poses.back().addPoints(pc, odom_prop.pose, table);
    }
}

void Drone::addLandmarkObservations(g2o::VertexRhoTheta* landmark, const ls_extractor::LineSegment& bl_line,
                                   g2o::VertexSE2* new_vertex) {
    lm_graph.pose_landmarks.emplace_back();
    auto* pose_landmark = &lm_graph.pose_landmarks.back();
    pose_landmark->vertices()[0] = new_vertex;
    pose_landmark->vertices()[1] = landmark;
    pose_landmark->information().noalias() = bl_line.cov.cast<double>().inverse();
    pose_landmark->setMeasurement(bl_line.rhotheta.cast<double>());
    pose_landmark->start = bl_line.start_;
    pose_landmark->end = bl_line.end_;
    lm_graph.new_eset.insert(pose_landmark);
    if (!lm_graph.opt.vertex(landmark->id())) {
        lm_graph.new_vset.insert(landmark);
        lm_graph.opt.addVertex(landmark);
    }
    lm_graph.opt.addEdge(pose_landmark);
}

g2o::VertexRhoTheta* Drone::mergeLine(const Eigen::Vector2f& start, const Eigen::Vector2f& end) {
    g2o::VertexRhoTheta* closest = nullptr;
    double error = std::numeric_limits<float>::infinity();
    for (auto& landmark : lm_graph.landmarks) {
        if (traveled_dist - landmark->dist >= landmark_max_dist) {
            continue;
        }
        Eigen::Vector2f t_p, t_l;
        Eigen::Vector2f lm_rhotheta = landmark->estimate().cast<float>();
        ls_extractor::calc_endpoints<float>(lm_rhotheta, landmark->start, landmark->end, t_l);
        float e = ls_extractor::ll_distance<float>(lm_rhotheta, start, end, t_p);
        if (e < error && !(t_l[0] > t_p[1] + landmark_max_gap || t_l[1] + landmark_max_gap < t_p[0])) {
            closest = landmark.get();
            error = e;
        }
    }
    if (error > landmark_assoc_thresh) {
        if (closest && error < 1.0f) {
            if (traveled_dist - closest->dist > 15.0 && traveled_dist - closest->dist < landmark_max_dist) {
                return closest;
            }
        }
        lm_graph.landmarks.push_back(std::make_unique<g2o::VertexRhoTheta>());
        g2o::VertexRhoTheta* line = lm_graph.landmarks.back().get();
        line->dist = traveled_dist;
        line->setId(landmark_id++);
        line->setEstimate(ls_extractor::topolar<float>(start, end).cast<double>());
        line->start = start;
        line->end = end;
        lm_graph.new_vset.insert(line);
        lm_graph.opt.addVertex(line);
        return line;
    }
    closest->dist = traveled_dist;
    return closest;
}

void Drone::submap_matching() {
    while (true) {
        loop_closer.precompute();
        loop_closer.match();
    }
}
