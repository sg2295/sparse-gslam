#pragma once
#include "g2o/core/hyper_graph.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/vertex_se2.h"
#include "g2o_bindings/edge_se2_rhotheta.h"
#include "g2o_bindings/vertex_rhotheta.h"
#include "pose_with_observation.h"
#include <boost/thread.hpp>
#include <deque>
#include <memory>
#include <unordered_set>

#include <fstream>
#include <iostream>

class SafeSparseOptimizer : public g2o::SparseOptimizer {
public:
    void clear() override {
        vertices().clear();
        edges().clear();
    }
    bool removeEdge(g2o::HyperGraph::Edge* e) override {
        auto it = edges().find(e);
        if (it == edges().end()) return false;
        edges().erase(it);
        for (g2o::HyperGraph::Vertex* v : e->vertices()) {
            if (!v) continue;
            auto vit = v->edges().find(e);
            if (vit != v->edges().end()) v->edges().erase(vit);
        }
        return true;
    }
    bool removeVertex(g2o::HyperGraph::Vertex* v, bool detach = false) override {
        if (detach) {
            g2o::HyperGraph::EdgeSet tmp(v->edges());
            for (g2o::HyperGraph::Edge* e : tmp) {
                for (size_t i = 0; i < e->vertices().size(); i++) {
                    if (e->vertex(i) == v) {
                        setEdgeVertex(e, static_cast<int>(i), nullptr);
                        break;
                    }
                }
            }
        }
        auto it = vertices().find(v->id());
        if (it == vertices().end()) return false;
        g2o::HyperGraph::EdgeSet tmp(v->edges());
        for (g2o::HyperGraph::Edge* e : tmp) removeEdge(e);
        vertices().erase(it);
        return true;
    }
};

void setup_lm_opt(g2o::SparseOptimizer& opt);
void setup_pose_opt(g2o::SparseOptimizer& opt);

struct PoseChain {
    g2o::VertexSE2 pose;
    g2o::EdgeSE2 edge;
};
struct LandmarkGraph {
    int last_landmark_edge = 0;
    boost::shared_mutex mu;
    SafeSparseOptimizer opt;
    std::deque<std::unique_ptr<g2o::VertexRhoTheta>> landmarks;
    std::deque<g2o::EdgeSE2RhoTheta, Eigen::aligned_allocator<g2o::EdgeSE2RhoTheta>> pose_landmarks;
    std::deque<PoseWithObservation, Eigen::aligned_allocator<PoseWithObservation>> poses;
    g2o::HyperGraph::VertexSet new_vset;
    g2o::HyperGraph::EdgeSet new_eset;
    LandmarkGraph();
    ~LandmarkGraph();

    void save_landmarks(std::string const& out_name) const {
        std::ofstream out{out_name};
        for (auto const& lm : landmarks)
            lm->save(out);
        out << std::endl;
        out.close();
    }

    void load_landmarks(std::string const& in_name) {
        landmarks.clear();
        std::ifstream in{in_name};
        char junk;
        while (!in.eof()) {
            auto vrt = std::make_unique<g2o::VertexRhoTheta>();
            vrt->load(in);
            landmarks.push_back(std::move(vrt));
            in >> junk;
        }
        in.close();
    }
};
struct PoseGraph {
    boost::shared_mutex mu;
    SafeSparseOptimizer opt;
    std::deque<PoseChain> poses;
    std::deque<g2o::EdgeSE2, Eigen::aligned_allocator<g2o::EdgeSE2>> all_closures;
    std::unordered_set<g2o::EdgeSE2*> closures, false_closures;
    std::vector<g2o::EdgeSE2*> false_candidates;
    PoseGraph();
    ~PoseGraph();

    void save_poses(std::string const& out_name) const {
        std::ofstream out(out_name);
        if (!out.is_open()) return;
        for (auto const& pc : poses) {
            auto e = pc.pose.estimate();
            out << e[0] << ' ' << e[1] << ' ' << e[2] << '\n';
        }
        out.flush();
        out.close();
    }
};
