#pragma once

#include <boost/optional.hpp>

namespace g2o {
class VertexSE2;
class SE2;
}

struct Submap {
    g2o::VertexSE2* pose = nullptr;
    Submap(const Submap& a) = delete;
    Submap(Submap&& a) = default;
    explicit Submap(float res);
    void fix_submap(g2o::VertexSE2* pose_ptr, void* options, float padding);
};
