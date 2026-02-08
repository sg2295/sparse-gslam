#include "submap.h"

#include "g2o/types/slam2d/vertex_se2.h"

Submap::Submap(float res) {
    (void)res;
}

void Submap::fix_submap(g2o::VertexSE2* pose_ptr, void* options, float padding) {
    pose = pose_ptr;
    (void)options;
    (void)padding;
}
