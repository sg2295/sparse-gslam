#pragma once

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include "config_loader.h"
#include "ls_extractor/defs.h"
#include "odom_error_propagator.h"
#include "slam_types.h"

class MulticloudConverter {
   public:
    const int scan_size;
    const int mc_window_size;
    const float var_r;

    pcl::PointCloud<pcl::PointXYZ> multicloud, temp_cloud, temp_bl_cloud;
    OdomErrorPropagator<float> odom_prop;
    Eigen::Matrix<float, 2, 5> Jl = Eigen::Matrix<float, 2, 5>::Zero();
    ls_extractor::PointVector pcv;

    Scan scan;
    struct CosSin {
        float cos_v, sin_v;
    };
    std::vector<CosSin> table;

    explicit MulticloudConverter(const SlamConfig& config);

    bool update(double stamp, const DeltaVector& deltas, const g2o::SE2& current_scan_pose);
};
