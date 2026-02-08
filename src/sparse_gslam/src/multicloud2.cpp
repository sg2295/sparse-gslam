#include "multicloud2.h"

#include <pcl/common/transforms.h>

#include <cmath>
#include <cstring>

namespace {

inline float thresh(float v, float limit) {
    return v >= limit ? std::numeric_limits<float>::infinity() : v;
}

Eigen::Affine3f se2_to_affine3f(const g2o::SE2& pose) {
    return Eigen::Translation3f(static_cast<float>(pose[0]), static_cast<float>(pose[1]), 0.0f) *
           Eigen::AngleAxisf(static_cast<float>(pose[2]), Eigen::Vector3f::UnitZ());
}

}  // namespace

MulticloudConverter::MulticloudConverter(const SlamConfig& config)
    : scan_size(config.scan_size),
      mc_window_size(config.multicloud_size),
      var_r(static_cast<float>(config.std_r * config.std_r)),
      odom_prop(static_cast<float>(config.std_x), static_cast<float>(config.std_y), static_cast<float>(config.std_w)),
      table(static_cast<size_t>(config.scan_size)) {
    scan.angle_min = config.angle_min;
    scan.angle_max = config.angle_max;
    scan.range_min = config.range_min;
    scan.range_max = config.range_max;
    scan.ranges.resize(static_cast<size_t>(config.scan_size));
    scan.angle_increment = (scan.angle_max - scan.angle_min) / (config.scan_size - 1);

    temp_cloud.resize(static_cast<size_t>(config.scan_size));
    temp_bl_cloud.resize(static_cast<size_t>(config.multicloud_size));
    multicloud.reserve(static_cast<size_t>(config.multicloud_size + config.scan_size * 2));
    pcv.reserve(static_cast<size_t>(config.multicloud_size));
    Jl(0, 0) = Jl(1, 1) = 1.0f;
}

bool MulticloudConverter::update(double stamp, const DeltaVector& deltas, const g2o::SE2& current_scan_pose) {
    scan.stamp = stamp;

    Eigen::Affine3f tf = se2_to_affine3f(current_scan_pose);

    for (int i = 0; i < scan_size; i++) {
        temp_cloud[i].x = table[i].cos_v * thresh(scan.ranges[i], static_cast<float>(scan.range_max));
        temp_cloud[i].y = table[i].sin_v * thresh(scan.ranges[i], static_cast<float>(scan.range_max));
        temp_cloud[i].z = 0.0f;
    }
    pcl::transformPointCloud(temp_cloud, temp_cloud, tf);
    multicloud.insert(multicloud.end(), temp_cloud.begin(), temp_cloud.end());

    if (multicloud.size() >= static_cast<size_t>(mc_window_size)) {
        std::memmove(multicloud.points.data(), multicloud.points.data() + multicloud.size() - mc_window_size,
                     static_cast<size_t>(mc_window_size) * sizeof(pcl::PointXYZ));
        multicloud.points.resize(static_cast<size_t>(mc_window_size));
        pcl::transformPointCloud(multicloud, temp_bl_cloud, tf.inverse());

        pcv.clear();
        int delta_offset = mc_window_size / scan_size - 1;
        for (int i = 0; i < mc_window_size / scan_size; i++) {
            odom_prop.reset();
            for (int j = i; j < delta_offset; j++) {
                int k = static_cast<int>(deltas.size()) + j - delta_offset;
                odom_prop.step(deltas[k]);
            }
            float ct = cos(static_cast<float>(odom_prop.pose[2])), st = sin(static_cast<float>(odom_prop.pose[2]));
            Eigen::Matrix3f Juk;
            Juk << -ct, st, odom_prop.pose[1] * ct + odom_prop.pose[0] * st, -st, -ct,
                odom_prop.pose[1] * st - odom_prop.pose[0] * ct, 0.0f, 0.0f, -1.0f;
            odom_prop.cov = Juk * odom_prop.cov * Juk.transpose();
            odom_prop.pose = odom_prop.pose.inverse();
            updateJacobian(Jl, static_cast<float>(odom_prop.pose[0]), static_cast<float>(odom_prop.pose[1]),
                           static_cast<float>(odom_prop.pose[2]));
            for (int j = 0; j < scan_size; j++) {
                int base = scan_size * i;
                if (std::isfinite(temp_bl_cloud[base + j].x) && std::isfinite(temp_bl_cloud[base + j].y)) {
                    pcv.emplace_back();
                    auto& pt = pcv.back();
                    pt.point[0] = temp_bl_cloud[base + j].x;
                    pt.point[1] = temp_bl_cloud[base + j].y;
                    pt.rhotheta[0] = pt.point.norm();
                    pt.rhotheta[1] = std::atan2(pt.point[1], pt.point[0]);
                    float c = table[j].cos_v * table[j].sin_v;
                    Eigen::Matrix2f covp;
                    covp << table[j].cos_v * table[j].cos_v, c, c, table[j].sin_v * table[j].sin_v;
                    covp *= var_r;
                    pt.cov.noalias() = Jl.block<2, 3>(0, 0) * odom_prop.cov * Jl.block<2, 3>(0, 0).transpose() +
                                       Jl.block<2, 2>(0, 3) * covp * Jl.block<2, 2>(0, 3).transpose();
                }
            }
        }
        temp_bl_cloud.width = mc_window_size;
        temp_bl_cloud.height = 1;
        return true;
    }
    return false;
}
