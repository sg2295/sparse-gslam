#include "multicloud2.h"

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

inline void transform_points(const std::vector<Eigen::Vector3f>& in, std::vector<Eigen::Vector3f>& out,
                              const Eigen::Affine3f& tf) {
    out.resize(in.size());
    for (size_t i = 0; i < in.size(); i++) {
        out[i] = tf * in[i];
    }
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
        float r = thresh(scan.ranges[i], static_cast<float>(scan.range_max));
        temp_cloud[i] = Eigen::Vector3f(table[i].cos_v * r, table[i].sin_v * r, 0.0f);
    }
    std::vector<Eigen::Vector3f> transformed(static_cast<size_t>(scan_size));
    transform_points(temp_cloud, transformed, tf);
    multicloud.insert(multicloud.end(), transformed.begin(), transformed.end());

    if (multicloud.size() >= static_cast<size_t>(mc_window_size)) {
        std::memmove(multicloud.data(), multicloud.data() + multicloud.size() - mc_window_size,
                     static_cast<size_t>(mc_window_size) * sizeof(Eigen::Vector3f));
        multicloud.resize(static_cast<size_t>(mc_window_size));
        transform_points(multicloud, temp_bl_cloud, tf.inverse());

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
                const Eigen::Vector3f& pt = temp_bl_cloud[base + j];
                if (std::isfinite(pt[0]) && std::isfinite(pt[1])) {
                    pcv.emplace_back();
                    auto& p = pcv.back();
                    p.point[0] = pt[0];
                    p.point[1] = pt[1];
                    p.rhotheta[0] = p.point.norm();
                    p.rhotheta[1] = std::atan2(p.point[1], p.point[0]);
                    float c = table[j].cos_v * table[j].sin_v;
                    Eigen::Matrix2f covp;
                    covp << table[j].cos_v * table[j].cos_v, c, c, table[j].sin_v * table[j].sin_v;
                    covp *= var_r;
                    p.cov.noalias() = Jl.block<2, 3>(0, 0) * odom_prop.cov * Jl.block<2, 3>(0, 0).transpose() +
                                      Jl.block<2, 2>(0, 3) * covp * Jl.block<2, 2>(0, 3).transpose();
                }
            }
        }
        return true;
    }
    if (multicloud.size() >= static_cast<size_t>(scan_size)) {
        size_t start = multicloud.size() - static_cast<size_t>(scan_size);
        Eigen::Affine3f tf_inv = tf.inverse();
        for (int i = 0; i < scan_size; i++)
            temp_bl_cloud[i] = tf_inv * multicloud[start + i];
        pcv.clear();
        odom_prop.reset();
        updateJacobian(Jl, 0.0f, 0.0f, 0.0f);
        for (int j = 0; j < scan_size; j++) {
            const Eigen::Vector3f& pt = temp_bl_cloud[j];
            if (std::isfinite(pt[0]) && std::isfinite(pt[1])) {
                pcv.emplace_back();
                auto& p = pcv.back();
                p.point[0] = pt[0];
                p.point[1] = pt[1];
                p.rhotheta[0] = p.point.norm();
                p.rhotheta[1] = std::atan2(p.point[1], p.point[0]);
                float c = table[j].cos_v * table[j].sin_v;
                Eigen::Matrix2f covp;
                covp << table[j].cos_v * table[j].cos_v, c, c, table[j].sin_v * table[j].sin_v;
                covp *= var_r;
                p.cov.noalias() = Jl.block<2, 3>(0, 0) * odom_prop.cov * Jl.block<2, 3>(0, 0).transpose() +
                                  Jl.block<2, 2>(0, 3) * covp * Jl.block<2, 2>(0, 3).transpose();
            }
        }
        return true;
    }
    return false;
}
