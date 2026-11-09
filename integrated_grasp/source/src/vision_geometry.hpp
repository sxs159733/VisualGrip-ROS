#pragma once

#include "core.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

// 相机固定在工作台上方并朝下看，点云的 Z 是相机到物体表面的深度。
// 物体越高，深度 Z 越小；机械臂基座 +Z 则是离工作台越高。
// X/Y 的交换及反向来自本工位已有的相对位置标定，不能用于其他安装姿态。
inline Point3 camera_delta_to_robot_delta(const Point3& camera_delta) {
    return {-camera_delta.y, -camera_delta.x, -camera_delta.z};
}

// 圆心附近偶尔会有深度孔洞或台面反射。输入只允许属于同一个已分割圆形区域的
// 点，分别取 XYZ 中位数，避免单个异常像素让最终抓取高度发生大幅跳变。
// 少于 9 个有效点时不猜测高度，由调用方拒绝该目标。
inline std::optional<Point3> median_surface_point(std::vector<Point3> points) {
    points.erase(std::remove_if(points.begin(), points.end(), [](const Point3& p) {
        return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
    }), points.end());
    if (points.size() < 9) return {};

    const size_t middle = points.size() / 2;
    auto median_axis = [&](double Point3::*axis) {
        std::nth_element(points.begin(), points.begin() + middle, points.end(),
                         [axis](const Point3& a, const Point3& b) {
                             return a.*axis < b.*axis;
                         });
        return points[middle].*axis;
    };
    return Point3{median_axis(&Point3::x), median_axis(&Point3::y),
                  median_axis(&Point3::z)};
}
