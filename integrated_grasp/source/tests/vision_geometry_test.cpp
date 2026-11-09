#include "../src/vision_geometry.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

// 验证本工位的深度方向：相机看到更高圆柱时 Z 读数变小，而机械臂的
// 基座 Z 必须增大。X/Y 的已校准映射同时固定在这个测试中。
int main() {
    const auto taller = camera_delta_to_robot_delta({12.0, -8.0, -40.0});
    assert(taller.x == 8.0 && taller.y == -12.0 && taller.z == 40.0);
    const auto shorter = camera_delta_to_robot_delta({0.0, 0.0, 20.0});
    assert(shorter.z == -20.0);

    // 49 个圆柱顶面点中混入一个台面深度与一个无效点，中位数仍应
    // 接近顶面，而不能被台面像素拉回原来的抓取高度。
    std::vector<Point3> top;
    for (int i = 0; i < 49; ++i)
        top.push_back({-60.0 + i * 0.01, -8.0, 917.8 + (i % 5) * 0.1});
    top.push_back({-60.0, -8.0, 958.0});
    top.push_back({0.0, 0.0, std::numeric_limits<double>::quiet_NaN()});
    const auto center = median_surface_point(top);
    assert(center && std::abs(center->z - 918.0) < 0.3);
    assert(!median_surface_point({{0, 0, 950}}));
    std::cout << "vision geometry test passed\n";
}
