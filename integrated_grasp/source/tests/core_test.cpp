#include "../src/core.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

// 验证两点标定将相机平面 X 方向正确映射到机械臂平面 Y 方向，
// 并确认规划始终保留示教姿态与接近、抬起的安全高度。
int main() {
    PlanarCalibration cal{{0,0,1000},{100,0,1000},{200,300,50},{200,400,50}};
    assert(cal.valid());
    const auto transformed=cal.transform({25,50,1000});
    assert(std::abs(transformed.x-150)<1e-6);
    assert(std::abs(transformed.y-325)<1e-6);
    std::vector<Point3> ring;
    for (int i=0;i<64;++i) {
        const double angle=6.283185307179586*i/64;
        ring.push_back({25+15*std::cos(angle),50+15*std::sin(angle),1000});
    }
    const auto objects=detect_cylinders(ring,30,2);
    assert(objects.size()==1);
    assert(std::abs(objects[0].center.x-25)<1e-6);
    Settings settings; settings.max_xy_shift=100;
    const Pose taught{{150,325,50},{180,0,45}};
    const auto plan=plan_vertical_pick(objects[0],cal,taught,settings);
    assert(plan.has_value());
    assert((*plan)[0].position.z==80);
    assert((*plan)[1].rpy==taught.rpy);
    std::cout<<"core test passed\n";
}
