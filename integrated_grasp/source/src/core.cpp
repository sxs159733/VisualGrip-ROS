#include "core.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

bool PlanarCalibration::valid() const {
    const double cx = camera_b.x - camera_a.x, cy = camera_b.y - camera_a.y;
    const double rx = robot_b.x - robot_a.x, ry = robot_b.y - robot_a.y;
    return std::hypot(cx, cy) > 10 && std::hypot(rx, ry) > 10;
}

Point3 PlanarCalibration::transform(Point3 p) const {
    if (!valid()) throw std::runtime_error("Two distinct calibration points are required");
    const double cx = camera_b.x-camera_a.x, cy = camera_b.y-camera_a.y;
    const double rx = robot_b.x-robot_a.x, ry = robot_b.y-robot_a.y;
    const double scale = std::hypot(rx,ry)/std::hypot(cx,cy);
    if (scale < 0.8 || scale > 1.2) throw std::runtime_error("Calibration scale is implausible");
    const double angle = std::atan2(ry,rx)-std::atan2(cy,cx);
    const double dx=p.x-camera_a.x, dy=p.y-camera_a.y;
    return {robot_a.x+scale*(std::cos(angle)*dx-std::sin(angle)*dy),
            robot_a.y+scale*(std::sin(angle)*dx+std::cos(angle)*dy),
            robot_a.z+(p.z-camera_a.z)};
}

std::vector<Point3> load_xyz_csv(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open point cloud CSV");
    std::vector<Point3> points;
    std::string line;
    while (std::getline(file,line)) {
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream row(line);
        Point3 p;
        if (row>>p.x>>p.y>>p.z && std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z))
            points.push_back(p);
    }
    return points;
}

std::vector<Detection> detect_cylinders(const std::vector<Point3>& cloud,
                                        double diameter,double tolerance) {
    if (diameter<=0 || tolerance<0 || cloud.size()<20) return {};
    // 当前验证算法为平方级复杂度；拒绝直接处理完整工业点云，防止界面长时间无响应。
    if (cloud.size()>10000) throw std::runtime_error("Crop or downsample cloud to 10000 points first");
    // 简单离线候选检测：按 XY 网格连通聚类，计算每组包围盒直径。
    // 生产环境须改为 SDK 点云分割、台面剔除、圆拟合与质量评分。
    const double link=std::max(2.0,diameter/8);
    std::vector<char> used(cloud.size());
    std::vector<Detection> result;
    for (size_t i=0;i<cloud.size();++i) {
        if (used[i]) continue;
        std::vector<size_t> group{i}; used[i]=1;
        for (size_t head=0;head<group.size();++head) {
            for (size_t j=0;j<cloud.size();++j) {
                if (used[j]) continue;
                const auto& a=cloud[group[head]]; const auto& b=cloud[j];
                if (std::hypot(a.x-b.x,a.y-b.y)<=link && std::abs(a.z-b.z)<=tolerance+3) {
                    used[j]=1; group.push_back(j);
                }
            }
        }
        if (group.size()<20) continue;
        double minx=cloud[group[0]].x,maxx=minx,miny=cloud[group[0]].y,maxy=miny,z=0;
        for (auto id:group) {const auto& p=cloud[id]; minx=std::min(minx,p.x);maxx=std::max(maxx,p.x);
            miny=std::min(miny,p.y);maxy=std::max(maxy,p.y);z+=p.z;}
        const double sx=maxx-minx,sy=maxy-miny,d=(sx+sy)/2;
        if (std::abs(d-diameter)<=tolerance && std::abs(sx-sy)<=2*tolerance)
            result.push_back({{(minx+maxx)/2,(miny+maxy)/2,z/group.size()},d,
                              static_cast<unsigned>(group.size())});
    }
    return result;
}

std::vector<Detection> detect_circular_objects(const std::vector<Point3>& cloud) {
    if (cloud.size()<20) return {};
    if (cloud.size()>10000) throw std::runtime_error("Crop or downsample cloud to 10000 points first");

    // 不再使用目标直径筛选。这里只寻找点云中“近似圆形”的连通区域：
    // XY 方向距离足够近视为同一候选，Z 高度突变则拆开，以减少台面和遮挡物干扰。
    constexpr double link=6.0;
    constexpr double max_z_gap=8.0;
    std::vector<char> used(cloud.size());
    std::vector<Detection> result;
    for (size_t i=0;i<cloud.size();++i) {
        if (used[i]) continue;
        std::vector<size_t> group{i};
        used[i]=1;
        for (size_t head=0;head<group.size();++head) {
            for (size_t j=0;j<cloud.size();++j) {
                if (used[j]) continue;
                const auto& a=cloud[group[head]];
                const auto& b=cloud[j];
                if (std::hypot(a.x-b.x,a.y-b.y)<=link && std::abs(a.z-b.z)<=max_z_gap) {
                    used[j]=1;
                    group.push_back(j);
                }
            }
        }
        if (group.size()<25) continue;

        double minx=cloud[group[0]].x,maxx=minx,miny=cloud[group[0]].y,maxy=miny,z=0;
        for (auto id:group) {
            const auto& p=cloud[id];
            minx=std::min(minx,p.x);
            maxx=std::max(maxx,p.x);
            miny=std::min(miny,p.y);
            maxy=std::max(maxy,p.y);
            z+=p.z;
        }
        const double sx=maxx-minx;
        const double sy=maxy-miny;
        const double diameter=(sx+sy)/2;
        if (diameter<5) continue;
        const double roundness=std::abs(sx-sy)/std::max(sx,sy);
        if (roundness<=0.35)
            result.push_back({{(minx+maxx)/2,(miny+maxy)/2,z/group.size()},diameter,
                              static_cast<unsigned>(group.size())});
    }

    std::sort(result.begin(),result.end(),[](const Detection& a,const Detection& b) {
        if (std::abs(a.center.y-b.center.y)>20) return a.center.y>b.center.y;
        return a.center.x<b.center.x;
    });
    return result;
}

std::optional<std::array<Pose,3>> plan_vertical_pick(
    const Detection& object,const PlanarCalibration& cal,const Pose& taught,const Settings& s) {
    if (!cal.valid() || s.approach_height<=0 || s.approach_height>100 ||
        s.speed<=0 || s.speed>20 || s.acceleration<=0 || s.acceleration>20) return {};
    Point3 target=cal.transform(object.center);
    if (std::hypot(target.x-taught.position.x,target.y-taught.position.y)>s.max_xy_shift ||
        std::abs(target.z-taught.position.z)>s.max_z_shift) return {};
    // 三段轨迹：目标上方、抓取高度、原路退回。保持末端姿态不变。
    Pose pick{target,taught.rpy};
    Pose above=pick; above.position.z+=s.approach_height;
    return std::array<Pose,3>{above,pick,above};
}
