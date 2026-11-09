#pragma once
#include <array>
#include <optional>
#include <string>
#include <vector>

// 所有长度均为毫米。相机点属于相机坐标系；机械臂点属于基坐标系，严禁混用。
struct Point3 { double x{}, y{}, z{}; };
struct Detection { Point3 center; double diameter{}; unsigned points{}; };
struct Pose { Point3 position; std::array<double, 3> rpy{}; };

struct Settings {
    std::string robot1_ip = "192.168.137.101";
    std::string robot2_ip = "192.168.137.102";
    std::string camera_ip = "192.168.137.55"; // 来自用户截图；运行时可在界面修改。
    double target_diameter = 30;
    double diameter_tolerance = 2;
    double approach_height = 30;
    double max_xy_shift = 50;
    double max_z_shift = 10;
    double speed = 10;
    double acceleration = 10;
    bool dry_run = true;
};

// 相对位置模式使用两个不重合的基准点求平面旋转和平移。
// 单点只能求平移，无法推断相机 X/Y 轴与机械臂 X/Y 轴的夹角。
struct PlanarCalibration {
    Point3 camera_a, camera_b;
    Point3 robot_a, robot_b;
    bool valid() const;
    Point3 transform(Point3 camera_point) const;
};

// 离线点云检测：CSV 每行 x,y,z，单位 mm。用于无相机时验证处理与规划。
// 在目标大致为平放圆柱且点云已裁切到工作台区域时使用。
std::vector<Detection> detect_cylinders(const std::vector<Point3>& cloud,
                                        double expected_diameter,
                                        double tolerance);
std::vector<Detection> detect_circular_objects(const std::vector<Point3>& cloud);
std::vector<Point3> load_xyz_csv(const std::string& path);

// 垂直台面模式：保持示教的末端姿态，只有 XYZ 随目标变化。
// 运行前必须确认示教姿态的工具 Z 轴确实垂直于台面。
std::optional<std::array<Pose, 3>> plan_vertical_pick(
    const Detection& object, const PlanarCalibration& calibration,
    const Pose& taught_pick, const Settings& settings);
