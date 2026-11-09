#pragma once
#include <string>
#include <vector>
#include "core.hpp"

struct CameraSnapshot {
    bool connected{};
    std::string model, serial, firmware, error;
    size_t image_width{}, image_height{};
    size_t cloud_width{}, cloud_height{};
    std::vector<unsigned char> image_bgr;
    std::vector<Point3> cloud;
};

// 安装匹配的 Mech-Eye SDK 后，CMake 会启用实机相机读数。
// 无 SDK 时返回明确错误，绝不伪造相机图像或固件版本。
CameraSnapshot capture_camera(const std::string& ip, bool take_picture);
