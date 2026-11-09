#include "camera_device.hpp"
#include <cmath>

#ifdef VISUALGRIP_MECHEYE
#include "area_scan_3d_camera/Camera.h"
#include "area_scan_3d_camera/Frame2DAnd3D.h"
#endif

CameraSnapshot capture_camera(const std::string& ip,bool take_picture) {
    CameraSnapshot result;
#ifdef VISUALGRIP_MECHEYE
    mmind::eye::Camera camera;
    // 把 SDK 的真实连接错误传给界面。超时、IP 无效与固件不支持需要采取不同处理，
    // 不能统一报成“固件或 SDK 不兼容”，否则设备换 IP 后会误导现场排查。
    const auto connection_status=camera.connect(ip);
    if (!connection_status.isOK()) {
        result.error="Mech-Eye " + ip + ": " + connection_status.errorDescription;
        return result;
    }
    result.connected=true;
    mmind::eye::CameraInfo info;
    if (camera.getCameraInfo(info).isOK()) {
        result.model=info.model;
        result.serial=info.serialNumber;
        result.firmware=info.firmwareVersion.toString();
    }
    if (take_picture) {
        // 官方接口同步采集 2D 照片和 3D 点云，坐标默认以毫米表示。
        mmind::eye::Frame2DAnd3D frame;
        const auto capture_status=camera.capture2DAnd3D(frame);
        if (!capture_status.isOK())
            result.error="2D/3D capture failed: " + capture_status.errorDescription;
        else {
            const auto image=frame.frame2D().getColorImage();
            result.image_width=image.width();
            result.image_height=image.height();
            result.image_bgr.reserve(image.width()*image.height()*3);
            for (size_t i=0;i<image.width()*image.height();++i) {
                const auto& pixel=image[i];
                result.image_bgr.push_back(pixel.b);
                result.image_bgr.push_back(pixel.g);
                result.image_bgr.push_back(pixel.r);
            }

            // TexturedPointCloud 是 2D 图像和 3D 点云像素对齐后的结果。
            // 因此图片中的像素圆心可以按相同索引换算到相机坐标系 XYZ。
            const auto cloud=frame.getTexturedPointCloud();
            result.cloud_width=cloud.width();
            result.cloud_height=cloud.height();
            result.cloud.reserve(cloud.width()*cloud.height());
            for (size_t i=0;i<cloud.width()*cloud.height();++i) {
                const auto& p=cloud[i];
                result.cloud.push_back({p.x,p.y,p.z});
            }
        }
    }
    camera.disconnect();
#else
    (void)ip;(void)take_picture;
    result.error="Mech-Eye SDK is not installed; build with MechEyeApi to enable camera capture";
#endif
    return result;
}
