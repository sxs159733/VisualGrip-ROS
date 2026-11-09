#include "area_scan_3d_camera/Camera.h"
#include <cmath>
#include <iostream>

// 只读相机探测：读取型号、序列号和固件版本，不拍照、不修改参数或固件。
int main(int argc,char** argv) {
    if (argc<2 || argc>3) {std::cerr<<"Usage: probe_camera camera_ip [--capture]\n";return 2;}
    mmind::eye::Camera camera;
    auto status=camera.connect(argv[1]);
    if (!status.isOK()) {std::cerr<<"Camera connection failed: "<<status.errorDescription<<'\n';return 1;}
    mmind::eye::CameraInfo info;
    status=camera.getCameraInfo(info);
    if (!status.isOK()) {std::cerr<<"Camera info query failed\n";camera.disconnect();return 1;}
    std::cout<<"IP: "<<info.ipAddress<<"\nModel: "<<info.model
             <<"\nSerial: "<<info.serialNumber
             <<"\nFirmware: "<<info.firmwareVersion.toString()<<'\n';
    if (argc==3 && std::string(argv[2])=="--capture") {
        // 采集一次同步 2D/3D 帧，只报告维度和有效点数，不向控制器发送任何命令。
        mmind::eye::Frame2DAnd3D frame;
        status=camera.capture2DAnd3D(frame,15000);
        if (!status.isOK()) {
            std::cerr<<"Capture failed: "<<status.errorDescription<<'\n';
            camera.disconnect();return 1;
        }
        const auto cloud=frame.frame3D().getUntexturedPointCloud();
        size_t valid=0;
        for (size_t i=0;i<cloud.width()*cloud.height();++i)
            if (std::isfinite(cloud[i].x)&&std::isfinite(cloud[i].y)&&std::isfinite(cloud[i].z)) ++valid;
        std::cout<<"Cloud dimensions: "<<cloud.width()<<'x'<<cloud.height()
                 <<"\nValid XYZ points: "<<valid<<'\n';
    }
    camera.disconnect();
}
