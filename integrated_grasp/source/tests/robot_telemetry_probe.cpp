#include "../src/robot_device.hpp"
#include <iostream>
#include <thread>
#include <chrono>

// 只读集成检查：复用主程序同一个设备层，核对两台设备身份、TCP 和监控力矩。
// 不调用授权、伺服、模式设置、运动和 IO 接口；不把离线状态伪装成零坐标。
int main() {
    const char* ips[2]{"192.168.137.101","192.168.137.102"};
    const char* serials[2]{"YME7J7-M1013","YME7J6-M1013"};
    RobotPose samples[2];
    // 第一轮连接后留出监控回调建立的时间；重复读取用于验证持续采样而非单次版本查询。
    for(int round=0;round<5;++round) {
        for(int i=0;i<2;++i) samples[i]=query_robot_pose(ips[i],serials[i]);
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    int failures=0;
    for(int i=0;i<2;++i) {
        const auto& p=samples[i];
        std::cout<<"robot="<<i+1<<" ip="<<ips[i]<<" connected="<<p.connected
            <<" serial="<<p.serial<<" state="<<p.state<<" pose="<<p.pose_available
            <<" torque="<<p.torque_available<<" joints="<<p.joint_angles_available<<'\n';
        if(p.pose_available) std::cout<<"tcp="<<p.x<<","<<p.y<<","<<p.z<<","<<p.rx<<","<<p.ry<<","<<p.rz<<'\n';
        if(p.torque_available) {
            std::cout<<"torque_Nm=";
            for(double value:p.joint_torque) std::cout<<value<<",";
            std::cout<<'\n';
        }
        if(!p.error.empty()) std::cout<<"error="<<p.error<<'\n';
        if(!p.connected || !p.pose_available || !p.joint_angles_available || !p.torque_available) ++failures;
    }
    return failures;
}
