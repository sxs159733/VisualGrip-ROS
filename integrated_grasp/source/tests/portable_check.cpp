// 分享包的只读检查工具。与主程序链接同一设备层和相机层，用于检查新电脑
// 能否加载运行库，以及可选地读取设备信息。这里没有运动、伺服、IO 或固件写入调用。
#include "../src/robot_device.hpp"
#include "../src/camera_device.hpp"
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
#include <chrono>
#include <thread>
#include <iostream>
#include <string>
#include <stdexcept>

// 模块路径转为 UTF-8，方便在中文路径下保留可核对的加载来源。
std::string utf8(const wchar_t* text) {
    const int length=WideCharToMultiByte(CP_UTF8,0,text,-1,nullptr,0,nullptr,nullptr);
    if(length<=1) return {};
    std::string output(length,'\0');
    WideCharToMultiByte(CP_UTF8,0,text,-1,output.data(),length,nullptr,nullptr);
    output.resize(length-1);
    return output;
}

void print_modules() {
    // 枚举本工具自己的模块，不读取或操纵其他程序。测试据此核对第三方 DLL
    // 均从分享包加载，避免开发电脑的 PATH 或已安装 SDK 掩盖文件缺失。
    HMODULE modules[512]{};
    DWORD bytes=0;
    if(!K32EnumProcessModules(GetCurrentProcess(),modules,sizeof(modules),&bytes))
        throw std::runtime_error("Cannot enumerate loaded modules");
    if(bytes>sizeof(modules)) throw std::runtime_error("Too many loaded modules");
    for(DWORD i=0;i<bytes/sizeof(HMODULE);++i) {
        wchar_t path[32768]{};
        if(!GetModuleFileNameW(modules[i],path,32768))
            throw std::runtime_error("Cannot read module path");
        std::cout<<"MODULE="<<utf8(path)<<'\n';
    }
}

int main(int argc,char** argv) {
    SetConsoleOutputCP(CP_UTF8);
    bool devices=false,capture=false,modules=false;
    std::string robot_ips[2]{"192.168.137.101","192.168.137.102"};
    std::string camera_ip="192.168.137.52";
    try {
        // 默认仅检查加载。设备检测必须明确指定 --devices；--capture 进一步请求
        // 一次相机采集，只报告尺寸和点数，不保存照片或点云，不发机械臂命令。
        for(int i=1;i<argc;++i) {
            const std::string option=argv[i];
            if(option=="--local") continue;
            if(option=="--devices") devices=true;
            else if(option=="--capture") { devices=true; capture=true; }
            else if(option=="--modules") modules=true;
            else if((option=="--robot1"||option=="--robot2"||option=="--camera") && i+1<argc) {
                const std::string ip=argv[++i];
                if(option=="--camera") camera_ip=ip;
                else robot_ips[option=="--robot1"?0:1]=ip;
            } else throw std::runtime_error("Unknown option or missing IP: "+option);
        }
        std::cout<<"VisualGrip x64 portable dependency load: OK\n";
        int failures=0;
        if(devices) {
            const char* serials[2]{"YME7J7-M1013","YME7J6-M1013"};
            RobotPose poses[2];
            // 等待监控回调刷新，再检查两台机械臂的独立持续连接。
            for(int round=0;round<3;++round) {
                for(int i=0;i<2;++i) poses[i]=query_robot_pose(robot_ips[i],serials[i]);
                std::this_thread::sleep_for(std::chrono::milliseconds(250));
            }
            for(int i=0;i<2;++i) {
                const auto& p=poses[i];
                std::cout<<"Robot "<<i+1<<" IP="<<robot_ips[i]<<" connected="<<p.connected
                    <<" serial="<<p.serial<<" state="<<p.state_name<<" pose="<<p.pose_available
                    <<" torque="<<p.torque_available<<'\n';
                if(!p.error.empty()) std::cout<<"Robot error: "<<p.error<<'\n';
                if(!p.connected || !p.pose_available) ++failures;
            }
            const auto camera=capture_camera(camera_ip,capture);
            std::cout<<"Camera IP="<<camera_ip<<" connected="<<camera.connected
                <<" model="<<camera.model<<" serial="<<camera.serial<<'\n';
            if(!camera.error.empty()) std::cout<<"Camera error: "<<camera.error<<'\n';
            if(!camera.connected || !camera.error.empty()) ++failures;
            if(capture) std::cout<<"CAPTURE="<<camera.image_width<<"x"<<camera.image_height
                <<" cloud="<<camera.cloud_width<<"x"<<camera.cloud_height
                <<" points="<<camera.cloud.size()<<'\n';
        }
        if(modules) print_modules();
        std::cout<<"CHECK_RESULT="<<(failures?"DEVICE_CHECK_FAILED":"PASS")<<'\n';
        return failures?1:0;
    } catch(const std::exception& error) {
        std::cerr<<"CHECK_ERROR="<<error.what()<<'\n';
        return 2;
    }
}
