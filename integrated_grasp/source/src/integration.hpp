#pragma once
// Loopback RPC. Virtual operation is the process startup default; transport failure never selects real.
#include "robot_device.hpp"
#include <winsock2.h>
#include <ws2tcpip.h>
#include <nlohmann/json.hpp>
#include <atomic>
#include <array>
#include <mutex>
#include <chrono>
#include <thread>
#include <stdexcept>
#include <cstdlib>
using nlohmann::json;
inline std::atomic<bool> integration_real{false};
inline int integration_arm(const std::string& s) {
    if(s=="YME7J7-M1013") return 0;
    if(s=="YME7J6-M1013") return 1;
    throw std::runtime_error("Unknown serial");
}
inline json integration_rpc(json request, int timeout_ms=3000) {
    static std::once_flag once;
    std::call_once(once,[]{ WSADATA data; WSAStartup(MAKEWORD(2,2),&data); });
    SOCKET s=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(s==INVALID_SOCKET) throw std::runtime_error("ROS bridge socket unavailable");
    struct Close { SOCKET s; ~Close(){closesocket(s);} } close{s};
    DWORD timeout=timeout_ms;
    setsockopt(s,SOL_SOCKET,SO_RCVTIMEO,reinterpret_cast<char*>(&timeout),sizeof(timeout));
    setsockopt(s,SOL_SOCKET,SO_SNDTIMEO,reinterpret_cast<char*>(&timeout),sizeof(timeout));
    unsigned long port=18764;
    if(const char* configured=std::getenv("VISUALGRIP_BRIDGE_PORT")) {
        char* end=nullptr;const auto parsed=std::strtoul(configured,&end,10);
        if(end==configured || *end!='\0' || parsed<1024 || parsed>65535)
            throw std::runtime_error("Invalid VISUALGRIP_BRIDGE_PORT");
        port=parsed;
    }
    sockaddr_in address{}; address.sin_family=AF_INET;
    address.sin_port=htons(static_cast<u_short>(port));
    address.sin_addr.s_addr=inet_addr("127.0.0.1");
    if(connect(s,reinterpret_cast<sockaddr*>(&address),sizeof(address))) throw std::runtime_error("ROS bridge offline");
    auto data=request.dump()+"\n";
    size_t sent=0;
    while(sent<data.size()) { int n=send(s,data.data()+sent,int(data.size()-sent),0); if(n<=0) throw std::runtime_error("Bridge send failed"); sent+=n; }
    std::string response; char c;
    while(response.size()<16384) { if(recv(s,&c,1,0)!=1) throw std::runtime_error("Bridge response unavailable"); if(c=='\n') return json::parse(response); response+=c; }
    throw std::runtime_error("Bridge response too large");
}
inline bool integration_command(json request,std::string& message,int timeout=3000) {
    try { auto r=integration_rpc(request,timeout); message=r.value("message",""); return r.value("ok",false); }
    catch(const std::exception& e) { message=e.what(); return false; }
}
inline RobotPose integration_pose(const std::string& serial) {
    RobotPose p; p.serial=serial;
    try {
        auto r=integration_rpc({{"op","pose"},{"arm",integration_arm(serial)}});
        if(!r.value("ok",false)) {p.error=r.value("message","");return p;}
        auto v=r.at("pose").get<std::vector<double>>(); auto q=r.at("joints_deg").get<std::vector<double>>();
        if(v.size()!=6 || q.size()!=6) throw std::runtime_error("Invalid bridge pose");
        p.x=v[0];p.y=v[1];p.z=v[2];p.rx=v[3];p.ry=v[4];p.rz=v[5];
        std::copy(q.begin(),q.end(),p.joint_angles); p.joint_angles_available=true;p.pose_available=true;p.connected=true;
        p.state=r.value("moving",false)?2:1;p.state_name=r.value("moving",false)?"VIRTUAL MOVING":"VIRTUAL STANDBY";
        p.mode_name="RViz 虚拟运行";p.model="M1013 CAD";p.active_tool="virtual_tcp";
    } catch(const std::exception& e) {p.error=e.what();}
    return p;
}
inline bool integration_move(const RobotPose& t,double speed,double acceleration,int gripper,std::string& message) {
    return integration_command({{"op","move"},{"arm",1},{"pose",{t.x,t.y,t.z,t.rx,t.ry,t.rz}},
        {"speed",speed},{"acceleration",acceleration},{"gripper",gripper},{"lock_orientation",true}},message,300000);
}
inline bool integration_relative_grasp(double dx,double dy,double dz,double speed,double acceleration,
                                       int gripper,std::string& message,int arm=1) {
    return integration_command({{"op","grasp_relative"},{"arm",arm},{"relative_delta_mm",{dx,dy,dz}},
        {"speed",speed},{"acceleration",acceleration},{"gripper",gripper}},message,300000);
}
inline bool integration_jog_vector(const std::string& serial,int axis,int direction,
                                   std::array<float,6>& vector,std::string& message) {
    try {
        auto r=integration_rpc({{"op","jog_map"},{"arm",integration_arm(serial)},
                                {"axis",axis},{"direction",direction}});
        if(!r.value("ok",false)) {message=r.value("message","");return false;}
        auto values=r.at("vector").get<std::vector<double>>();
        if(values.size()!=6) throw std::runtime_error("Invalid jog vector");
        for(int i=0;i<6;++i) vector[i]=static_cast<float>(values[i]);
        return true;
    } catch(const std::exception& e) {message=e.what();return false;}
}
inline void integration_event(json request) {
    std::string ignored; integration_command(request,ignored,500);
}
inline void integration_publish(const RobotPose& p,int arm) {
    if(integration_real && p.active_tool!="virtual_tcp" && p.connected && p.joint_angles_available) {
        std::vector<double> q(p.joint_angles,p.joint_angles+6);
        integration_event({{"op","telemetry"},{"arm",arm},{"serial",p.serial},{"joints_deg",q}});
    }
}

inline bool integration_hardware_ready(std::string& message) {
    try { auto r=integration_rpc({{"op","ping"}}); if(r.value("ok",false)&&r.value("real",false)) return true;
        message="ROS bridge is not in real mode";return false;
    } catch(const std::exception& e) {message=e.what();return false;}
}
inline bool integration_gripper_level(int index,bool open,bool& level,std::string& message) {
    try { auto r=integration_rpc({{"op","gripper_level"},{"index",index},{"open",open}});
        if(!r.value("ok",false)) {message=r.value("message","");return false;}
        level=r.at("on").get<bool>();return true;
    } catch(const std::exception& e) {message=e.what();return false;}
}
void integration_clear_plan();
