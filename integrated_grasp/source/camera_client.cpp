// Keep the original CameraSnapshot interface; transport native SDK results over loopback.
#include <winsock2.h>
#include <ws2tcpip.h>
#include "src/camera_device.hpp"
#include <nlohmann/json.hpp>
#include <cstdint>
#include <stdexcept>
#include <limits>
#include <cstring>
#include <fstream>
#include <filesystem>
namespace {
void read_exact(SOCKET socket, void* target, size_t size) {
    auto p=static_cast<char*>(target);
    while(size) {
        const int n=recv(socket,p,int(std::min<size_t>(size,1024*1024)),0);
        if(n<=0) throw std::runtime_error("Native camera service closed or timed out");
        p+=n;size-=n;
    }
}
}
CameraSnapshot capture_camera(const std::string& ip, bool picture) {
    CameraSnapshot result;
    SOCKET socket=INVALID_SOCKET;
    WSADATA data{};
    if(WSAStartup(MAKEWORD(2,2),&data)) {result.error="Camera transport WSAStartup failed";return result;}
    try {
        IN_ADDR parsed{};
        if(InetPtonA(AF_INET,ip.c_str(),&parsed)!=1) throw std::runtime_error("Invalid camera IPv4 address");
        socket=::socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
        if(socket==INVALID_SOCKET) throw std::runtime_error("Cannot create native camera connection");
        const DWORD timeout=180000;
        setsockopt(socket,SOL_SOCKET,SO_RCVTIMEO,reinterpret_cast<const char*>(&timeout),sizeof(timeout));
        setsockopt(socket,SOL_SOCKET,SO_SNDTIMEO,reinterpret_cast<const char*>(&timeout),sizeof(timeout));
        sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(18762);
        InetPtonA(AF_INET,"127.0.0.1",&address.sin_addr);
        if(connect(socket,reinterpret_cast<sockaddr*>(&address),sizeof(address)))
            throw std::runtime_error("Native camera service unavailable; use Ubuntu launcher");
        const std::string request=std::string(picture?"capture ":"connect ")+ip+"\n";
        size_t offset=0;
        while(offset<request.size()) {
            int n=send(socket,request.data()+offset,int(request.size()-offset),0);
            if(n<=0) throw std::runtime_error("Camera request send failed");
            offset+=n;
        }
        uint32_t header[4]{};read_exact(socket,header,sizeof(header));
        if(header[0]!=0x31434756 || header[1]>65536 || header[2]>150000000 || header[3]>20000000)
            throw std::runtime_error("Invalid native camera response header");
        std::string meta(header[1],'\0');read_exact(socket,meta.data(),meta.size());
        auto j=nlohmann::json::parse(meta);
        result.connected=j.at("connected");result.model=j.at("model");result.serial=j.at("serial");
        result.firmware=j.at("firmware");result.error=j.at("error");
        result.image_width=j.at("image_width");result.image_height=j.at("image_height");
        result.cloud_width=j.at("cloud_width");result.cloud_height=j.at("cloud_height");
        if(result.image_width>20000 || result.image_height>20000 || result.cloud_width>20000 || result.cloud_height>20000 ||
           result.image_width*result.image_height*3!=header[2] || result.cloud_width*result.cloud_height!=header[3])
            throw std::runtime_error("Native camera dimensions do not match payload");
        result.image_bgr.resize(header[2]);read_exact(socket,result.image_bgr.data(),result.image_bgr.size());
        static_assert(sizeof(Point3)==3*sizeof(double),"Point3 wire layout");
        result.cloud.resize(header[3]);read_exact(socket,result.cloud.data(),result.cloud.size()*sizeof(Point3));
        if(picture && result.connected) {
            std::ofstream out("../runtime/capture.tmp",std::ios::binary);
            out.write(reinterpret_cast<const char*>(header),sizeof(header));out.write(meta.data(),meta.size());
            out.write(reinterpret_cast<const char*>(result.image_bgr.data()),result.image_bgr.size());
            out.write(reinterpret_cast<const char*>(result.cloud.data()),result.cloud.size()*sizeof(Point3));
            out.close();
            if(out) {
                // Windows MoveFileEx performs replace atomically, including the existing snapshot.
                if(!MoveFileExA("../runtime/capture.tmp","../runtime/capture.bin",MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))
                    throw std::runtime_error("Cannot publish capture to ROS runtime directory");
            } else throw std::runtime_error("Cannot write ROS capture snapshot");
        }

    } catch(const std::exception& e) { result=CameraSnapshot{};result.error=e.what(); }
    if(socket!=INVALID_SOCKET) closesocket(socket);
    WSACleanup();return result;
}
