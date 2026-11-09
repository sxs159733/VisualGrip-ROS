#include "../vendor/doosan/DRFL.h"
#include <iostream>
#include <string>

// 只读现场探测工具：分别连接两台控制器，读取版本、型号、状态后断开。
// 不申请控制权，不切换安全模式，不发送任何运动或数字输出命令。
int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: probe_robots robot1_ip robot2_ip\n";
        return 2;
    }
    for (int i = 1; i <= 2; ++i) {
        DRAFramework::CDRFL robot;
        std::cout << "Robot " << i << " IP: " << argv[i] << '\n';
        if (!robot.OpenConnection(argv[i])) {
            std::cout << "Connection failed\n";
            continue;
        }
        SYSTEM_VERSION version{};
        if (robot.GetSystemVersion(&version)) {
            std::cout << "Controller: " << version._szController << '\n'
                      << "Robot model: " << version._szRobotModel << '\n'
                      << "Serial: " << version._szRobotSerial << '\n'
                      << "Flange board: " << version._szFlangeBoard << '\n';
        } else std::cout << "Version query failed\n";
        const char* library = robot.GetLibraryVersion();
        std::cout << "DRFL library: " << (library ? library : "unknown") << '\n'
                  << "Robot state: " << static_cast<int>(robot.GetRobotState()) << '\n';
        robot.CloseConnection();
    }
}
