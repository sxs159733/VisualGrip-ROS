#pragma once
#include <string>
#include <atomic>

// 控制器信息来自设备实时查询，不把压缩包中的演示 IP 视为已验证配置。
struct RobotInfo {
    bool connected{};
    std::string controller, model, serial, flange_board, library;
    int state = -1;
    std::string error;
};

struct RobotPose {
    bool connected{};
    double x{}, y{}, z{}, rx{}, ry{}, rz{};
    bool torque_available{};
    double torque_age_seconds{}; // 从监控回调采样到生成快照的间隔，用于界面判断力矩是否过期。
    double joint_torque[6]{};
    std::string active_tool;
    int state = -1;
    std::string error;
    // 通信、位姿和监控数据分别标记，防止把暂无位姿误报成网络断开。
    bool pose_available{}, busy{}, joint_angles_available{};
    double joint_angles[6]{}; // 基于编码器的六个关节角，单位度。
    std::string serial, state_name, mode_name, authority_name;
    std::string model, controller_version, library_version;
    int safety_state=-1;
    std::string safety_name;
};

RobotInfo query_robot(const std::string& ip);
RobotPose query_robot_pose(const std::string& ip);
// 按已知身份读取指定机械臂的长连接快照。忙时立即返回 busy，不等待运动线程。
RobotPose query_robot_pose(const std::string& ip,const std::string& expected_serial);

// 两台机械臂共用的按住点动入口。速度为 SDK 规定的百分比（0,100]，坐标为基座。
// held 由 UI 在松开、失去鼠标捕获或窗口失活时清零。准备阶段松开就取消，
// 已开始时发送 Jog(0)；控制器拒绝停止时再尝试 QUICK 停止并报告错误。
bool run_robot_jog(const std::string& ip,const std::string& expected_serial,
                   int axis,int direction,double percent,const std::atomic<bool>& held,
                   std::string& message,bool joint_space=false);
// 停止由序列号指定的机械臂；调用方冻结本次选择，避免下拉框切换导致停错设备。
bool stop_robot_motion(const std::string& ip,const std::string& expected_serial,std::string& message);
// 关闭指定机械臂伺服，调用 SDK 的 servo_off 并核对反馈；不会改变任何夹爪输出。
bool disable_robot_servo(const std::string& ip,const std::string& expected_serial,std::string& message,
                         const std::atomic<bool>* allowed=nullptr);

// 夹爪编号：1 = 法兰工具数字输出 DO4（原夹爪）；2 = 控制器箱普通数字输出 DO2（新夹爪）。
// 两台夹爪都装在机械臂 2 上，通过 gripper_index 选择本次要驱动的控制口。
constexpr int GRIPPER_FLANGE_DO4 = 1;
constexpr int GRIPPER_CTRLBOX_DO2 = 2;

// 让机械臂 2 以基座坐标系下的直线运动到指定 TCP 位姿，随后接通指定夹爪。
// gripper_index 决定到位后驱动哪一个控制口（见上面的常量）。
// 调用方必须已经完成候选点计算和人工确认；函数仍会申请控制权并核对机械臂 2 序列号。
bool move_robot2_and_close_gripper(const std::string& ip, const RobotPose& target,
                                   double speed, double acceleration, int gripper_index,
                                   std::string& message);

// 按基坐标系下的绝对 TCP 位姿移动机械臂 2。target 的 X/Y/Z/Rx/Ry/Rz
// 都会直接发送给控制器，适合现场手动调试；不控制夹爪 DO4。
bool move_robot2_to_pose(const std::string& ip, const RobotPose& target,
                         double speed, double acceleration, std::string& message);

// 立即请求机械臂 2 快速停止。该函数只停止当前运动，不会关闭伺服，也不会改变夹爪状态。
// 停止后本次分段抓取的计划会被保留，可用 resume_robot2_grasp 从停住的那一段继续。
bool stop_robot2_motion(const std::string& ip, std::string& message);
// 每次人工确认启动后重置取消标记；不能在运行中调用。
void prepare_robot2_grasp();

// 当前是否有一段被停止/打断、还可以继续的分段抓取。
bool robot2_has_resumable_plan();
// 从上次停住的那一段继续运动，直到夹爪动作完成。续跑复用原计划的抬升高度、
// 路径与锁定姿态，不会以当前位置重新规划。返回 false 时 message 说明原因。
bool resume_robot2_grasp(std::string& message);

// 仅控制机械臂 2 上指定夹爪的控制口，并以实机序列号核对设备身份。
// gripper_index=1 写法兰工具数字输出 DO4；gripper_index=2 写控制器箱普通数字输出 DO2。
// 会申请普通控制权以写入 IO，但不会改变安全模式或发送运动轨迹。
// 返回 false 时应检查控制器状态、IO 配置和现场夹爪反馈。
bool set_gripper_output(const std::string& ip, int gripper_index, bool on, std::string& error);

// 为指定机械臂申请普通控制权并打开伺服；连接会保持到程序退出。
// expected_serial 用于防止 IP 填错后操作另一台设备。
// 若已是 STANDBY，仅申请控制权并返回成功；其他状态按设备反馈验证是否允许使能。
bool enable_robot_servo(const std::string& ip, const std::string& expected_serial,
                        std::string& message,const std::atomic<bool>* allowed=nullptr);
