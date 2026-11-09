#include "../source/src/integration.hpp"
#include <cassert>
#include <iostream>
#include <thread>
#include <chrono>
int main() {
    assert(!integration_real.load());
    const auto p=query_robot_pose("192.168.137.102","YME7J6-M1013");
    assert(p.connected && p.pose_available && p.joint_angles_available);
    std::string message;
    assert(enable_robot_servo("invalid-ip","YME7J6-M1013",message));
    auto wait_gripper=[](double target) {
        for(int i=0;i<80;++i) {
            if(std::abs(integration_rpc({{"op","ping"}})["grippers"]["right"].get<double>()-target)<1e-9)return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    };
    assert(set_gripper_output("invalid-ip",1,true,message));
    assert(wait_gripper(.005));
    assert(set_gripper_output("invalid-ip",1,false,message));
    assert(wait_gripper(0));
    auto target=p;target.x+=2;
    assert(move_robot2_to_pose("invalid-ip",target,30,30,message));
    auto after=query_robot_pose("invalid-ip","YME7J6-M1013");
    assert(std::abs(after.x-target.x)<.31);
    const double before_joint=after.joint_angles[2];
    std::atomic<bool> held{true};
    std::thread joint_worker([&] {
        assert(run_robot_jog("invalid-ip","YME7J6-M1013",2,1,5,held,message,true));
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(180));
    held.store(false);joint_worker.join();
    after=query_robot_pose("invalid-ip","YME7J6-M1013");
    assert(after.joint_angles[2]>before_joint);
    assert(stop_robot_motion("invalid-ip","YME7J6-M1013",message));
    assert(!integration_command({{"op","mode"},{"real",true}},message));
    assert(!integration_real.load());
    std::cout<<"VIRTUAL_API_PASS: invalid robot IPs; virtual pose, servo, gripper, Cartesian move, J1-J6 jog, stop, real-mode gate\n";
}
