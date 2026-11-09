#include "../src/hold_to_run.hpp"
#include <cassert>
#include <stdexcept>
#include <iostream>

// 离线验证真实点动使用的时序函数。所有动作由计数器替代，不连接机械臂。
// 覆盖最危险的情形：等待控制权时松开、松开后不再启动，以及运行异常仍停止。
int main() {
    std::atomic<bool> held{false};
    int starts=0,stops=0,prepares=0;
    auto prepare=[&] { ++prepares; return true; };
    auto start=[&] { ++starts; return true; };
    auto stop=[&] { ++stops; return true; };

    auto result=hold_to_run(held,prepare,start,[]{return true;},stop);
    assert(result==HoldResult::Cancelled && prepares==0 && starts==0 && stops==0);

    // 模拟建立连接/示教器交接尚未结束时松开。即便随后授权成功，也不能发运动指令。
    held=true;
    result=hold_to_run(held,[&]{held=false; return true;},start,[]{return true;},stop);
    assert(result==HoldResult::Cancelled && starts==0 && stops==0);

    // 正常按住起动一次；下一次监控模拟松开，停止恰好一次。
    held=true;
    result=hold_to_run(held,prepare,start,[&]{held=false; return true;},stop);
    assert(result==HoldResult::Stopped && starts==1 && stops==1);

    // 控制权或模式准备失败时绝不能尝试起动。
    held=true;
    result=hold_to_run(held,[]{return false;},start,[]{return true;},stop);
    assert(result==HoldResult::PreparationFailed && starts==1 && stops==1);

    // 控制器拒绝起动时向上报告失败；没有发送第二次非零速度来重试。
    result=hold_to_run(held,prepare,[]{return false;},[]{return true;},stop);
    assert(result==HoldResult::StartFailed && stops==1);

    // 监控异常必须执行停止后再抛出，不能因 C++ 异常跳过松开停止路径。
    try {
        hold_to_run(held,prepare,start,[]()->bool {throw std::runtime_error("offline monitor error");},stop);
        assert(false);
    } catch(const std::runtime_error&) { assert(starts==2 && stops==2); }

    // 停止被控制器拒绝时不能报告 Stopped，更不能偷偷重新启动。
    held=true;
    result=hold_to_run(held,prepare,start,[&]{held=false; return false;},[]{return false;});
    assert(result==HoldResult::StopFailed && starts==3);
    std::cout << "hold-to-run offline safety scenarios passed\n";
}
