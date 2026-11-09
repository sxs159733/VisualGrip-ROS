// Exercise the actual window procedure and dropdown without any hardware calls.
#include "../source/src/main.cpp"
#include <cassert>
#include <iostream>

int main() {
    assert(!integration_real.load());
    WNDCLASSW wc{};
    wc.lpfnWndProc=wndproc;wc.hInstance=GetModuleHandleW(nullptr);
    wc.lpszClassName=L"VisualGripControlsSoftwareTest";
    assert(RegisterClassW(&wc));
    HWND window=CreateWindowW(wc.lpszClassName,L"Software test",WS_OVERLAPPEDWINDOW,
        0,0,1050,1040,nullptr,nullptr,wc.hInstance,nullptr);
    assert(window);
    for(int arm=0;arm<2;++arm) {
        SendMessageW(robot_selector,CB_SETCURSEL,arm,0);
        SendMessageW(window,WM_COMMAND,MAKEWPARAM(1004,CBN_SELCHANGE),0);
        assert(selected_robot_index()==arm+1);
        assert(active_gripper_index==arm+1);
        for(int id:{1001,1002,1003,1005,1006,1007,1008,1009,1010,1011,1012,1013}) {
            HWND control=GetDlgItem(window,id);assert(control);
            assert(GetWindowLongPtrW(control,GWL_STYLE)&WS_VISIBLE);
            assert(IsWindowEnabled(control));
        }
        for(int id=1020;id<=1043;++id) {
            HWND control=GetDlgItem(window,id);assert(control);
            assert(GetWindowLongPtrW(control,GWL_STYLE)&WS_VISIBLE);
        }
    }
    // Cartesian and joint buttons must not overlap after restoring full status panels.
    RECT cart{},joint{},status{},output{};
    GetWindowRect(GetDlgItem(window,1031),&cart);
    GetWindowRect(GetDlgItem(window,1032),&joint);
    GetWindowRect(realtime_status_handles[1],&status);
    GetWindowRect(output_handle,&output);
    assert(cart.right<=joint.left);
    assert(status.bottom<=output.top);
    DestroyWindow(window);
    std::cout<<"UI_CONTROLS_PASS: both arms retain all buttons; virtual gripper follows selection; panels do not overlap\n";
}
