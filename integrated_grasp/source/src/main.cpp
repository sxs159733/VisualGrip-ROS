#include "integration.hpp"
#include "core.hpp"
#include "robot_device.hpp"
#include "camera_device.hpp"
#include "vision_geometry.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <windowsx.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <thread>
#include <memory>
#include <array>
#include <mutex>
#include <atomic>
#include <chrono>

// 主窗口只做三类事情：
// 1. 从 Mech-Eye 相机采集点云，列出所有圆形候选并由操作员选择目标圆心；
// 2. 读取两台斗山机械臂的控制器信息、实时 TCP 位姿、伺服状态和夹爪 DO4；
// 3. 按手动基准和目标圆心相对位移执行分段抓取，并在后台线程里保持 UI 可停止。
namespace {
// Wine's default stock font differs from Windows; use an explicit CJK UI font.
void apply_ubuntu_font(HWND parent) {
    static HFONT font=CreateFontW(-15,0,0,0,FW_NORMAL,FALSE,FALSE,FALSE,
        DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,
        DEFAULT_PITCH|FF_DONTCARE,L"Microsoft YaHei");
    EnumChildWindows(parent,[](HWND child,LPARAM value)->BOOL {
        SendMessageW(child,WM_SETFONT,static_cast<WPARAM>(value),TRUE);return TRUE;
    },reinterpret_cast<LPARAM>(font));
}
HWND window_handle{}, output_handle{}, robot_selector{}, realtime_status_handles[2]{}, jog_title_handle{};
WNDPROC original_button_proc{};
// 点动意图只由 UI 设置；后台线程负责准备、起动和停止，鼠标松开不再等待 SDK。
bool jog_running=false;
std::atomic<bool> jog_held{false};
std::thread jog_worker;
HWND held_jog_button{};
int jog_robot_index=2;
constexpr UINT jog_done_message=WM_APP+33;
// 每台设备独立采样。UI 只读缓存，某台离线或控制权交接不会阻塞另一台的界面。
struct TelemetrySlot {
    RobotPose pose;
    std::string ip;
    std::chrono::steady_clock::time_point updated{};
};
std::thread telemetry_workers[2];
std::atomic<bool> telemetry_stop{false};
std::mutex telemetry_mutex;
TelemetrySlot telemetry[2];
std::string telemetry_ips[2]{"192.168.137.101","192.168.137.102"};
int selected_robot_index();
std::string selected_robot_ip();
void sync_robot_controls();
void end_jog();
// 后台线程负责分段运动，主线程持续处理停止按钮。完成信息通过窗口消息交回 UI。
std::thread grasp_worker;
bool grasp_running=false;
constexpr UINT grasp_done_message=WM_APP+31;
// 伺服申请可能等待示教器确认。放在独立线程，避免等待期间阻塞窗口消息循环。
std::thread servo_worker;
bool servo_running=false;
std::atomic<bool> servo_allowed{false}; // 停止按钮可取消等待交接，无须等待设备会话锁。
constexpr UINT servo_done_message=WM_APP+32;
std::map<int, HWND> inputs;
std::vector<unsigned char> preview_pixels;
BITMAPINFO preview_info{};
RECT preview_rect{696, 474, 1016, 692};

enum Field {
    DEPTH_HEIGHT = 100, H, SPEED, ACC, ROBOT1, ROBOT2, CAMERA,
    REF_CX, REF_CY, REF_CZ, REF_RX, REF_RY, REF_RZ,
    POS_STEP, ROT_STEP, JOINT_STEP, GRIPPER_SELECT
};

struct PixelPoint {
    int x{}, y{};
};

struct PreviewCandidate {
    int index{};
    int image_x{}, image_y{};
    int radius_x{}, radius_y{};
    Detection detection;
    bool has_point{};
};

std::vector<PreviewCandidate> latest_preview_candidates;
int latest_preview_width = 900;
int latest_preview_height = 650;
// 最近一次生成的处理图路径；目标选择窗口里的“用系统查看器打开”按钮会用到它。
std::filesystem::path latest_marked_path;

// 相对位置法的基准记录：操作员先把机械臂 2 手动移到基准圆心，再由程序读取并保存。
// camera_center 与 tcp_pose 成对保存，后续只允许它们一起参与目标位姿计算。
struct GraspReference {
    bool valid{};
    int candidate_index{};
    Point3 camera_center{};
    RobotPose tcp_pose{};
};
GraspReference grasp_reference;
RobotPose calculated_target;
Point3 calculated_robot_delta{};
bool calculated_target_valid{};

// 两个夹爪都装在机械臂 2，区别只在控制口：夹爪 1 用法兰工具口 DO4，夹爪 2 用
// 控制器箱普通口 DO2。两者共用界面上同一组 6 个手动标定输入框，切换夹爪时
// 先把当前数值存回原夹爪，再把目标夹爪的标定值载入，界面布局与原程序保持一致。
struct GripperReference {
    std::wstring cx, cy, cz, rx, ry, rz;
};
constexpr int GRIPPER_COUNT = 2;
GripperReference gripper_references[GRIPPER_COUNT]{
    // 夹爪 1 · 法兰 DO4：现场已确认的初始位置
    {L"-84.17", L"32.14", L"955.33", L"-445.8", L"214.43", L"401.54"},
    // 夹爪 2 · 控制口 DO2：用户提供的初始位置
    {L"-62", L"-8", L"958", L"-402.26", L"197.11", L"341.77"},
};
HWND gripper_selector{};
int active_gripper_index = GRIPPER_FLANGE_DO4;

std::wstring gripper_label(int index) {
    return index == GRIPPER_CTRLBOX_DO2 ? L"夹爪 2（控制器箱 DO2）" : L"夹爪 1（法兰 DO4）";
}

std::wstring gripper_port_label(int index) {
    return index == GRIPPER_CTRLBOX_DO2 ? L"控制器箱普通数字输出 DO2" : L"法兰工具数字输出 DO4";
}

void add_field(int id, const wchar_t* label, const wchar_t* initial, int col, int row) {
    const int x = 16 + col * 340;
    const int y = 16 + row * 32;
    CreateWindowW(L"STATIC", label, WS_CHILD | WS_VISIBLE, x, y + 4, 152, 22,
                  window_handle, nullptr, nullptr, nullptr);
    inputs[id] = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", initial,
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, x + 154, y, 170, 25,
        window_handle, reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),
        nullptr, nullptr);
}

std::wstring value(int id) {
    wchar_t buffer[256]{};
    GetWindowTextW(inputs.at(id), buffer, 256);
    return buffer;
}

double number(int id) {
    // 拒绝空值、非有限值和带多余字符的输入，防止手动基准输错后仍生成轨迹。
    const auto text=value(id);
    size_t consumed=0;
    const double result=std::stod(text,&consumed);
    if(!std::isfinite(result)||text.find_first_not_of(L" \t\r\n",consumed)!=std::wstring::npos)
        throw std::runtime_error("Invalid numeric input");
    return result;
}

// 把界面上 6 个手动标定框的内容存回指定夹爪的记录。
void save_reference_fields(int index) {
    if (index < 1 || index > GRIPPER_COUNT) return;
    gripper_references[index - 1] = {value(REF_CX), value(REF_CY), value(REF_CZ),
                                     value(REF_RX), value(REF_RY), value(REF_RZ)};
}

// 把指定夹爪的标定记录写回 6 个手动标定框。
void load_reference_fields(int index) {
    if (index < 1 || index > GRIPPER_COUNT) return;
    const auto& reference = gripper_references[index - 1];
    SetWindowTextW(inputs.at(REF_CX), reference.cx.c_str());
    SetWindowTextW(inputs.at(REF_CY), reference.cy.c_str());
    SetWindowTextW(inputs.at(REF_CZ), reference.cz.c_str());
    SetWindowTextW(inputs.at(REF_RX), reference.rx.c_str());
    SetWindowTextW(inputs.at(REF_RY), reference.ry.c_str());
    SetWindowTextW(inputs.at(REF_RZ), reference.rz.c_str());
}

// 读取夹爪下拉框当前选择；下拉框尚未建立时退回最近一次生效的编号。
int current_gripper_index() {
    if (!gripper_selector) return active_gripper_index;
    const int selection = static_cast<int>(SendMessageW(gripper_selector, CB_GETCURSEL, 0, 0));
    return selection == 1 ? GRIPPER_CTRLBOX_DO2 : GRIPPER_FLANGE_DO4;
}

std::string narrow(const std::wstring& s) {
    const int n = WideCharToMultiByte(CP_UTF8, 0, s.data(), static_cast<int>(s.size()),
                                      nullptr, 0, nullptr, nullptr);
    std::string out(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, s.data(), static_cast<int>(s.size()),
                        out.data(), n, nullptr, nullptr);
    return out;
}

std::wstring widen(const std::string& s) {
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()),
                                      nullptr, 0);
    std::wstring out(n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()),
                        out.data(), n);
    return out;
}

void log(const std::wstring& text) {
    const auto n = GetWindowTextLengthW(output_handle);
    SendMessageW(output_handle, EM_SETSEL, n, n);
    SendMessageW(output_handle, EM_REPLACESEL, FALSE,
                 reinterpret_cast<LPARAM>((text + L"\r\n").c_str()));
}

std::filesystem::path output_dir() {
    auto path = std::filesystem::current_path() / "capture_outputs";
    std::filesystem::create_directories(path);
    return path;
}

// 设备身份集中维护，所有选中机械臂的手动操作都使用同一组 IP 与序列号。
std::string robot_serial(int index) { return index==1?"YME7J7-M1013":"YME7J6-M1013"; }

void start_telemetry() {
    for(int i=0;i<2;++i) telemetry_workers[i]=std::thread([i] {
        while(!telemetry_stop.load()) {
            std::string ip;
            { std::lock_guard<std::mutex> guard(telemetry_mutex); ip=telemetry_ips[i]; }
            RobotPose pose;
            try { pose=query_robot_pose(ip,robot_serial(i+1)); integration_publish(pose,i); }
            catch(const std::exception& e) { pose.error=std::string("设备采样异常：")+e.what(); }
            {
                std::lock_guard<std::mutex> guard(telemetry_mutex);
                auto& slot=telemetry[i];
                // 保留忙碌时的最后一份读数，同时明确标出它不是本次的新读数。
                if(slot.ip!=ip) slot=TelemetrySlot{};
                slot.ip=ip;
                if(pose.busy) slot.pose.busy=true;
                else {
                    slot.pose=std::move(pose);
                    if(slot.pose.connected) slot.updated=std::chrono::steady_clock::now();
                }
            }
            // 分成短等待，关闭窗口时不必等完一个长采样周期。
            for(int n=0;n<1 && !telemetry_stop.load();++n)
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });
}

void sync_robot_controls() {
    // 两台机械臂保留同一组控件；实机 IO 的设备身份仍由原接线配置决定。
    const int index=selected_robot_index();
    const auto name=L"机械臂 "+std::to_wstring(index);
    SetWindowTextW(GetDlgItem(window_handle,1007),(name+L" · 打开伺服").c_str());
    SetWindowTextW(GetDlgItem(window_handle,1008),(name+L" · 关闭伺服").c_str());
    SetWindowTextW(GetDlgItem(window_handle,1012),(L"立即停止 · 机械臂 "+std::to_wstring(index)).c_str());
    SetWindowTextW(jog_title_handle,(name+L" · 公共坐标点动（松开停止）").c_str());
    for(const int id:{1002,1003,1010,1011,1013})
        ShowWindow(GetDlgItem(window_handle,id),SW_SHOW);
    SetWindowTextW(GetDlgItem(window_handle,1002),(L"夹爪"+std::to_wstring(active_gripper_index)+L"开（靠近）").c_str());
    SetWindowTextW(GetDlgItem(window_handle,1003),(L"夹爪"+std::to_wstring(active_gripper_index)+L"关（分开）").c_str());
    SetWindowTextW(GetDlgItem(window_handle,1011),(L"执行相对位移抓取 · "+name).c_str());
    SetWindowTextW(GetDlgItem(window_handle,1014),integration_real?
        L"实机抓取沿用机械臂2；夹爪IO仍使用机械臂2的DO4/DO2。\n点动/伺服跟随所选机械臂。":
        L"虚拟点动/抓取跟随所选机械臂。夹爪开：两指间距缩小；关：间距增大。\n抓取前开爪，到位后关爪。");
}

PixelPoint project_xy(const Point3& p, double min_x, double max_x,
                      double min_y, double max_y, int width, int height) {
    const double sx = (max_x > min_x) ? (p.x - min_x) / (max_x - min_x) : 0.5;
    const double sy = (max_y > min_y) ? (p.y - min_y) / (max_y - min_y) : 0.5;
    return {
        std::clamp(static_cast<int>(sx * (width - 1)), 0, width - 1),
        std::clamp(height - 1 - static_cast<int>(sy * (height - 1)), 0, height - 1)
    };
}

// DepthCircle 保存由深度变化分割出的物体候选。table_distance 是候选相对工作台
// 平面的平均离台高度；camera_point 是圆心附近同一物体顶面点的稳健 XYZ 估计。
struct DepthCircle {
    int center_x{}, center_y{};
    int min_x{}, min_y{}, max_x{}, max_y{};
    unsigned pixels{};
    Point3 camera_point{};
    bool has_point{};
    double table_distance{};
};

void put_pixel(std::vector<unsigned char>& rgb, int width, int height,
               int x, int y, unsigned char r, unsigned char g, unsigned char b) {
    if (x < 0 || y < 0 || x >= width || y >= height) return;
    const size_t offset = (static_cast<size_t>(y) * width + x) * 3;
    rgb[offset + 0] = b;
    rgb[offset + 1] = g;
    rgb[offset + 2] = r;
}

void fill_rect(std::vector<unsigned char>& rgb, int width, int height,
               int x0, int y0, int x1, int y1,
               unsigned char r, unsigned char g, unsigned char b) {
    // 给候选编号先铺一块深色底，避免绿色/黄色数字落在亮色深度图上看不清。
    for (int y = (std::max)(0, y0); y <= (std::min)(height - 1, y1); ++y)
        for (int x = (std::max)(0, x0); x <= (std::min)(width - 1, x1); ++x)
            put_pixel(rgb, width, height, x, y, r, g, b);
}

void put_block(std::vector<unsigned char>& rgb, int width, int height,
               int x, int y, int scale, unsigned char r, unsigned char g, unsigned char b) {
    for (int yy = 0; yy < scale; ++yy)
        for (int xx = 0; xx < scale; ++xx)
            put_pixel(rgb, width, height, x + xx, y + yy, r, g, b);
}

void draw_cross(std::vector<unsigned char>& rgb, int width, int height,
                PixelPoint center, int radius) {
    for (int d = -radius; d <= radius; ++d) {
        put_pixel(rgb, width, height, center.x + d, center.y, 255, 0, 0);
        put_pixel(rgb, width, height, center.x, center.y + d, 255, 0, 0);
    }
}

void draw_circle(std::vector<unsigned char>& rgb, int width, int height,
                 PixelPoint center, int radius_x, int radius_y,
                 unsigned char r, unsigned char g, unsigned char b) {
    const int steps=240;
    for (int i=0;i<steps;++i) {
        const double a=2.0*3.14159265358979323846*i/steps;
        const int x=center.x+static_cast<int>(std::cos(a)*radius_x);
        const int y=center.y+static_cast<int>(std::sin(a)*radius_y);
        for (int dx=-1;dx<=1;++dx)
            for (int dy=-1;dy<=1;++dy)
                put_pixel(rgb,width,height,x+dx,y+dy,r,g,b);
    }
}

void draw_segment_digit(std::vector<unsigned char>& rgb,int width,int height,
                        int x,int y,int digit,unsigned char r,unsigned char g,unsigned char b) {
    static const bool seg[10][7]={
        {1,1,1,1,1,1,0},{0,1,1,0,0,0,0},{1,1,0,1,1,0,1},{1,1,1,1,0,0,1},
        {0,1,1,0,0,1,1},{1,0,1,1,0,1,1},{1,0,1,1,1,1,1},{1,1,1,0,0,0,0},
        {1,1,1,1,1,1,1},{1,1,1,1,0,1,1}};
    auto hline=[&](int yy){for(int xx=0;xx<9;++xx) put_pixel(rgb,width,height,x+xx,y+yy,r,g,b);};
    auto vline=[&](int xx,int y0){for(int yy=0;yy<8;++yy) put_pixel(rgb,width,height,x+xx,y+y0+yy,r,g,b);};
    if(seg[digit][0]) hline(0);  if(seg[digit][1]) vline(8,1);  if(seg[digit][2]) vline(8,10);
    if(seg[digit][3]) hline(18); if(seg[digit][4]) vline(0,10); if(seg[digit][5]) vline(0,1);
    if(seg[digit][6]) hline(9);
}

void draw_segment_digit_scaled(std::vector<unsigned char>& rgb,int width,int height,
                               int x,int y,int digit,int scale,
                               unsigned char r,unsigned char g,unsigned char b) {
    static const bool seg[10][7]={
        {1,1,1,1,1,1,0},{0,1,1,0,0,0,0},{1,1,0,1,1,0,1},{1,1,1,1,0,0,1},
        {0,1,1,0,0,1,1},{1,0,1,1,0,1,1},{1,0,1,1,1,1,1},{1,1,1,0,0,0,0},
        {1,1,1,1,1,1,1},{1,1,1,1,0,1,1}};
    auto hline=[&](int yy){for(int xx=0;xx<9;++xx) put_block(rgb,width,height,x+xx*scale,y+yy*scale,scale,r,g,b);};
    auto vline=[&](int xx,int y0){for(int yy=0;yy<8;++yy) put_block(rgb,width,height,x+xx*scale,y+(y0+yy)*scale,scale,r,g,b);};
    if(seg[digit][0]) hline(0);  if(seg[digit][1]) vline(8,1);  if(seg[digit][2]) vline(8,10);
    if(seg[digit][3]) hline(18); if(seg[digit][4]) vline(0,10); if(seg[digit][5]) vline(0,1);
    if(seg[digit][6]) hline(9);
}

void draw_number(std::vector<unsigned char>& rgb,int width,int height,
                 PixelPoint p,int number,unsigned char r,unsigned char g,unsigned char b) {
    const std::wstring text=std::to_wstring(number);
    int x=p.x,y=p.y;
    for (wchar_t ch:text) {
        if (ch>=L'0'&&ch<=L'9') draw_segment_digit(rgb,width,height,x,y,ch-L'0',r,g,b);
        x+=12;
    }
}

void draw_number_scaled(std::vector<unsigned char>& rgb,int width,int height,
                        PixelPoint p,int number,int scale,
                        unsigned char r,unsigned char g,unsigned char b) {
    const std::wstring text=std::to_wstring(number);
    int x=p.x,y=p.y;
    for (wchar_t ch:text) {
        if (ch>=L'0'&&ch<=L'9') draw_segment_digit_scaled(rgb,width,height,x,y,ch-L'0',scale,r,g,b);
        x+=12*scale;
    }
}

void save_bmp(const std::filesystem::path& path, int width, int height,
              const std::vector<unsigned char>& bgr) {
    const int row_stride = (width * 3 + 3) & ~3;
    const std::uint32_t pixel_bytes = static_cast<std::uint32_t>(row_stride * height);
    const std::uint32_t file_bytes = 54 + pixel_bytes;
    unsigned char header[54]{};
    header[0] = 'B';
    header[1] = 'M';
    *reinterpret_cast<std::uint32_t*>(&header[2]) = file_bytes;
    *reinterpret_cast<std::uint32_t*>(&header[10]) = 54;
    *reinterpret_cast<std::uint32_t*>(&header[14]) = 40;
    *reinterpret_cast<std::int32_t*>(&header[18]) = width;
    *reinterpret_cast<std::int32_t*>(&header[22]) = -height;
    *reinterpret_cast<std::uint16_t*>(&header[26]) = 1;
    *reinterpret_cast<std::uint16_t*>(&header[28]) = 24;
    *reinterpret_cast<std::uint32_t*>(&header[34]) = pixel_bytes;

    std::ofstream file(path, std::ios::binary);
    file.write(reinterpret_cast<const char*>(header), sizeof(header));
    std::vector<unsigned char> row(row_stride);
    for (int y = 0; y < height; ++y) {
        std::copy_n(bgr.data() + static_cast<size_t>(y) * width * 3, width * 3, row.data());
        file.write(reinterpret_cast<const char*>(row.data()), row.size());
    }
}

bool is_valid_point(const Point3& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

std::optional<Point3> point_from_image_pixel(const CameraSnapshot& snapshot, int image_x, int image_y) {
    if (snapshot.cloud.empty() || snapshot.cloud_width == 0 || snapshot.cloud_height == 0 ||
        snapshot.image_width == 0 || snapshot.image_height == 0) return {};

    const int cloud_x = std::clamp(static_cast<int>(
        image_x * static_cast<double>(snapshot.cloud_width) / snapshot.image_width), 0,
        static_cast<int>(snapshot.cloud_width) - 1);
    const int cloud_y = std::clamp(static_cast<int>(
        image_y * static_cast<double>(snapshot.cloud_height) / snapshot.image_height), 0,
        static_cast<int>(snapshot.cloud_height) - 1);

    // 圆心像素可能落在高光、孔洞或边缘上，先查中心，再逐步扩大邻域找最近有效点。
    for (int radius = 0; radius <= 8; ++radius) {
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                if (std::abs(dx) != radius && std::abs(dy) != radius) continue;
                const int x = cloud_x + dx;
                const int y = cloud_y + dy;
                if (x < 0 || y < 0 || x >= static_cast<int>(snapshot.cloud_width) ||
                    y >= static_cast<int>(snapshot.cloud_height)) continue;
                const auto& p = snapshot.cloud[static_cast<size_t>(y) * snapshot.cloud_width + x];
                if (is_valid_point(p)) return p;
            }
        }
    }
    return {};
}

// 用点云中的多数工作台像素拟合平面。三点随机组合的 RANSAC 先排除圆柱、夹具等
// 少量离群物，再以到该平面的距离判断哪个像素明显离开台面。
struct TablePlane { double a{}, b{}, c{}, d{}; bool valid{}; };

TablePlane estimate_table_plane(const CameraSnapshot& snapshot) {
    std::vector<Point3> samples;
    const size_t stride = (std::max)(size_t{1}, snapshot.cloud.size() / 8000);
    for (size_t i = 0; i < snapshot.cloud.size(); i += stride)
        if (is_valid_point(snapshot.cloud[i])) samples.push_back(snapshot.cloud[i]);
    if (samples.size() < 30) return {};
    TablePlane best{}; int best_count = 0;
    for (int trial = 0; trial < 160; ++trial) {
        const auto& p1 = samples[(trial * 97 + 11) % samples.size()];
        const auto& p2 = samples[(trial * 193 + 101) % samples.size()];
        const auto& p3 = samples[(trial * 389 + 313) % samples.size()];
        const double ux=p2.x-p1.x, uy=p2.y-p1.y, uz=p2.z-p1.z;
        const double vx=p3.x-p1.x, vy=p3.y-p1.y, vz=p3.z-p1.z;
        double a=uy*vz-uz*vy, b=uz*vx-ux*vz, c=ux*vy-uy*vx;
        const double n=std::sqrt(a*a+b*b+c*c);
        if (n < 1e-6) continue;
        a/=n; b/=n; c/=n;
        const double d=-(a*p1.x+b*p1.y+c*p1.z);
        int inliers=0;
        for (const auto& p:samples)
            if (std::abs(a*p.x+b*p.y+c*p.z+d) < 3.0) ++inliers;
        if (inliers > best_count) { best={a,b,c,d,true}; best_count=inliers; }
    }
    return best;
}

double point_plane_distance(const TablePlane& plane, const Point3& p) {
    return std::abs(plane.a*p.x + plane.b*p.y + plane.c*p.z + plane.d);
}

std::vector<unsigned char> make_depth_image(const CameraSnapshot& snapshot) {
    std::vector<double> depths;
    for (const auto& p:snapshot.cloud) if (is_valid_point(p)) depths.push_back(p.z);
    const int width=static_cast<int>(snapshot.cloud_width), height=static_cast<int>(snapshot.cloud_height);
    std::vector<unsigned char> image(static_cast<size_t>(width)*height*3, 0);
    if (depths.empty()) return image;
    std::sort(depths.begin(), depths.end());
    const double low=depths[depths.size()/50], high=depths[depths.size()*49/50];
    const double range=(std::max)(1.0, high-low);
    for (size_t i=0;i<snapshot.cloud.size();++i) {
        if (!is_valid_point(snapshot.cloud[i])) continue;
        const int v=std::clamp(static_cast<int>(255.0*(high-snapshot.cloud[i].z)/range),0,255);
        image[i*3]=static_cast<unsigned char>(v/3); image[i*3+1]=static_cast<unsigned char>(v);
        image[i*3+2]=static_cast<unsigned char>(255-v/2);
    }
    return image;
}

std::vector<DepthCircle> detect_depth_circles(const CameraSnapshot& snapshot, double height_threshold) {
    const int width=static_cast<int>(snapshot.cloud_width), height=static_cast<int>(snapshot.cloud_height);
    if (width<=0 || height<=0 || snapshot.cloud.size()<static_cast<size_t>(width)*height) return {};
    const TablePlane plane=estimate_table_plane(snapshot);
    if (!plane.valid) return {};
    std::vector<char> foreground(snapshot.cloud.size()), used(snapshot.cloud.size());
    for (size_t i=0;i<snapshot.cloud.size();++i)
        foreground[i]=is_valid_point(snapshot.cloud[i]) &&
                      point_plane_distance(plane,snapshot.cloud[i]) >= height_threshold;
    std::vector<DepthCircle> result;
    const int min_pixels=(std::max)(60,width*height/40000);
    for (int y0=0;y0<height;++y0) for (int x0=0;x0<width;++x0) {
        const size_t start=static_cast<size_t>(y0)*width+x0;
        if (!foreground[start] || used[start]) continue;
        std::vector<PixelPoint> queue{{x0,y0}}; used[start]=1;
        int min_x=x0,max_x=x0,min_y=y0,max_y=y0; long long sx=0,sy=0; double distance_sum=0;
        for(size_t head=0;head<queue.size();++head) {
            const auto p=queue[head]; const size_t id=static_cast<size_t>(p.y)*width+p.x;
            sx+=p.x; sy+=p.y; distance_sum+=point_plane_distance(plane,snapshot.cloud[id]);
            min_x=(std::min)(min_x,p.x); max_x=(std::max)(max_x,p.x);
            min_y=(std::min)(min_y,p.y); max_y=(std::max)(max_y,p.y);
            const int dirs[4][2]{{1,0},{-1,0},{0,1},{0,-1}};
            for(const auto& d:dirs) { const int nx=p.x+d[0],ny=p.y+d[1];
                if(nx<0||ny<0||nx>=width||ny>=height) continue;
                const size_t nid=static_cast<size_t>(ny)*width+nx;
                if(foreground[nid]&&!used[nid]) {used[nid]=1;queue.push_back({nx,ny});}
            }
        }
        const int pixels=static_cast<int>(queue.size()), bw=max_x-min_x+1,bh=max_y-min_y+1;
        if(pixels<min_pixels || bw<8 || bh<8) continue;
        const double roundness=std::abs(bw-bh)/static_cast<double>((std::max)(bw,bh));
        const double fill=pixels/static_cast<double>(bw*bh);
        if(roundness>0.40 || fill<0.20 || fill>0.98) continue;
        const int cx=static_cast<int>(sx/pixels),cy=static_cast<int>(sy/pixels);
        // 圆心单个像素可能恰好是深度孔洞或台面反射。只从这个连通区域的
        // 中央部分采样，再取 XYZ 中位数；这样显示值与生成抓取目标所用高度一致。
        const int radius=(std::max)(4,(std::min)(25,(std::min)(bw,bh)/5));
        std::vector<Point3> center_points;
        for(const auto& pixel:queue) {
            const int dx=pixel.x-cx,dy=pixel.y-cy;
            if(dx*dx+dy*dy<=radius*radius)
                center_points.push_back(snapshot.cloud[static_cast<size_t>(pixel.y)*width+pixel.x]);
        }
        if(center_points.size()<9) {
            // 中央可能是孔洞。退到同一候选内距离圆心最近的 49 个有效点；
            // 不会借用候选外的台面点，也不会凭一个点估算抓取高度。
            std::vector<std::pair<int,Point3>> nearest;
            nearest.reserve(queue.size());
            for(const auto& pixel:queue) {
                const int dx=pixel.x-cx,dy=pixel.y-cy;
                nearest.emplace_back(dx*dx+dy*dy,
                    snapshot.cloud[static_cast<size_t>(pixel.y)*width+pixel.x]);
            }
            const size_t keep=(std::min)(size_t{49},nearest.size());
            std::partial_sort(nearest.begin(),nearest.begin()+keep,nearest.end(),
                [](const auto& a,const auto& b){return a.first<b.first;});
            for(size_t i=0;i<keep;++i) center_points.push_back(nearest[i].second);
        }
        const auto point=median_surface_point(std::move(center_points));
        result.push_back({cx,cy,min_x,min_y,max_x,max_y,static_cast<unsigned>(pixels),
                          point.value_or(Point3{}),point.has_value(),distance_sum/pixels});
    }
    std::sort(result.begin(),result.end(),[](const DepthCircle&a,const DepthCircle&b){
        if(std::abs(a.center_y-b.center_y)>40) return a.center_y<b.center_y;
        return a.center_x<b.center_x;
    });
    return result;
}

void save_depth_detection(const CameraSnapshot& snapshot, const std::vector<DepthCircle>& circles,
                          int selected_index, const std::filesystem::path& raw_path,
                          const std::filesystem::path& marked_path) {
    const int width = static_cast<int>(snapshot.cloud_width);
    const int height = static_cast<int>(snapshot.cloud_height);
    if (width <= 0 || height <= 0) return;

    // 深度图每个像素都与点云的同一索引对应，绿色标注不会再受普通 2D 图像
    // 亮度、颜色和反射的影响。颜色只用于便于人眼观察，不参与任何识别判断。
    const std::vector<unsigned char> depth_image = make_depth_image(snapshot);
    std::vector<unsigned char> marked = depth_image;
    latest_preview_width = width;
    latest_preview_height = height;
    latest_preview_candidates.clear();

    save_bmp(raw_path, width, height, depth_image);
    for (size_t i = 0; i < circles.size(); ++i) {
        const auto& c = circles[i];
        const int rx = (std::max)(5, (c.max_x - c.min_x + 1) / 2);
        const int ry = (std::max)(5, (c.max_y - c.min_y + 1) / 2);
        Detection d{c.has_point ? c.camera_point : Point3{},
                    static_cast<double>(rx + ry), c.pixels};
        latest_preview_candidates.push_back({static_cast<int>(i + 1), c.center_x, c.center_y,
                                             rx, ry, d, c.has_point});
        draw_circle(marked, width, height, {c.center_x, c.center_y}, rx, ry, 0, 220, 0);
        const int label_scale = 3;
        const int digit_count = static_cast<int>(std::to_wstring(i + 1).size());
        const int label_w = (digit_count * 12 + 2) * label_scale;
        const int label_h = 21 * label_scale;
        const int label_x = std::clamp(c.max_x + 8, 0, (std::max)(0, width - label_w - 2));
        const int label_y = std::clamp(c.center_y - label_h / 2, 0, (std::max)(0, height - label_h - 2));
        fill_rect(marked, width, height, label_x - 3, label_y - 3,
                  label_x + label_w, label_y + label_h, 0, 0, 0);
        draw_number_scaled(marked, width, height, {label_x, label_y},
                           static_cast<int>(i + 1), label_scale, 255, 255, 0);
        if (static_cast<int>(i + 1) == selected_index)
            draw_cross(marked, width, height, {c.center_x, c.center_y}, 18);
    }
    save_bmp(marked_path, width, height, marked);
    // Draw the same pixels directly: Wine's loaded-bitmap StretchBlt path can be black.
    const int stride=(width*3+3)&~3;
    preview_pixels.assign(static_cast<size_t>(stride)*height,0);
    for(int y=0;y<height;++y)
        std::copy_n(marked.data()+static_cast<size_t>(y)*width*3,width*3,
                    preview_pixels.data()+static_cast<size_t>(y)*stride);
    preview_info={};
    preview_info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);
    preview_info.bmiHeader.biWidth=width;
    preview_info.bmiHeader.biHeight=-height;
    preview_info.bmiHeader.biPlanes=1;
    preview_info.bmiHeader.biBitCount=24;
    preview_info.bmiHeader.biCompression=BI_RGB;
}

// 目标选择窗口里显示处理图的区域；按比例居中适配，避免拉伸变形。
const RECT target_image_rect{14, 14, 774, 489};

RECT fit_rect_into(const RECT& area, int width, int height) {
    if (width <= 0 || height <= 0) return area;
    const double scale = (std::min)(static_cast<double>(area.right - area.left) / width,
                                    static_cast<double>(area.bottom - area.top) / height);
    const int fitted_w = (std::max)(1, static_cast<int>(width * scale));
    const int fitted_h = (std::max)(1, static_cast<int>(height * scale));
    const int left = area.left + ((area.right - area.left) - fitted_w) / 2;
    const int top = area.top + ((area.bottom - area.top) - fitted_h) / 2;
    return RECT{left, top, left + fitted_w, top + fitted_h};
}

void open_marked_image_popup(const std::filesystem::path& marked_path) {
    // 备用的“用系统查看器打开原图”入口。主流程已把处理图直接画在目标选择窗口里，
    // 这里只在操作者需要时调用系统默认程序，不再自动弹出。
    const HINSTANCE result = ShellExecuteW(nullptr, L"open", marked_path.c_str(),
                                           nullptr, nullptr, SW_SHOWNORMAL);
    if (reinterpret_cast<INT_PTR>(result) <= 32) {
        log(L"处理图大图弹出失败：" + marked_path.wstring() + L"，ShellExecute 返回=" +
            std::to_wstring(reinterpret_cast<INT_PTR>(result)));
    } else {
        log(L"已用系统查看器打开处理图：" + marked_path.wstring());
    }
}

void load_preview_bitmap(const std::filesystem::path& path) {
    log(L"处理图已加载到界面预览：" + path.wstring());
    InvalidateRect(window_handle, &preview_rect, TRUE);
}

void draw_preview_pixels(HDC hdc,const RECT& area) {
    SetStretchBltMode(hdc,HALFTONE);
    const int lines=StretchDIBits(hdc,area.left,area.top,area.right-area.left,area.bottom-area.top,
        0,0,preview_info.bmiHeader.biWidth,-preview_info.bmiHeader.biHeight,
        preview_pixels.data(),&preview_info,DIB_RGB_COLORS,SRCCOPY);
    if(lines==GDI_ERROR) log(L"处理图绘制失败，错误码="+std::to_wstring(GetLastError()));
}

void paint_preview(HDC hdc) {
    Rectangle(hdc, preview_rect.left, preview_rect.top, preview_rect.right, preview_rect.bottom);
    if (preview_pixels.empty()) {
        DrawTextW(hdc, L"圆心处理图会显示在这里", -1, &preview_rect,
                  DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        return;
    }
    const RECT inner{preview_rect.left+1,preview_rect.top+1,preview_rect.right-1,preview_rect.bottom-1};
    draw_preview_pixels(hdc,inner);
}

// 用一个模态窗口同时呈现处理图和候选序号：左侧是带绿色轮廓、黄色大号编号的
// 处理图，右侧是候选下拉框。处理图直接画在窗口里，不再依赖系统默认图片查看器，
// 保证操作者一定能看清编号。候选只通过此窗口选择，不会因点击图片意外改变目标。
int target_dialog_choice{};
HWND target_dialog_combo{};
LRESULT CALLBACK target_dialog_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if (msg == WM_CREATE) {
        CreateWindowW(L"STATIC", L"请选择要抓取的圆心序号：", WS_CHILD | WS_VISIBLE,
                      790, 18, 276, 36, hwnd, nullptr, nullptr, nullptr);
        target_dialog_combo=CreateWindowW(L"COMBOBOX", L"", WS_CHILD | WS_VISIBLE |
                      CBS_DROPDOWNLIST | WS_VSCROLL, 790, 58, 276, 200, hwnd,
                      reinterpret_cast<HMENU>(1), nullptr, nullptr);
        for (const auto& c:latest_preview_candidates) {
            std::wostringstream text;
            text << L"候选 " << c.index;
            if (c.has_point) text << L"   X=" << std::fixed << std::setprecision(1)
                << c.detection.center.x << L"  Y=" << c.detection.center.y
                << L"  Z=" << c.detection.center.z << L" mm";
            SendMessageW(target_dialog_combo,CB_ADDSTRING,0,
                         reinterpret_cast<LPARAM>(text.str().c_str()));
        }
        SendMessageW(target_dialog_combo,CB_SETCURSEL,0,0);
        CreateWindowW(L"BUTTON", L"确认目标", WS_CHILD | WS_VISIBLE | BS_DEFPUSHBUTTON,
                      790, 306, 130, 32, hwnd, reinterpret_cast<HMENU>(2), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"取消", WS_CHILD | WS_VISIBLE,
                      936, 306, 130, 32, hwnd, reinterpret_cast<HMENU>(3), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"用系统查看器打开原图", WS_CHILD | WS_VISIBLE,
                      790, 348, 276, 30, hwnd, reinterpret_cast<HMENU>(4), nullptr, nullptr);
        CreateWindowW(L"STATIC",
                      L"绿色轮廓=候选圆，黄色大号数字=候选序号。\n"
                      L"如果编号仍看不清，可点上面的按钮用系统查看器打开原尺寸图片。",
                      WS_CHILD | WS_VISIBLE, 14, 496, 760, 44, hwnd, nullptr, nullptr, nullptr);
        apply_ubuntu_font(hwnd);
        return 0;
    }
    if (msg == WM_PAINT) {
        PAINTSTRUCT ps{};
        HDC hdc = BeginPaint(hwnd, &ps);
        Rectangle(hdc, target_image_rect.left, target_image_rect.top,
                  target_image_rect.right, target_image_rect.bottom);
        if (!preview_pixels.empty()) {
            const RECT fitted=fit_rect_into(target_image_rect,preview_info.bmiHeader.biWidth,
                                            -preview_info.bmiHeader.biHeight);
            draw_preview_pixels(hdc,fitted);
        } else {
            RECT area = target_image_rect;
            DrawTextW(hdc, L"本次没有可显示的处理图", -1, &area,
                      DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        }
        EndPaint(hwnd, &ps);
        return 0;
    }
    if (msg == WM_COMMAND && LOWORD(wp) == 2) {
        const int selected=static_cast<int>(SendMessageW(target_dialog_combo,CB_GETCURSEL,0,0));
        target_dialog_choice=selected>=0 ? selected+1 : 0;
        DestroyWindow(hwnd); return 0;
    }
    if (msg == WM_COMMAND && LOWORD(wp) == 3) { DestroyWindow(hwnd); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 4) {
        if (!latest_marked_path.empty()) open_marked_image_popup(latest_marked_path);
        return 0;
    }
    if (msg == WM_CLOSE) { DestroyWindow(hwnd); return 0; }
    if (msg == WM_DESTROY) {
        EnableWindow(window_handle,TRUE);
        SetForegroundWindow(window_handle);
        return 0;
    }
    return DefWindowProcW(hwnd,msg,wp,lp);
}

int choose_target_candidate() {
    if (latest_preview_candidates.empty()) return 0;
    static bool registered=false;
    if (!registered) {
        WNDCLASSW wc{}; wc.lpfnWndProc=target_dialog_proc; wc.hInstance=GetModuleHandleW(nullptr);
        wc.lpszClassName=L"VisualGripTargetChoice"; wc.hCursor=LoadCursor(nullptr,IDC_ARROW);
        wc.hbrBackground=reinterpret_cast<HBRUSH>(COLOR_WINDOW+1);
        RegisterClassW(&wc); registered=true;
    }
    target_dialog_choice=0;
    EnableWindow(window_handle,FALSE);
    // 客户区按处理图大小放大：左侧 760×475 显示处理图，右侧放候选下拉框。
    RECT window_rect{0,0,1080,560};
    AdjustWindowRect(&window_rect,WS_POPUP|WS_CAPTION|WS_SYSMENU,FALSE);
    HWND dialog=CreateWindowExW(WS_EX_DLGMODALFRAME,L"VisualGripTargetChoice",
        L"选择目标圆心（处理图与序号）",
        WS_POPUP|WS_CAPTION|WS_SYSMENU,60,40,
        window_rect.right-window_rect.left,window_rect.bottom-window_rect.top,
        window_handle,nullptr,GetModuleHandleW(nullptr),nullptr);
    ShowWindow(dialog,SW_SHOW); UpdateWindow(dialog);
    SetForegroundWindow(dialog);
    MSG message{};
    while (IsWindow(dialog) && GetMessageW(&message,nullptr,0,0)>0) {
        TranslateMessage(&message); DispatchMessageW(&message);
    }
    return target_dialog_choice;
}

void record_reference_and_choose_target() {
    calculated_target_valid=false;
    // 基准全部来自手动输入，拍照只负责取得待抓目标；此处不连接机械臂读取基准。
    try {
        RobotPose pose{};
        pose.x=number(REF_RX); pose.y=number(REF_RY); pose.z=number(REF_RZ);
        grasp_reference={true,0,{number(REF_CX),number(REF_CY),number(REF_CZ)},pose};
    } catch (...) {
        grasp_reference.valid=false;
        log(L"请完整填写六项手动基准坐标（mm），不能留空或输入非数字。"); return;
    }
    if(latest_preview_candidates.empty()) { log(L"基准已读取，请先拍照识别目标圆心。"); return; }

    const int target_index=choose_target_candidate();
    if (target_index==0) { log(L"未选择目标圆心，已保留基准记录。"); return; }
    const auto& target_candidate=latest_preview_candidates[static_cast<size_t>(target_index-1)];
    if (!target_candidate.has_point) { log(L"选择的目标圆心没有有效点云 XYZ，无法计算抓取位姿。"); return; }
    const Point3 camera_delta{target_candidate.detection.center.x-grasp_reference.camera_center.x,
                              target_candidate.detection.center.y-grasp_reference.camera_center.y,
                              target_candidate.detection.center.z-grasp_reference.camera_center.z};
    const Point3 robot_delta=camera_delta_to_robot_delta(camera_delta);
    calculated_robot_delta=robot_delta;
    calculated_target=grasp_reference.tcp_pose;
    calculated_target.x+=robot_delta.x; calculated_target.y+=robot_delta.y; calculated_target.z+=robot_delta.z;
    calculated_target_valid=true;
    std::wostringstream result;
    result << std::fixed << std::setprecision(2) << L"目标候选 " << target_index
           << L"：相机相对位移 dX=" << camera_delta.x << L" dY=" << camera_delta.y
           << L" dZ=" << camera_delta.z << L" mm；机械臂高度变化=" << robot_delta.z
           << L" mm；计算出的机械臂 2 TCP 为 X="
           << calculated_target.x << L" Y=" << calculated_target.y << L" Z=" << calculated_target.z
           << L"。姿态在执行时锁定为当前真实TCP朝向。可点击“执行相对位移抓取”。";
    log(result.str());
}

void execute_calculated_grasp() {
    if (grasp_running || servo_running || jog_running) return;
    const int motion_robot_index=selected_robot_index();
    if(integration_real && motion_robot_index!=2) {
        log(L"实机视觉抓取当前仅接入机械臂2，请选择机械臂2。机械臂1可使用虚拟抓取、点动和伺服控制。");return;
    }
    if (!calculated_target_valid) { log(L"请先记录基准 TCP 并在弹窗中选择目标圆心。"); return; }
    const int gripper_index = active_gripper_index;
    std::wostringstream target_z_text;
    target_z_text << std::fixed << std::setprecision(2) << calculated_target.z;
    const std::wstring target_description=integration_real?
        L"本次目标 TCP 基座 Z："+target_z_text.str()+L" mm（已按相机深度反向换算）。\n":
        L"虚拟机械臂"+std::to_wstring(motion_robot_index)+L"：从当前虚拟TCP叠加视觉相对位移。\n";
    const std::wstring prompt=L"请先将 TCP 手动调整为垂直台面。确认工作台上方是基座 +Z 方向。\n\n"
        L"本次夹爪：" + gripper_label(gripper_index) + L"\n"
        + target_description +
        L"执行：先开爪 → 上升100 mm → 平移至目标正上方 → 下降至目标 → 到位停顿1秒 → 夹爪关。\n"
        L"全过程锁定起动时的实际TCP姿态。确认执行吗？";
    if (MessageBoxW(window_handle,prompt.c_str(),L"执行视觉相对抓取",MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)!=IDYES) return;
    try {
        const auto ip=selected_robot_ip(); const auto target=calculated_target;
        const auto relative_delta=calculated_robot_delta;
        const double speed=number(SPEED),acceleration=number(ACC);
        if(!std::isfinite(speed)||!std::isfinite(acceleration)||speed<=0||acceleration<=0)
            throw std::runtime_error("Speed and acceleration must be finite and positive");
        prepare_robot2_grasp();
        grasp_running=true;
        // 运行中关闭会改动设备/基准的控件，保留独立停止按钮，防止重连改变当前会话。
        for(int id=1001;id<=1043;++id) if(id!=1012) EnableWindow(GetDlgItem(window_handle,id),FALSE);
        for(const auto& input:inputs) EnableWindow(input.second,FALSE);
        // 抓取过程中禁止切换夹爪：本次运动已按确认时的夹爪编号执行。
        if(gripper_selector) EnableWindow(gripper_selector,FALSE);
        grasp_worker=std::thread([ip,target,relative_delta,speed,acceleration,gripper_index,motion_robot_index] {
            std::string message; bool ok=false;
            try {
                ok=integration_real?
                    move_robot2_and_close_gripper(ip,target,speed,acceleration,gripper_index,message):
                    integration_relative_grasp(relative_delta.x,relative_delta.y,relative_delta.z,
                                               speed,acceleration,gripper_index,message,motion_robot_index-1);
            }
            catch(const std::exception& e) { message=e.what(); std::string ignored; stop_robot_motion(ip,robot_serial(motion_robot_index),ignored); }
            auto result=new std::wstring((ok?L"抓取流程完成：":L"抓取流程结束：")+widen(message));
            if(!PostMessageW(window_handle,grasp_done_message,0,reinterpret_cast<LPARAM>(result))) delete result;
        });
        log(L"已启动：开爪、抬升100 mm、水平移动、下降、停顿1秒、" +
            gripper_label(gripper_index) + L"关。停止将取消后续步骤。");
    } catch(const std::exception& e) {
        grasp_running=false;
        for(int id=1001;id<=1043;++id) EnableWindow(GetDlgItem(window_handle,id),TRUE);
        for(const auto& input:inputs) EnableWindow(input.second,TRUE);
        if(gripper_selector) EnableWindow(gripper_selector,TRUE);
        log(L"无法启动："+widen(e.what()));
    }
}

// 从上次停住的那一段继续：复用原计划的抬升高度、路径和锁定姿态，不会重新规划。
void resume_grasp() {
    if (grasp_running || servo_running || jog_running) return;
    if(!integration_real) {log(L"虚拟模式停止后计划已丢弃，请重新点击执行相对位移抓取。");return;}
    if(selected_robot_index()!=2) {log(L"实机续跑当前仅接入机械臂2，请选择机械臂2。");return;}
    if (!robot2_has_resumable_plan()) {
        log(L"没有可继续的运动：上一次抓取已经完成，或还没有执行过抓取。");
        return;
    }
    const std::wstring prompt=L"将从上次停住的那一段继续运动，直到夹爪动作完成。\n\n"
        L"抬升高度、路径与姿态沿用上次确认的计划，夹爪按上次确认的编号执行。\n"
        L"确认继续吗？";
    if (MessageBoxW(window_handle,prompt.c_str(),L"继续上次运动",
                    MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)!=IDYES) return;
    const auto ip=narrow(value(ROBOT2));
    prepare_robot2_grasp();
    grasp_running=true;
    for(int id=1001;id<=1043;++id) if(id!=1012) EnableWindow(GetDlgItem(window_handle,id),FALSE);
    for(const auto& input:inputs) EnableWindow(input.second,FALSE);
    if(gripper_selector) EnableWindow(gripper_selector,FALSE);
    grasp_worker=std::thread([ip] {
        std::string message; bool ok=false;
        try { ok=resume_robot2_grasp(message); }
        catch(const std::exception& e) { message=e.what(); std::string ignored; stop_robot2_motion(ip,ignored); }
        auto result=new std::wstring((ok?L"续跑完成：":L"续跑结束：")+widen(message));
        if(!PostMessageW(window_handle,grasp_done_message,0,reinterpret_cast<LPARAM>(result))) delete result;
    });
    log(L"已请求从上次停住的位置继续运动。");
}

void begin_jog(int command_id,HWND button) {
    if (grasp_running || servo_running || jog_running) return;
    const bool joint_space=command_id>=1032;
    const int offset=command_id-(joint_space?1032:1020);
    const int axis=offset/2;
    const int direction=(offset%2)==0 ? 1 : -1;
    double linear_velocity=8.0,angular_velocity=2.0,joint_velocity=5.0;
    try { linear_velocity=number(POS_STEP); angular_velocity=number(ROT_STEP); joint_velocity=number(JOINT_STEP); }
    catch (...) { log(L"连续点动速度输入无效。"); return; }
    const double velocity=joint_space?joint_velocity:(axis<3 ? linear_velocity : angular_velocity);
    if(!std::isfinite(velocity)||velocity<=0||velocity>100) { log(L"点动速度必须为 (0,100]% 。"); return; }
    jog_robot_index=selected_robot_index();
    const auto ip=selected_robot_ip(),serial=robot_serial(jog_robot_index);
    jog_running=true; jog_held.store(true); held_jog_button=button;
    SetFocus(button); SetCapture(button); SendMessageW(button,BM_SETSTATE,TRUE,0);
    // 只冻结会改变本次身份/控制流程的控件，按住的按钮仍须接收松开和丢失捕获消息。
    for(int id=1001;id<=1013;++id) if(id!=1012) EnableWindow(GetDlgItem(window_handle,id),FALSE);
    for(const auto& input:inputs) EnableWindow(input.second,FALSE);
    if(gripper_selector) EnableWindow(gripper_selector,FALSE);
    SetTimer(window_handle,2,50,nullptr);
    log(L"机械臂 "+std::to_wstring(jog_robot_index)+L" 点动准备中：保持按住；松开即取消。");
    jog_worker=std::thread([ip,serial,axis,direction,velocity,joint_space] {
        std::string message;
        try { run_robot_jog(ip,serial,axis,direction,velocity,jog_held,message,joint_space); }
        catch(const std::exception& e) { message=e.what(); }
        auto result=new std::wstring(L"机械臂 "+std::to_wstring(jog_robot_index)+L" 点动："+widen(message));
        if(!PostMessageW(window_handle,jog_done_message,0,reinterpret_cast<LPARAM>(result))) delete result;
    });
}

void end_jog() {
    // 此处不能调用会等待控制器会话锁的 SDK 方法，否则松开事件本身也会卡住。
    // 后台线程观察到 false 后走唯一停止路径；准备尚未完成时直接取消，不起动。
    jog_held.store(false);
    if(held_jog_button) SendMessageW(held_jog_button,BM_SETSTATE,FALSE,0);
    if(held_jog_button && GetCapture()==held_jog_button) ReleaseCapture();
}

LRESULT CALLBACK jog_button_proc(HWND hwnd,UINT msg,WPARAM wp,LPARAM lp) {
    const int command_id=static_cast<int>(GetWindowLongPtrW(hwnd,GWLP_USERDATA));
    if(msg==WM_LBUTTONDOWN) {
        begin_jog(command_id,hwnd);
        // 自己管理捕获与按住状态，不再让默认按钮过程第二次接管鼠标捕获。
        return 0;
    } else if(msg==WM_LBUTTONUP) {
        end_jog(); return 0;
    } else if(msg==WM_CAPTURECHANGED||msg==WM_CANCELMODE||msg==WM_KILLFOCUS||msg==WM_DESTROY) {
        if(hwnd==held_jog_button) end_jog();
    }
    return CallWindowProcW(original_button_proc,hwnd,msg,wp,lp);
}

void stop_selected_robot() {
    // 停止按钮不弹出二次确认，以便出现方向、速度或现场状态异常时能立即送出停止请求。
    if(jog_running) {
        end_jog(); log(L"已取消点动意图，后台正在发送停止请求。"); return;
    }
    if(servo_running) {
        servo_allowed.store(false);
        log(L"已请求取消伺服控制权申请；未启动任何点动或抓取轨迹。"); return;
    }
    std::string message;
    const int index=selected_robot_index();
    const bool ok=stop_robot_motion(selected_robot_ip(),robot_serial(index),message);
    log(L"机械臂 "+std::to_wstring(index)+(ok?L" 停止请求：":L" 停止失败：")+widen(message));
}

int selected_robot_index() {
    return SendMessageW(robot_selector,CB_GETCURSEL,0,0)==0?1:2;
}

std::string selected_robot_ip() {
    return narrow(value(selected_robot_index()==1?ROBOT1:ROBOT2));
}

void inspect_robot() {
    const auto ip = selected_robot_ip();
    // 按钮读取后台最新快照，不与实时采样争抢 SDK 锁，也不会卡住鼠标松开消息。
    TelemetrySlot slot;
    { std::lock_guard<std::mutex> guard(telemetry_mutex); slot=telemetry[selected_robot_index()-1]; }
    const auto& info=slot.pose;
    if (!info.connected || slot.ip!=ip) {
        log(L"控制器信息暂不可用，地址 " + widen(ip) + L"：" + widen(info.error));
        return;
    }
    std::wostringstream s;
    s << L"控制器 " << widen(ip) << L"："
      << widen(info.model) << L" / " << widen(info.controller_version)
      << L"；序列号 " << widen(info.serial)
      << L"；API " << widen(info.library_version)
      << L"；状态码 " << info.state;
    log(s.str());
}

void inspect_robot_pose() {
    const int index = static_cast<int>(SendMessageW(robot_selector, CB_GETCURSEL, 0, 0));
    const auto ip = selected_robot_ip();
    TelemetrySlot slot;
    { std::lock_guard<std::mutex> guard(telemetry_mutex); slot=telemetry[selected_robot_index()-1]; }
    const auto& pose=slot.pose;
    if (!pose.connected || !pose.pose_available || slot.ip!=ip) {
        log(L"机械臂实时 TCP 位姿读取失败，尝试地址 " + widen(ip) + L"：" + widen(pose.error));
        return;
    }
    std::wostringstream s;
    s << std::fixed << std::setprecision(2)
      << L"机械臂 " << (index + 1) << L" 基坐标 TCP：X=" << pose.x
      << L" Y=" << pose.y << L" Z=" << pose.z
      << L" Rx=" << pose.rx << L" Ry=" << pose.ry << L" Rz=" << pose.rz
      << L"；当前工具/TCP=" << widen(pose.active_tool)
      << L"；状态码 " << pose.state;
    const double age=std::chrono::duration<double>(std::chrono::steady_clock::now()-slot.updated).count();
    s << L"；采样距今 " << age << L" 秒";
    if (pose.torque_available && age+pose.torque_age_seconds<1.5) {
        s << L"\r\n关节力矩 Nm：J1=" << pose.joint_torque[0]
          << L" J2=" << pose.joint_torque[1] << L" J3=" << pose.joint_torque[2]
          << L" J4=" << pose.joint_torque[3] << L" J5=" << pose.joint_torque[4]
          << L" J6=" << pose.joint_torque[5];
    } else {
        s << L"\r\n关节力矩：暂无监控数据，保持连接后再读取一次。";
    }
    log(s.str());
}

std::wstring format_robot_realtime(const TelemetrySlot& slot,int index) {
    const auto& pose=slot.pose;
    std::wostringstream s;
    s << L"机械臂 " << index << (selected_robot_index()==index?L"【当前操作】":L"")
      << L"  IP=" << widen(slot.ip);
    if (!pose.connected) {
        s << L"\r\n" << (pose.busy?L"设备忙，等待本次操作结束":L"未连接 / 正在连接：") << widen(pose.error);
        return s.str();
    }
    const double age=std::chrono::duration<double>(std::chrono::steady_clock::now()-slot.updated).count();
    s << L"  状态=" << widen(pose.state_name) << L"(" << pose.state << L")"
      << L"\r\n模式=" << widen(pose.mode_name) << L"  控制权=" << widen(pose.authority_name)
      << L"  安全=" << widen(pose.safety_name) << L"\r\n";
    // 超过 1 秒或设备忙时明确显示年龄，不能将旧坐标伪装成刚采集的实时坐标。
    if(pose.busy || age>1.0) s << L"[上次数据 " << std::fixed << std::setprecision(1) << age << L" 秒前] ";
    s << std::fixed << std::setprecision(2);
    if(pose.pose_available) s
      << L"基坐标 TCP(mm/°)  X=" << pose.x
      << L"  Y=" << pose.y << L"  Z=" << pose.z
      << L"\r\nRx=" << pose.rx << L"  Ry=" << pose.ry << L"  Rz=" << pose.rz
      << L"  TCP=" << widen(pose.active_tool);
    else s << L"基坐标 TCP：暂无数据\r\n姿态：暂无数据";
    if(pose.joint_angles_available) {
        s << L"\r\n关节角 °   ";
        for(int i=0;i<6;++i) s << L"J" << i+1 << L"=" << pose.joint_angles[i] << L"  ";
    } else s << L"\r\n关节角：暂无数据";
    if (pose.torque_available && age+pose.torque_age_seconds<1.5) {
        s << L"\r\n关节力矩 Nm  J1=" << pose.joint_torque[0]
          << L"  J2=" << pose.joint_torque[1]
          << L"  J3=" << pose.joint_torque[2]
          << L"  J4=" << pose.joint_torque[3]
          << L"  J5=" << pose.joint_torque[4]
          << L"  J6=" << pose.joint_torque[5];
    } else {
        s << L"\r\n关节力矩 Nm：等待新监控数据（未用 0 代替缺失数据）";
    }
    return s.str();
}

void refresh_realtime_display() {
    // 窗口线程只负责提交 IP 与画缓存；所有 SDK 调用在两条独立采样线程里完成。
    TelemetrySlot slots[2];
    {
        std::lock_guard<std::mutex> guard(telemetry_mutex);
        telemetry_ips[0]=narrow(value(ROBOT1)); telemetry_ips[1]=narrow(value(ROBOT2));
        slots[0]=telemetry[0]; slots[1]=telemetry[1];
    }
    for(int i=0;i<2;++i) if(realtime_status_handles[i])
        SetWindowTextW(realtime_status_handles[i],format_robot_realtime(slots[i],i+1).c_str());
}

void capture_and_detect() {
    if(grasp_running || jog_running || servo_running) {log(L"请先停止机械臂并等待操作结束，再采集静止场景。");return;}
    // 每次拍照废弃上一帧的目标，防止采集失败后继续执行旧目标。
    calculated_target_valid=false;
    latest_preview_candidates.clear();
    try {
        double depth_height = 5.0;
        try { depth_height = (std::max)(1.0, number(DEPTH_HEIGHT)); }
        catch (...) { depth_height = 5.0; }
        log(L"正在调用 Mech-Eye 相机采集点云，并按深度变化识别圆形候选……");
        SetCursor(LoadCursor(nullptr, IDC_WAIT));
        const auto snapshot = capture_camera(narrow(value(CAMERA)), true);
        SetCursor(LoadCursor(nullptr, IDC_ARROW));
        if (!snapshot.connected) {
            log(L"相机连接不可用：" + widen(snapshot.error));
            return;
        }

        log(L"相机：" + widen(snapshot.model) + L"；序列号 " +
            widen(snapshot.serial) + L"；固件 " + widen(snapshot.firmware));
        size_t valid_points = 0;
        for (const auto& p : snapshot.cloud) if (is_valid_point(p)) ++valid_points;
        log(L"本次图片尺寸：" + std::to_wstring(snapshot.image_width) + L" × " +
            std::to_wstring(snapshot.image_height) + L"；点云尺寸：" +
            std::to_wstring(snapshot.cloud_width) + L" × " +
            std::to_wstring(snapshot.cloud_height) + L"；有效 3D 点数：" +
            std::to_wstring(valid_points));

        const auto circles = detect_depth_circles(snapshot, depth_height);
        const auto dir = output_dir();
        const auto raw_path = dir / "latest_depth_map.bmp";
        const auto marked_path = dir / "latest_depth_detected_center.bmp";
        latest_marked_path = marked_path;
        if (circles.empty()) {
            save_depth_detection(snapshot, circles, 0, raw_path, marked_path);
            load_preview_bitmap(marked_path);
            log(L"没有在深度图中找到离开工作台面且近似圆形的候选。已输出深度图：" +
                raw_path.wstring());
            MessageBoxW(window_handle,
                        (L"本次没有识别到圆形候选。\n\n深度图：" + raw_path.wstring()).c_str(),
                        L"未找到候选", MB_ICONINFORMATION);
            return;
        }
        // 目标由拍照完成后的候选列表选择，主界面不再保留目标序号输入框。
        // 处理图会直接画在随后弹出的目标选择窗口里，并同步到右侧预览。
        save_depth_detection(snapshot, circles, 0, raw_path, marked_path);
        load_preview_bitmap(marked_path);

        log(L"共识别到深度圆形候选：" + std::to_wstring(circles.size()) +
            L" 个。绿色轮廓和黄色大号编号会显示在处理图中。");
        for (size_t i=0;i<latest_preview_candidates.size();++i) {
            const auto& object=latest_preview_candidates[i];
            std::wostringstream row;
            row << std::fixed << std::setprecision(2)
                << L"候选 " << (i+1) << L"：深度图圆心 u=" << object.image_x
                << L" v=" << object.image_y;
            if (object.has_point) row << L"；相机坐标 X=" << object.detection.center.x
                << L" Y=" << object.detection.center.y << L" Z=" << object.detection.center.z;
            else row << L"；圆心处没有有效点云坐标";
            log(row.str());
        }

        log(L"原始深度图：" + raw_path.wstring());
        log(L"深度圆心处理图：" + marked_path.wstring());
        record_reference_and_choose_target();
    } catch (const std::exception& e) {
        SetCursor(LoadCursor(nullptr, IDC_ARROW));
        MessageBoxW(window_handle, widen(e.what()).c_str(), L"相机识别错误", MB_ICONERROR);
    }
}

void inspect_camera(bool capture) {
    if (capture) {
        capture_and_detect();
        return;
    }
    const auto snapshot = capture_camera(narrow(value(CAMERA)), false);
    if (!snapshot.connected) {
        log(L"相机连接不可用：" + widen(snapshot.error));
        return;
    }
    log(L"相机：" + widen(snapshot.model) + L"；序列号 " +
        widen(snapshot.serial) + L"；固件 " + widen(snapshot.firmware));
}

void switch_do4(bool on) {
    const auto ip = narrow(value(ROBOT2));
    // 夹爪都装在机械臂 2，只驱动当前在下拉框里选中的那一个控制口。
    const int gripper_index = active_gripper_index;
    const std::wstring action = on ? L"打开夹爪" : L"关闭夹爪";
    const std::wstring prompt = L"当前夹爪：" + gripper_label(gripper_index) +
        L"\n控制口：" + gripper_port_label(gripper_index) +
        L"\n\n确认对机械臂 2（" + value(ROBOT2) + L"）执行“" + action +
        L"”吗？程序将请求控制权，请准备在控制器/示教器上确认交接。";
    if (integration_real && MessageBoxW(window_handle, prompt.c_str(), L"实机 IO 操作确认",
                    MB_YESNO | MB_DEFBUTTON2 | MB_ICONWARNING) != IDYES) return;
    std::string error;
    if (set_gripper_output(ip, gripper_index, on, error)) {
        log(L"机械臂 2 · " + gripper_label(gripper_index) + L"：" + widen(error));
    } else {
        log(L"夹爪指令失败：" + widen(error));
    }
}

void set_selected_servo(bool on) {
    if (servo_running || grasp_running || jog_running) {
        log(L"已有控制器操作正在执行，请等待当前操作结束。");
        return;
    }
    const int robot_index=selected_robot_index();
    const int field = robot_index == 1 ? ROBOT1 : ROBOT2;
    const auto ip = narrow(value(field));
    const auto serial=robot_serial(robot_index);
    const std::wstring prompt = L"确认申请机械臂 " + std::to_wstring(robot_index) +
        L"（" + value(field) + L"）的控制权并打开伺服吗？\n\n"
        L"请先确认人员已离开机械臂工作范围、急停可用，并准备在示教器上处理控制权交接请求。"
        L"本操作不会发送运动轨迹。";
    if (on && MessageBoxW(window_handle, prompt.c_str(), L"打开机械臂伺服",
                    MB_YESNO | MB_DEFBUTTON2 | MB_ICONWARNING) != IDYES) return;
    servo_running=true;
    servo_allowed.store(true);
    // 等待控制器交接时，暂时禁止其他读取/运动/IO 控件抢用同一会话；
    // “立即停止运动”始终保留。IP 输入也锁定，避免后台申请与界面地址不一致。
    for(int id=1001;id<=1043;++id) if(id!=1012) EnableWindow(GetDlgItem(window_handle,id),FALSE);
    for(const auto& input:inputs) EnableWindow(input.second,FALSE);
    if(gripper_selector) EnableWindow(gripper_selector,FALSE);
    log(L"机械臂 " + std::to_wstring(robot_index) + (on?L" 正在打开伺服 / 申请控制权。":L" 正在关闭伺服。"));
    // 后台线程只调用设备层，不直接修改窗口控件；最终结果交给 UI 线程显示。
    servo_worker=std::thread([ip,serial,robot_index,on] {
        std::string message;
        bool ok=false;
        try { ok=on?enable_robot_servo(ip,serial,message,&servo_allowed):disable_robot_servo(ip,serial,message,&servo_allowed); }
        catch(const std::exception& e) { message=e.what(); }
        const auto prefix=L"机械臂 " + std::to_wstring(robot_index) +
            (on?L" 打开伺服":L" 关闭伺服")+(ok?L"成功：":L"失败：");
        auto result=new std::wstring(prefix+widen(message));
        if(!PostMessageW(window_handle,servo_done_message,0,reinterpret_cast<LPARAM>(result))) delete result;
    });
}

LRESULT CALLBACK wndproc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if(msg==jog_done_message) {
        if(jog_worker.joinable()) jog_worker.join();
        end_jog(); jog_running=false; held_jog_button=nullptr;
        KillTimer(hwnd,2);
        std::unique_ptr<std::wstring> result(reinterpret_cast<std::wstring*>(lp)); log(*result);
        for(int id=1001;id<=1043;++id) EnableWindow(GetDlgItem(hwnd,id),TRUE);
        for(const auto& input:inputs) EnableWindow(input.second,TRUE);
        if(gripper_selector) EnableWindow(gripper_selector,TRUE);
        sync_robot_controls();
        return 0;
    }
    if(msg==servo_done_message) {
        if(servo_worker.joinable()) servo_worker.join();
        servo_running=false;
        std::unique_ptr<std::wstring> result(reinterpret_cast<std::wstring*>(lp));
        log(*result);
        for(int id=1001;id<=1043;++id) EnableWindow(GetDlgItem(hwnd,id),TRUE);
        for(const auto& input:inputs) EnableWindow(input.second,TRUE);
        if(gripper_selector) EnableWindow(gripper_selector,TRUE);
        sync_robot_controls();
        // 下一次窗口定时器刷新真实 TCP 与状态；这里只展示申请结果。
        return 0;
    }
    if(msg==grasp_done_message) {
        if(grasp_worker.joinable()) grasp_worker.join();
        grasp_running=false;
        std::unique_ptr<std::wstring> result(reinterpret_cast<std::wstring*>(lp));
        log(*result);
        for(int id=1001;id<=1043;++id) EnableWindow(GetDlgItem(hwnd,id),TRUE);
        for(const auto& input:inputs) EnableWindow(input.second,TRUE);
        if(gripper_selector) EnableWindow(gripper_selector,TRUE);
        sync_robot_controls();
        return 0;
    }
    if(msg==WM_ACTIVATEAPP && !wp) { end_jog(); }
    if(msg==WM_CLOSE && jog_running) {
        end_jog(); log(L"已松开点动，等待停止处理完成后可关闭窗口。"); return 0;
    }
    if(msg==WM_CLOSE && servo_running) {
        servo_allowed.store(false);
        log(L"已取消控制权等待，请待设备调用返回后关闭窗口。");
        return 0;
    }
    if(msg==WM_CLOSE && grasp_running) {
        stop_selected_robot(); log(L"已请求停止，等待后台流程结束后再关闭窗口。"); return 0;
    }
    if (msg == WM_CREATE) {
        window_handle = hwnd;
        CreateWindowW(L"BUTTON",L"实时运行（取消勾选：RViz虚拟运行）",WS_CHILD|WS_VISIBLE|BS_AUTOCHECKBOX,
            696,94,320,18,hwnd,reinterpret_cast<HMENU>(1090),nullptr,nullptr);
        SetWindowTextW(hwnd,L"VisualGrip + ROS · 虚拟运行（不发送实机指令）");
        add_field(DEPTH_HEIGHT, L"最小深度变化 mm", L"5", 0, 1);
        add_field(H, L"抬升高度 mm（固定）", L"100", 0, 2);
        SendMessageW(inputs.at(H),EM_SETREADONLY,TRUE,0);
        add_field(SPEED, L"速度 mm/s", L"30", 0, 3);
        add_field(ACC, L"加速度 mm/s²", L"30", 0, 4);
        add_field(ROBOT1, L"机械臂 1 IP", L"192.168.137.101", 1, 0);
        add_field(ROBOT2, L"机械臂 2 IP", L"192.168.137.102", 1, 1);
        // 已通过 Mech-Eye SDK 核对序列号 KEM0724CB413C067，当前相机地址为 .52。
        // 保留可编辑输入框，现场设备再次改 IP 时仍可直接调整。
        add_field(CAMERA, L"相机 IP", L"192.168.137.52", 1, 2);
        // 默认基准来自现场已确认的一组“相机圆心坐标 -> 机械臂 2 TCP 坐标”。
        // 后续重新标定时仍可在界面里直接覆盖这些数值。
        add_field(REF_CX,L"初始圆心 X mm",L"-84.17",0,8);
        add_field(REF_CY,L"初始圆心 Y mm",L"32.14",0,9);
        add_field(REF_CZ,L"初始圆心 Z mm",L"955.33",0,10);
        add_field(REF_RX,L"对应 TCP X mm",L"-445.8",1,8);
        add_field(REF_RY,L"对应 TCP Y mm",L"214.43",1,9);
        add_field(REF_RZ,L"对应 TCP Z mm",L"401.54",1,10);

        // 夹爪选择：两个夹爪都装在机械臂 2，区别只在控制口。切换时自动把上面
        // 6 个标定框换成对应夹爪的初始位置，两套初始位置互不覆盖，界面其余部分
        // 与原来的程序保持一致。
        CreateWindowW(L"STATIC", L"夹爪/初始位置", WS_CHILD | WS_VISIBLE,
                      16, 16 + 5 * 32 + 4, 152, 22, hwnd, nullptr, nullptr, nullptr);
        gripper_selector = CreateWindowW(L"COMBOBOX", L"",
            WS_CHILD | WS_VISIBLE | CBS_DROPDOWNLIST | WS_VSCROLL,
            170, 16 + 5 * 32, 180, 200, hwnd,
            reinterpret_cast<HMENU>(static_cast<INT_PTR>(GRIPPER_SELECT)), nullptr, nullptr);
        SendMessageW(gripper_selector, CB_ADDSTRING, 0,
                     reinterpret_cast<LPARAM>(L"夹爪1 · 法兰DO4"));
        SendMessageW(gripper_selector, CB_ADDSTRING, 0,
                     reinterpret_cast<LPARAM>(L"夹爪2 · 控制口DO2"));
        SendMessageW(gripper_selector, CB_SETCURSEL, 0, 0);
        active_gripper_index = GRIPPER_FLANGE_DO4;
        load_reference_fields(active_gripper_index);

        CreateWindowW(L"STATIC",L"手动基准：左侧为相机坐标，右侧为实机机械臂2基座坐标。\n虚拟抓取使用所选臂当前TCP与视觉相对位移；切换夹爪保留各自基准。",
            WS_CHILD|WS_VISIBLE,16,384,660,48,hwnd,nullptr,nullptr,nullptr);

        // 连续点动直接调用斗山 Jog 接口：按住按钮持续运动，松开按钮立即停止。
        // 位置轴和姿态轴速度分开设置，方便现场把旋转速度调得更小。
        add_field(POS_STEP,L"平移点动速度 %",L"8",0,13);
        add_field(ROT_STEP,L"旋转点动速度 %",L"2",1,13);
        add_field(JOINT_STEP,L"关节点动速度 %",L"5",0,14);
        jog_title_handle=CreateWindowW(L"STATIC",L"",WS_CHILD|WS_VISIBLE,
            16,500,330,18,hwnd,nullptr,nullptr,nullptr);
        const int jog_y0=522, jog_w=44, jog_h=28, jog_gap=8;
        const wchar_t* names[12]{L"X+",L"X-",L"Y+",L"Y-",L"Z+",L"Z-",
                                 L"Rx+",L"Rx-",L"Ry+",L"Ry-",L"Rz+",L"Rz-"};
        for(int i=0;i<12;++i) {
            const int col=i%6,row=i/6;
            HWND button=CreateWindowW(L"BUTTON", names[i], WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                                      16+col*(jog_w+jog_gap), jog_y0+row*(jog_h+6), jog_w, jog_h,
                                      hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(1020+i)), nullptr, nullptr);
            SetWindowLongPtrW(button,GWLP_USERDATA,1020+i);
            WNDPROC old_proc=reinterpret_cast<WNDPROC>(
                SetWindowLongPtrW(button,GWLP_WNDPROC,reinterpret_cast<LONG_PTR>(jog_button_proc)));
            if(!original_button_proc) original_button_proc=old_proc;
        }
        CreateWindowW(L"STATIC",L"关节点动（J1～J6，松开停止）",
            WS_CHILD|WS_VISIBLE,356,500,320,18,hwnd,nullptr,nullptr,nullptr);
        const wchar_t* joint_names[12]{L"J1+",L"J1-",L"J2+",L"J2-",L"J3+",L"J3-",
                                       L"J4+",L"J4-",L"J5+",L"J5-",L"J6+",L"J6-"};
        for(int i=0;i<12;++i) {
            const int col=i%6,row=i/6;
            HWND button=CreateWindowW(L"BUTTON",joint_names[i],WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON,
                                      356+col*(jog_w+jog_gap),jog_y0+row*(jog_h+6),jog_w,jog_h,
                                      hwnd,reinterpret_cast<HMENU>(static_cast<INT_PTR>(1032+i)),nullptr,nullptr);
            SetWindowLongPtrW(button,GWLP_USERDATA,1032+i);
            SetWindowLongPtrW(button,GWLP_WNDPROC,reinterpret_cast<LONG_PTR>(jog_button_proc));
        }
        for(int i=0;i<2;++i) realtime_status_handles[i]=CreateWindowExW(WS_EX_CLIENTEDGE,L"STATIC",
            L"设备实时状态：等待连接",WS_CHILD|WS_VISIBLE|SS_LEFT,
            16,600+i*132,660,126,hwnd,nullptr,nullptr,nullptr);
        SetTimer(hwnd,1,250,nullptr);

        CreateWindowW(L"BUTTON", L"相机拍照/深度图识别圆心",
                      WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                      696, 16, 320, 36, hwnd, reinterpret_cast<HMENU>(1006), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"读取相机信息",
                      WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                      696, 62, 150, 32, hwnd, reinterpret_cast<HMENU>(1005), nullptr, nullptr);

        robot_selector = CreateWindowW(L"COMBOBOX", L"",
            WS_CHILD | WS_VISIBLE | CBS_DROPDOWNLIST,
            696, 112, 320, 200, hwnd, reinterpret_cast<HMENU>(1004), nullptr, nullptr);
        SendMessageW(robot_selector, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(L"机械臂 1"));
        SendMessageW(robot_selector, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(L"机械臂 2"));
        SendMessageW(robot_selector, CB_SETCURSEL, 1, 0);
        CreateWindowW(L"BUTTON", L"读取控制器信息",
                      WS_CHILD | WS_VISIBLE, 696, 150, 150, 32,
                      hwnd, reinterpret_cast<HMENU>(1001), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"读取实时 TCP 位姿",
                      WS_CHILD | WS_VISIBLE, 866, 150, 150, 32,
                      hwnd, reinterpret_cast<HMENU>(1009), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"打开伺服",
                      WS_CHILD | WS_VISIBLE, 696, 192, 150, 32,
                      hwnd, reinterpret_cast<HMENU>(1007), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"关闭伺服",
                      WS_CHILD | WS_VISIBLE, 866, 192, 150, 32,
                      hwnd, reinterpret_cast<HMENU>(1008), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"夹爪开（机械臂 2）",
                      WS_CHILD | WS_VISIBLE, 696, 234, 150, 32,
                      hwnd, reinterpret_cast<HMENU>(1002), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"夹爪关（机械臂 2）",
                      WS_CHILD | WS_VISIBLE, 866, 234, 150, 32,
                      hwnd, reinterpret_cast<HMENU>(1003), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"应用手动基准 / 重选目标",
                      WS_CHILD | WS_VISIBLE, 696, 276, 320, 32,
                      hwnd, reinterpret_cast<HMENU>(1010), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"执行相对位移抓取（机械臂 2）",
                      WS_CHILD | WS_VISIBLE, 696, 318, 320, 32,
                      hwnd, reinterpret_cast<HMENU>(1011), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"立即停止运动",
                      WS_CHILD | WS_VISIBLE, 696, 360, 156, 32,
                      hwnd, reinterpret_cast<HMENU>(1012), nullptr, nullptr);
        CreateWindowW(L"BUTTON", L"继续上次运动",
                      WS_CHILD | WS_VISIBLE, 860, 360, 156, 32,
                      hwnd, reinterpret_cast<HMENU>(1013), nullptr, nullptr);
        CreateWindowW(L"STATIC",
                      L"运动模式：视觉引导抓取 / TCP 末端垂直工作台面\n"
                      L"停止后可用“继续上次运动”从停住的那一段续跑，锁定起动时TCP姿态。",
                      WS_CHILD | WS_VISIBLE, 696, 402, 320, 50,
                      hwnd, reinterpret_cast<HMENU>(1014), nullptr, nullptr);
        CreateWindowW(L"STATIC", L"处理图预览", WS_CHILD | WS_VISIBLE,
                      696, 456, 320, 18, hwnd, nullptr, nullptr, nullptr);

        output_handle = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT",
            L"已载入默认手动基准。左侧“夹爪/初始位置”可切换夹爪1（法兰DO4）与夹爪2（控制口DO2），两套初始位置分别保留。\r\n",
            WS_CHILD | WS_VISIBLE | ES_MULTILINE | ES_READONLY | WS_VSCROLL,
            16, 876, 1000, 112, hwnd, nullptr, nullptr, nullptr);
        apply_ubuntu_font(hwnd);
        SendMessageW(hwnd,WM_COMMAND,MAKEWPARAM(1004,CBN_SELCHANGE),0);
        sync_robot_controls();
        start_telemetry();
        return 0;
    }
    if (msg == WM_PAINT) {
        PAINTSTRUCT ps{};
        HDC hdc = BeginPaint(hwnd, &ps);
        paint_preview(hdc);
        EndPaint(hwnd, &ps);
        return 0;
    }
    if (msg == WM_TIMER && wp == 1) { refresh_realtime_display(); return 0; }
    if (msg == WM_TIMER && wp == 2) {
        // 捕获/松开消息之外再检查真实鼠标键和前台窗口，防止丢消息后持续点动。
        if(!(GetAsyncKeyState(VK_LBUTTON)&0x8000) || GetCapture()!=held_jog_button ||
           GetForegroundWindow()!=hwnd) end_jog();
        return 0;
    }
    if(msg==WM_COMMAND && LOWORD(wp)==1004 && HIWORD(wp)==CBN_SELCHANGE) {
        if(!integration_real && !jog_running && !grasp_running && !servo_running) {
            // 虚拟模型：机械臂1为right夹爪，机械臂2为left夹爪。
            save_reference_fields(active_gripper_index);
            active_gripper_index=selected_robot_index();
            SendMessageW(gripper_selector,CB_SETCURSEL,active_gripper_index-1,0);
            load_reference_fields(active_gripper_index);calculated_target_valid=false;
        }
        end_jog(); sync_robot_controls(); refresh_realtime_display(); return 0;
    }
    if(msg==WM_COMMAND && LOWORD(wp)==1090) {
        auto button=GetDlgItem(hwnd,1090);
        const bool desired=SendMessageW(button,BM_GETCHECK,0,0)==BST_CHECKED;
        if(jog_running || grasp_running || servo_running) {
            SendMessageW(button,BM_SETCHECK,integration_real?BST_CHECKED:BST_UNCHECKED,0);
            log(L"请先停止运动并等待当前操作结束，再切换模式。");return 0;
        }
        std::lock_guard<std::mutex> telemetry_guard(telemetry_mutex);
        std::string message;
        if(integration_command({{"op","mode"},{"real",desired}},message)) {
            integration_clear_plan(); integration_real.store(desired); calculated_target_valid=false;
            SetWindowTextW(hwnd,desired?L"VisualGrip + ROS · 实时运行（实机控制已开启）":L"VisualGrip + ROS · 虚拟运行（不发送实机指令）");
            log(widen(message));
        } else {
            SendMessageW(button,BM_SETCHECK,integration_real?BST_CHECKED:BST_UNCHECKED,0);log(widen(message));
        }
        return 0;
    }
    if (msg == WM_COMMAND && LOWORD(wp) == 1001) { inspect_robot(); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1002) { switch_do4(true); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1003) { switch_do4(false); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1005) { inspect_camera(false); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1006) { inspect_camera(true); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1007) { set_selected_servo(true); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1008) { set_selected_servo(false); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1009) { inspect_robot_pose(); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1010) { record_reference_and_choose_target(); return 0; }
    // 切换夹爪：先把当前 6 个标定框存回原夹爪，再载入目标夹爪的标定值。
    if(msg==WM_COMMAND && LOWORD(wp)==GRIPPER_SELECT && HIWORD(wp)==CBN_SELCHANGE) {
        const int next=current_gripper_index();
        if(next!=active_gripper_index) {
            save_reference_fields(active_gripper_index);
            active_gripper_index=next;
            load_reference_fields(active_gripper_index);
            sync_robot_controls();
            calculated_target_valid=false;
            log(L"已切换为 "+gripper_label(active_gripper_index)+L"，控制口："+
                gripper_port_label(active_gripper_index)+L"；已载入该夹爪的初始位置（初始圆心 "+
                value(REF_CX)+L", "+value(REF_CY)+L", "+value(REF_CZ)+L"；对应 TCP "+
                value(REF_RX)+L", "+value(REF_RY)+L", "+value(REF_RZ)+L"）。");
        }
        return 0;
    }
    // 手动基准或设备地址变化后，旧的计算结果立即失效，必须重新应用。
    if(msg==WM_COMMAND && HIWORD(wp)==EN_CHANGE &&
       ((LOWORD(wp)>=REF_CX && LOWORD(wp)<=REF_RZ)||LOWORD(wp)==ROBOT2||LOWORD(wp)==CAMERA))
        calculated_target_valid=false;
    if (msg == WM_COMMAND && LOWORD(wp) == 1011) { execute_calculated_grasp(); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1012) { stop_selected_robot(); return 0; }
    if (msg == WM_COMMAND && LOWORD(wp) == 1013) { resume_grasp(); return 0; }
    if (msg == WM_DESTROY) {
        end_jog();
        // 先结束采样再销毁设备会话，后台线程不读窗口句柄或已释放的控件。
        telemetry_stop.store(true);
        for(auto& worker:telemetry_workers) if(worker.joinable()) worker.join();
        KillTimer(hwnd,1);
        KillTimer(hwnd,2);
        preview_pixels.clear();
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}
}

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, LPWSTR, int show) {
    WNDCLASSW wc{};
    wc.lpfnWndProc = wndproc;
    wc.hInstance = instance;
    wc.lpszClassName = L"VisualGripWindow";
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
    RegisterClassW(&wc);
    HWND hwnd = CreateWindowW(wc.lpszClassName, L"视觉引导抓取 · 相机圆心识别",
        WS_OVERLAPPEDWINDOW, 100, 20, 1050, 1040, nullptr, nullptr, instance, nullptr);
    ShowWindow(hwnd, show);
    MSG msg{};
    while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return static_cast<int>(msg.wParam);
}
