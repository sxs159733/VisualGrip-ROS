# VisualGrip-ROS

双臂视觉抓取与 ROS 2 可视化整合项目（源码快照，版本 2026-11-01）。

两台 Doosan M1013 机械臂 + Mech-Eye 3D 相机，运行于 Ubuntu 24.04 x86_64 桌面环境。原视觉抓取界面通过 Wine 运行，RViz 侧通过本机桥接实时显示双机械臂模型、夹爪联动与彩色点云，支持虚拟点动、J1～J6 关节控制、六轴 IK 虚拟抓取动画，以及对应点手眼/底座标定。

> **本仓库只包含源码、配置与文档，不是可直接运行的安装包。**
> 完整部署包 `VisualGrip_ROS_Ubuntu24_20261101.tar.gz` 约 1.6 GB，其中约 1.5 GB 为第三方工具链（Wine 10、MinGW、Mech-Eye SDK 2.6.0、Pixi、Noto CJK 字体），另有约 70 MB 预编译程序、厂商 DLL 与 CAD 网格。这些内容受 GitHub 单文件 100 MB 限制、仓库容量建议以及第三方再分发许可约束，**未纳入版本控制**。请保留原始部署包，按下文补齐后再运行。

## 技术栈

| 项目 | 内容 |
| --- | --- |
| 操作系统 | Ubuntu 24.04 桌面版，x86_64，本地图形桌面 |
| ROS | ROS 2 Jazzy（RoboStack，由 `pixi.lock` 锁定） |
| 环境管理 | [Pixi](https://github.com/prefix-dev/pixi) (`pixi.toml` / `pixi.lock`) |
| 机器人 | Doosan M1013 ×2，DRFL API |
| 相机 | Mech-Eye 3D 相机，Mech-Eye SDK 2.6.0 |
| 原界面 | Windows 程序，经 Wine 10 运行 |
| 应用源码 | C++（界面 / 机器人 / 相机）+ Python（ROS 桥接 / 标定 / 测试） |
| ROS 域 | 默认 47；联调测试用 48 |

## 仓库内容

| 路径 | 说明 |
| --- | --- |
| `integrated_grasp/source/src/`, `source/*.cpp` | 视觉抓取主程序 C++ 源码（界面、机器人设备、相机、运动学） |
| `integrated_grasp/bridge.py`, `run.py`, `kinematics.py`, `calibrate.py` | ROS 桥接、启动、六轴 IK、对应点标定 |
| `integrated_grasp/integration.launch.py`, `config/` | ROS 2 启动文件、工位参数、RViz 配置 |
| `integrated_grasp/model/urdf/` | 双臂 + 双夹爪 URDF（网格另见下文） |
| `integrated_grasp/tests/`, `source/tests/` | Python 集成测试、ROS 冒烟测试、C++ 单元测试源码 |
| `source/nlohmann/`, `source/vendor/doosan/` | 编译所需的第三方头文件（nlohmann/json、Doosan DRFL 头文件） |
| `visualgrip/camera_service.py` | 本机相机助手服务 |
| `setup.py`, `check_deployment.py`, `*.sh` | 安装、完整性检查、编译与启动脚本 |
| `pixi.toml`, `pixi.lock` | ROS/Python 依赖定义与锁文件 |
| `app/Licenses/`, `deployment/licenses/`, `THIRD_PARTY.md` | 随包保留的第三方许可证文本 |
| `部署说明.md`, `integrated_grasp/README.md`, `验证记录.md` | 部署、操作、标定与验证文档 |
| `release_validation.json`, `source_manifest.json` | 发布方软件验证记录与源码清单 |

> 编码说明：`source/vendor/doosan/DRFS.h` 原文件为 EUC-KR（含韩文注释），本仓库统一转存为 UTF-8；改动仅涉及注释编码，不涉及字符串字面量。其余文本文件保持原始内容。

## 未包含的内容与补齐方式

从原始部署包中把以下目录/文件复制到本仓库根目录（路径保持一致），即可还原为完整部署包：

```
.tools/                                  # Wine 10、MinGW、Mech-Eye SDK、Pixi 可执行文件、字体（约 1.5 GB）
integrated_grasp/app/                    # VisualGripIntegrated.exe、MechEyeApi.dll、VC++ 运行库等
integrated_grasp/model/meshes/           # 双臂 CAD STL 网格（约 9 MB，URDF 依赖）
integrated_grasp/source/vendor/doosan/*.dll / *.lib   # 编译链接所需厂商库
integrated_grasp/tests/*.exe              # 预编译测试程序（可重新编译）
visualgrip/build/camera_native            # 本机相机助手可执行文件（可重新编译）
SHA256SUMS                               # 针对完整发布包的校验值，对源码仓不适用
```

`.gitignore` 已排除上述内容，避免误提交。缺少 `model/meshes/` 时 RViz 无法加载机械臂外观；缺少 `app/` 与 `.tools/` 时程序无法启动。

## 安装与启动（在完整部署包基础上）

```bash
python3 check_deployment.py          # 校验部署包完整性
bash 部署安装.sh                     # 按 pixi.lock 恢复 ROS/Python 环境（首次需联网，建议预留 15 GB）
bash 启动.sh                         # 启动视觉界面 + RViz，默认虚拟模式
```

Ubuntu 24.04 上若缺少系统图形/音频依赖，用 `bash 部署安装.sh --system-deps`。不要用 `sudo` 运行安装脚本。

## 从源码重新编译

```bash
bash 重新编译.sh                                        # 主程序（需要系统 g++；交叉编译器在 .tools/mingw64）
bash integrated_grasp/tests/build_virtual_api.sh        # 虚拟 API 测试
bash integrated_grasp/tests/build_ui_controls.sh        # 界面控件测试
```

验证（不连接硬件）：

```bash
python3 check_deployment.py --ready
.pixi/envs/default/bin/python integrated_grasp/tests/test_integration.py
bash scripts/ros env ROS_DOMAIN_ID=48 python integrated_grasp/tests/ros_smoke.py
```

## 实机接入前必须核对

- `config/integration.json`、`source/src/main.cpp`、`integration.hpp`、`robot_device.cpp` 中硬编码了**原工位的机器人序列号**（`YME7J7-M1013` / `YME7J6-M1013`）与设备 IP（`192.168.137.101/.102`、相机 `192.168.137.52`）。这些是样例值，更换设备时必须同步修改身份映射并重新编译，否则现有身份校验会拒绝实机操作。
- `real_enabled`、`joint_mapping_verified`、`gripper_io_mapping_verified`、`camera.verified` 在发布包中均为 `false`。**不能靠改配置代替现场标定**：需核对关节零位/方向、底座位姿、TCP、相机外参、夹爪行程与 IO 极性。
- 两个夹爪的 IO 实际都接在机械臂 2（DO4 / DO2）；界面上两臂都有按钮不代表机械臂 1 已接实机抓取。
- 虚拟模式仅为 CAD 运动学动画，无碰撞检测、动力学与厂商安全逻辑，不能据此判定真实路径无碰撞。

发布方的软件验证范围与未验证项见 `release_validation.json`：相机实拍、实机运动/伺服/IO、工位标定均**未**在目标机器上验收。

## 许可与合规

本仓库未指定统一的开源许可证，为私有源码仓库。第三方组件按各自许可条款使用：Doosan DRFL、Mech-Eye SDK、Microsoft VC++ 运行库、Wine、MinGW/GCC、Pixi (BSD-3-Clause)、Noto Sans CJK、nlohmann/json、ROS/Conda 包等，详见 `THIRD_PARTY.md` 与 `app/Licenses/`。若日后改为公开仓库，请先确认厂商组件的再分发许可，并移除或脱敏原工位设备序列号与内网 IP。
