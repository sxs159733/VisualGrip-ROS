# VisualGrip + ROS 双臂整合版

本目录是部署包内的整合程序，请先阅读上一级 `部署说明.md` 并完成环境安装。采用两个窗口：原视觉识别/操作界面和 RViz 三维界面，通过本机桥接通信。源码、模型副本、配置、编译后的程序均在本目录；ROS/Pixi、Wine、相机 SDK 和 Wine 字体环境复用上一级已有安装，因此本文件夹不是可脱离上一级环境的便携安装包。

## 启动

先关闭原来的 VisualGrip 主窗口，再双击本目录 `启动整合版.sh`，或运行：

```bash
bash './integrated_grasp/启动整合版.sh'
```

出现视觉界面和 RViz 两个窗口。右上方有“实时运行”复选框：**未勾选时是虚拟运行**，窗口标题和 RViz 文字也会显示模式。每次重启都恢复虚拟模式。启动器与原程序共用单实例锁，避免两个界面同时操作设备。相机沿用原本机 SDK 服务，不再另开 ROS 相机驱动抢占相机。

- 虚拟模式：点动、移动、抓取和夹爪操作只驱动 CAD 模型，不调用机器人硬件接口；相机拍照仍是真实拍照。虚拟伺服按钮不操作实机。
- 笛卡尔点动使用机械臂1方向作为公共坐标。机械臂2的 X/Y/Z/Rx/Ry/Rz 会根据两台底座姿态换算到自身基坐标，因此两个模型在 RViz 中按相同方向运动。实机使用前仍须把 `base_placements` 改成实测结果。
- 点动区同时提供 J1±～J6±。设置“关节点动速度 %”后按住运动、松开停止；它直接改变所选机械臂的对应关节，不经过笛卡尔逆解。
- 机械臂1/2显示同一组控制按钮。虚拟模式切换机械臂时，默认同步选择对应模型夹爪（1=right，2=left），也可手动选择另一套夹爪。两臂都可执行虚拟抓取。实机视觉抓取和夹爪IO仍沿用原来机械臂2的接口；选择机械臂1执行实机抓取时会明确提示。
- 虚拟抓取：使用“当前虚拟 TCP + 视觉计算出的相对位移”，复现先开爪 → 抬升 100 mm → 水平移动 → 下降 → 停顿 → 关闭夹爪。逐段笛卡尔插值并计算六轴 IK，全部路径可解后才播放，并保持当前末端姿态。停止会丢弃虚拟计划，重新执行即可。
- 实时模式：视觉界面沿用现有 DRFL 实机接口，RViz 接收编码器关节角；运动忙碌期间使用 SDK 监控快照继续更新。采样目标 20 Hz，ROS 发布 50 Hz；不是硬实时保证。超过 1 秒没有新反馈会显示 `REAL STALE` 并停止发布该机械臂的新关节值，RViz 可能仍保留最后姿态。
- 模式切换需要操作结束，并使先前计算的抓取目标与可恢复计划失效。虚拟位置不会自动下发到实机；切到实时后读取实机位置。关闭“实时运行”也不会关闭已开启的实机伺服或修改夹爪 IO。
- 虚拟仿真使用 CAD 运动学，不包含碰撞检测、动力学、厂商安全逻辑或完整 DART 控制器仿真，不能据此判定真实路径无碰撞。

只有 ROS/RViz 时可运行 `bash integrated_grasp/start_ros.sh`；无窗口模式追加 `rviz:=false`。整合版使用独立 ROS domain **47**，避免与旧的 42/43/46 模型状态发布器混用。

## 目前哪些可以用，哪些需要现场数据

已实现并通过软件验证：ROS 模型和 TF、六轴虚拟运动、编码器桥接、夹指 mimic 联动、按 IO 命令更新夹爪模型、2D 图像和点云桥接、对应点外参估计、独立检查点验收、底座位姿配置及运行模式切换。

本次没有进行实机运动、伺服或 IO 测试，没有重新拍摄相机，也没有测量相机外参或底座位置。默认 `camera.verified=false`，所以图像可以显示，**世界坐标下的点云会等标定通过后才发布**。双底座仍使用原 CAD 布局，RViz 提示 `BASE PLACEMENT UNVERIFIED`。不要把这些初始数值当作现场位置。

实时开关默认被以下三项配置拦截：`real_enabled`、`joint_mapping_verified`、`gripper_io_mapping_verified`。它们在 `config/integration.json` 中均为 false。核对关节方向/零位、控制器基坐标与 CAD 基坐标、TCP 和 IO 接线/极性后，登记真实配置及验证结果、重启，再勾选界面的实时开关。缺少现场数据不能由软件自动确认。

## 点云如何正确放进 RViz

相机输出是光学坐标系三维点，单位 mm；ROS 中统一换成 m。世界坐标关系为：

```
T_world_camera = T_world_parent × T_parent_camera
P_world = T_world_camera × P_camera
```

TF 链以 `cad_arm/world` 为根；相机外参保存在 `camera.parent_from_camera`，它表示“相机坐标转到 parent 坐标”。固定俯视相机通常用 `parent=world`。如果相机装在机械臂上，则 parent 可用 `right_Link6` 或 `left_Link6`，填写实测手眼外参。

**推荐固定相机使用 6～10 个分散的三维对应点，另取至少 3 个不参与拟合的点检查。** 使用台面/工装上能精确测量的角点、标记中心或标定板特征，覆盖实际抓取区域并尽可能有高度变化。相机坐标来自实际点云，目标坐标来自同一个工位坐标系下的测量。

3.5 cm 缝隙可作为辅助特征：选择两侧多个可辨认的端点/角点，并结合台面和其他不共线特征。只有缝宽或一条直线不能唯一约束六自由度，不能只按“看起来缝隙对上”就认为标定完成。不采用没有初始位姿、没有检查点的整场景 ICP 自动对齐。

操作：

1. 在视觉窗口拍照，采集结果自动送到本目录 `runtime/capture.bin`，RViz 的 RGB 显示同步更新。相机应静止，采集期间工位和机械臂均不要移动；界面会拒绝本程序正在运动时拍照。
2. 复制 `config/correspondences.template.json` 为自己的测量文件。填入 `camera_points` 和同序的 `parent_points`；再填独立的 `check_camera_points` / `check_parent_points`，`unit` 明确写 `mm` 或 `m`。模板为空，防止误把示例数据当作标定。
3. 如已知图像像素，可从原始对齐点云读取三维点，例如：

   ```bash
   .pixi/envs/default/bin/python integrated_grasp/sample_point.py 960 600
   ```

   默认取周围 5×5 有效点中位数；不要跨越缝隙或物体边缘取样。处理图和点云必须来自同一帧。
4. 先只计算误差：

   ```bash
   .pixi/envs/default/bin/python integrated_grasp/calibrate.py /绝对路径/我的对应点.json
   ```

5. 检查所有训练点和独立点误差，合格后应用：

   ```bash
   .pixi/envs/default/bin/python integrated_grasp/calibrate.py /绝对路径/我的对应点.json --max-error-mm 3 --apply
   ```

   默认 3 mm 仅为可调的软件验收阈值，应按夹取容差收紧。工具自动备份配置，生成 `.report.json`，只有误差通过才写入外参。应用后重启整合版并重新拍照。

如果需要标定两底座相对位置，同一个工具支持 `--kind base --base-prefix right` 或 `left`；此时 `camera_points` 一栏填写该 CAD 基坐标系的点，`parent_points` 填写 world 下的同名点，parent 必须是 world。也可直接把经测量的 `world_from_base` 矩阵写入 `base_placements`。两底座和相机必须最终使用同一套工位坐标定义。

当前两台 `base_link` 坐标原点均位于各自 `Link1` 的局部 −Z 方向 70 mm。URDF 的 J1 原点、底座网格原点、`base_placements` 和 `cad_base_from_controller_base` 已同步补偿；这是坐标原点重新定义，机械臂、工位网格以及控制器TCP的世界位置保持原 CAD 布局。底座方向仍沿用原 CAD；该调整不代表完成了现场测量。

每次采集后的点云转换并固定在 `cad_arm/world`，避免机械臂后来移动时把旧场景带着移动。当前 SDK 桥接没有硬件曝光时间戳，使用静止采集及接收时的 TF；眼在手上且运动中采集尚未实现曝光时间同步补偿。

注意：本次外参用于 **RViz 点云配准**。原视觉抓取的目标计算仍保留既有的手动基准和 X/Y/Z 相对位移映射，应用点云标定不会自动改写那套抓取标定；改变相机安装后应分别验证目标计算。

## 两套夹爪的映射与联动

两套 CAD 手指的运动轴已经相反，第二指使用 `<mimic joint="…_M1" multiplier="1"/>`。所以 q2=q1 就能实现空间中反向等距移动，不能再简单把 multiplier 写成 -1。

现有程序与实机接线注释是：**两个夹爪的 IO 都由机械臂 2 控制**，夹爪1为法兰 DO4，夹爪2为控制箱 DO2。CAD 则把两套夹爪分别安装在 right/left 两臂上。整合版保留硬件接线，不擅自把 IO 移到机械臂1。

`config/integration.json` 中 `grippers` 可设置 IO 对应的 `model_prefix`、每指行程 `stroke_m` 和极性 `on_is_open`。当前保持原界面“开=ON”的假定。原程序“抓取后关夹爪”也写 ON，与界面开爪语义冲突；整合版已统一“开/关”含义，抓取末尾写入配置对应的关爪电平。必须现场核对极性。

开/关按钮和自动抓取完成后都会更新模型；实时模式仅在控制器接受 IO 后更新。没有夹爪位置传感器，动画表示指令估计位置，不代表实际夹紧成功，外部示教器改变 IO 也不会自动同步。行程 5 mm / 11 mm 来自 CAD，尚非实测。

按本工位要求，“夹爪开”表示两指靠近、间距缩小，“夹爪关”表示两指分开、间距增大。两个手指由 mimic 联动反向等距运动。每指行程分别为 5 mm、11 mm，所以两指间距总变化为 10 mm、22 mm；切换过程默认持续 0.6 秒，在 RViz 中连续播放。`open_position_m`、`closed_position_m` 设置显示终点，`animation_duration_s` 设置动画时间；它们与实际IO极性 `on_is_open` 分别配置，不会通过反转IO来修正显示。自动虚拟抓取在运动前开爪、到位后关爪。

## 配置、接口和验证

- `arms[].sign` / `offset_deg`：CAD角 = sign × 编码器角 + offset；符号只能为 ±1，偏置以度填写。
- `cad_base_from_controller_base`：控制器基座到 CAD 基座的 SE(3) 变换，距离 m。
- `cad_link6_from_tcp`：CAD Link6 到当前虚拟 TCP 的变换，距离 m。默认单位矩阵只用于软件演示，应替换为工装实际 TCP。
- `base_placements`：world 到两 CAD 基座的位姿矩阵。
- `/cad_arm/joint_states`：两臂与每套主动手指；第二指由 robot_state_publisher 按 mimic 计算。
- `/visualgrip/image`、`/visualgrip/points`：图像与已配准点云，保留最近一帧。
- `/visualgrip/status`、`/visualgrip/status_marker`：模式、失联与标定提示。
- 本机 `127.0.0.1:18764`：仅虚拟运动与状态桥接；没有 ROS 到实机的通用轨迹下发接口。

虚拟姿态按 Doosan 默认 intrinsic ZYZ 欧拉角处理，位置 mm、姿态 degree；不是普通 XYZ roll/pitch/yaw。参考 [Doosan posx 姿态约定](https://manual.doosanrobotics.com/en/programming-manual/3.3.0/publish/posx-x-0-y-0-z-0-a-0-b-0-c-0)。

重建：`bash integrated_grasp/build.sh`。

重建软件联调程序：`bash integrated_grasp/tests/build_virtual_api.sh` 和 `bash integrated_grasp/tests/build_ui_controls.sh`。

离线检查：`.pixi/envs/default/bin/python integrated_grasp/tests/test_integration.py`。

ROS 软件联调：`bash scripts/ros env ROS_DOMAIN_ID=48 python integrated_grasp/tests/ros_smoke.py`。测试使用 ROS 域 48、端口 18765 和临时点云文件，可以与正常域 47 会话隔离。它用临时合成外参、合成图像与点云验证 TF、单位转换、完整虚拟抓取动画和 J1～J6 点动，调用 Wine 版虚拟机器人 API 时故意使用无效机器人 IP；不会连接实机或相机。结果在 `logs/software_verification.json`。测试外参不会写入正式配置。

本目录 `logs/` 保存 ROS、视觉窗口及测试日志。原程序仍按原入口运行，源文件未被本次整合修改。
