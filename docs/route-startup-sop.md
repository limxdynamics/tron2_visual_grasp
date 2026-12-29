# 巡线拾取标准启动流程（开源 ROS 2 导航）

导航使用 LimX 开源的 [tron2-navigation-ros2](https://github.com/limxdynamics/tron2-navigation-ros2)：
RoboSense 驱动 → FAST-LIO 定位 → PCT → SCAN-Planner（实时避障，可关闭）。
导航栈自带的底盘桥保持关闭（`CHASSIS_OUTPUT_MODE=off`），SCAN 输出的 `/sdk_cmd_vel`
只经本项目的速度门发给底盘；网页没有确认实车任务前，机器人不会被导航驱动。

## 一次性准备（机器人 Orin NX，出厂默认 10.192.1.3）

`route` / `route-start` 必须运行在机器人 Orin NX 上；本项目的 conda 环境和 ROS 2 导航栈都装在这台机器上。

若 NX 尚未安装 conda，请先按 [Miniforge 官方仓库](https://github.com/conda-forge/miniforge) 的说明安装 Linux aarch64 版本，并重新打开终端或 source 相应的 `conda.sh` 使 `conda` 可用；不要使用 x86_64 安装包。

```bash
# 1. 编译导航栈（含两个 GPL 伴随仓库；需 Ubuntu 22.04 aarch64 + ROS 2 Humble）
mkdir -p ~/tron2-navigation-workspace && cd ~/tron2-navigation-workspace
git clone https://github.com/limxdynamics/tron2-navigation-ros2.git
cd tron2-navigation-ros2 && ./install.sh full-nx --jobs 4 --with-tests
# 路径与 config/default.yaml 的 navigation.ros2.navigation_root 保持一致。

# 2. 确认没有其他占用雷达或自行定位的服务在运行（预检发现残留雷达/导航进程会拒绝启动）。

# 3. 在 NX 上安装本项目环境（route/route-start 必须与导航栈同机运行）
cd ~
git clone https://github.com/limxdynamics/tron2_visual_grasp.git
cd tron2_visual_grasp
conda --version
conda env create -f environment.yml
# Jetson 上如需 GPU 推理，按 README 的安装章节安装匹配 JetPack 的 PyTorch。

# 4. 用开源栈建图（推着机器人走一圈），再登记到本项目地图目录：
cd ~/tron2-navigation-workspace/tron2-navigation-ros2
./navi.sh map court_a   # 另一终端：./navi.sh save；然后 ./navi.sh pct
cd ~/tron2_visual_grasp && ./run.sh nav-map add court_a
./run.sh nav-map check court_a   # 预览与点云对齐度
./run.sh nav-map list
```

## 日常启动

升级或换机后，先按 [ServoP 协议说明](../README_zh.md#普通臂-servop-协议) 核实 `robot.tron2.servo_pose_protocol`，
用 `./run.sh pose` 只读核对控制器反馈。WF/SF 自动识别并不识别固件版本。

```bash
cd ~/tron2_visual_grasp
./run.sh route-start          # 只读检查：./run.sh route-start --check；禁止实车：--no-motion
# 控制台默认只监听 NX 本机：先用 ssh -L 8899:127.0.0.1:8899 <用户>@<NX> 转发，
# 再打开 http://127.0.0.1:8899；或显式 ./run.sh route-start --web-host 0.0.0.0
# 开放到可信局域网（无认证/TLS，禁止暴露到公网）
```

1. 取得控制权，选择地图。
2. 用「设置初始位姿」在地图上按住机器人当前位置、拖向车头方向；按需勾选/取消「实时避障」。
3. 点「使用此图定位」：程序按机型（WF/SF 自动识别）启动导航栈并等待点云匹配。
   确认页面显示的机型与实车一致，WF 使用站跪指令，SF 逐步调节高度，详见[下蹲方式](../README_zh.md#wf--sf-自动选择下蹲方式)。
   未收敛时修正初始位姿后点「重发位姿」。切换避障或地图会重启导航栈。
4. 画线或全场扫描 → 确认路线 → 启动实车（或先 Dry-run）。

   全场扫描前必须确认（详见 [全场扫描前置条件](../README_zh.md#全场扫描前置条件与拾取边界)）：
   - 机器人站在球场长边、定位稳定；扫描会把机械臂抬到 `navigation.court_scan.scan_joints`
     的高位，结束后再尝试降到观察位。先按实车确认该 6 关节姿态可达，清空机械臂上方和两侧、移开人员并握好急停。
   - 先在站立姿态实测 `navigation.court_scan.ground_z_in_body_m`，不要直接沿用默认值；并按实车填写
     `navigation.court_scan.planner.robot_radius_m` 作为初始规划余量，默认 `0` 未留出外廓余量。
   - 扫描还需要有效的眼在手标定、TCP 反馈和新鲜地图姿态（距离由视线与配置的地面求交得到，不用腕部深度）；不满足时不要启动。

关闭避障后机器人不检测人员和杂物，导航栈线速度不超过 0.60 m/s，只能在清场时使用。

## 退出与排障

- 先在网页「停止任务」，再在启动终端按一次 Ctrl+C；网页业务会先停导航栈再退出，不强杀。
- 强制终止网页业务、`kill -9` 或 SSH 突然断开会跳过清理流程；不要把关闭终端当作停车，退出前先在网页停止任务并按一次 Ctrl+C。
- 日志：`captures/route-start/<本次目录>/web.log`，导航栈日志 `captures/nav/nav-stack-*.log`。
- 只读诊断：`./run.sh route-status`；加 `--seconds 3` 监听实时位姿/速度话题（不发布任何消息）。
- 网页「运动许可」为红时看提示：导航栈未就绪、SCAN 未发布 `/sdk_cmd_vel`，或检测到第二个
  `/sdk_cmd_vel` 订阅者（多半是有人手动运行了 `navi.sh nav` 的底盘桥）——先停掉另一套导航。
- 位姿全部被丢弃且提示 stale/future pose：雷达时钟与 NX 不同步，可把
  `navigation.ros2.pose_stamp_age_limit_s` 设为 null（仍按接收时间判断新鲜度）。
- 故障不会自动重启或自动恢复运动；排除后重新定位、重新确认路线。危险时使用硬件急停。
- 首次在 SF（双足）机器人上运行：先低速 Dry-run 与实车核对方向、`base_yaw_offset_deg` 和速度上限。
