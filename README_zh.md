# TRON2 网球拾取

<p align="center">
  <img src="docs/media/banner_yolo.png" alt="TRON2 视觉抓取：TRON2 通过腕部相机识别并拾取网球" width="100%">
</p>

<p align="center">
  <a href="./README_zh.md">简体中文</a> | <a href="./README.md">English</a>
</p>

<p align="center">
  <a href="https://github.com/limxdynamics/tron2_visual_grasp/actions/workflows/ci.yml"><img src="https://github.com/limxdynamics/tron2_visual_grasp/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License: Apache-2.0"></a>
  <img src="https://img.shields.io/badge/Python-3.10-3776AB.svg?logo=python&logoColor=white" alt="Python 3.10">
  <img src="https://img.shields.io/badge/Platform-Ubuntu%2022.04%20%7C%20Jetson-E95420.svg?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04 | Jetson">
  <img src="https://img.shields.io/badge/Robot-LimX%20TRON2-black.svg" alt="Robot: LimX TRON2">
  <a href="https://github.com/limxdynamics/limxdynamics/blob/main/doc/wechat_qr.png"><img src="https://img.shields.io/badge/WeChat-Developer%20Community-07C160?logo=wechat&logoColor=white" alt="WeChat Community"></a>
</p>

TRON2 机器人自主拾取网球：腕部 RealSense D405 用 Ultralytics YOLO 模型识别网球，
视觉伺服走到球前，下蹲后连续抓取、投放附近网球，结束后再站起。
巡线模式（`route`）用 LimX 开源 ROS 2 导航栈沿网页手绘路线行走，途中发现网球即暂停拾取。

本版本已在真机验证。

<p align="center">
  <img src="docs/media/demo.gif" alt="仿真演示录屏：TRON2 连续拾取多个网球" width="800">
  <br><sub>无硬件仿真：用 <code>./run.sh demo</code> 运行同一任务流程。</sub>
</p>

```mermaid
flowchart LR
    A[巡线 / 待机观察] --> B[检测到网球]
    B --> C[视觉伺服靠近]
    C --> D[下蹲]
    D --> E[腕部相机估计抓取位姿]
    E --> F[抓取 + 收臂]
    F --> I[蹲姿投放 + 回观察位]
    I -->|还有有效目标| E
    I -->|无目标或抓取失败| J[收臂 + 站起]
    J --> A
```

> **TRON2 开源生态的一部分。** 从这里开始了解 TRON2：[TRON2 快速开始](https://github.com/limxdynamics/limxdynamics/blob/main/doc/quickstart.md#tron2)。

## 相关 LimX Dynamics 项目

| 项目 | 简介 |
|------|------|
| [tron2_env](https://github.com/limxdynamics/tron2_env) | Gym 风格 TRON2 运行时：WebSocket 传输、运动控制、多相机观测 |
| [tron2_openpi](https://github.com/limxdynamics/tron2_openpi) | TRON2 操作任务的 OpenPI（π0.5）策略服务与微调 |
| [TRON2_YG_LAB](https://github.com/limxdynamics/TRON2_YG_LAB) | TRON2A（6 自由度机械臂与夹爪）的 Isaac Lab 强化学习训练 |
| [tron2-robot-description](https://github.com/limxdynamics/tron2-robot-description) | TRON2A 的 URDF / MJCF / USD 模型 |

---

## 1. 硬件

| 组件 | 型号 |
|------|------|
| 机器人 | TRON2（WebSocket 上层接口，出厂默认 `10.192.1.2:5000`；可在 `robot.tron2.robot_ip` / `port` 覆盖） |
| 夹爪 | AgxGripper |
| 相机 | Intel RealSense D405（腕部，USB 3.0） |
| 主机 | Ubuntu 22.04（x86_64 或 Jetson）用于独立机器人任务；D405 必须连接在该主机上 |
| 巡线拾取 | 机器人 Orin NX（出厂默认 `10.192.1.3`），装 ROS 2 Humble、已编译 [tron2-navigation-ros2](https://github.com/limxdynamics/tron2-navigation-ros2)，并安装本项目 conda 环境；`route` / `route-start` 在该 NX 上运行 |

`grasp` 可在连接 D405 且能访问 TRON2 的 x86_64/Jetson 主机上运行；无硬件 `demo` 可在装好本项目环境的任意 Ubuntu 22.04 开发机上运行。`route` 和 `route-start` 必须运行在机器人 Orin NX 上，因为导航栈在本机启动。

首次使用相机如遇权限问题，请安装 Intel 的 RealSense udev 规则并重新插拔相机：

```bash
sudo curl -fsSL -o /etc/udev/rules.d/99-realsense-libusb.rules \
  https://raw.githubusercontent.com/IntelRealSense/librealsense/v2.58.4/config/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

不要对 `/dev/bus/usb` 使用一刀切的 `chmod`；它会放开所有 USB 设备，而且重新插拔后会失效。

TRON2 上层接口使用明文 `ws://`，没有 TLS 或客户端认证。上述地址是 LimX 官方
公开文档中的出厂默认值，不是内部网络秘密；请按实际网络覆盖
`robot.tron2.robot_ip` / `robot.tron2.port`，并把机器人网络限制在隔离可信网段，
不要暴露到公网。

---

## 2. 安装

```bash
git clone https://github.com/limxdynamics/tron2_visual_grasp.git
cd tron2_visual_grasp
conda env create -f environment.yml
```

`run.sh` 默认使用当前 conda 安装目录（取自 `$CONDA_EXE`，否则 `CONDA_BASE`，默认 `~/miniconda3`）下 `environment.yml` 定义的 `tron2_visual_grasp` 环境；旧环境 `pickpicktron2` 仍可作为兼容回退。也可以用 `TRON2_PYTHON=/path/to/python`（兼容旧变量 `REBOT_PYTHON`）指定其他解释器。

若尚未安装 conda，请先安装 Linux 版 conda 发行版；Jetson 上必须使用 aarch64 版本（例如 Miniforge）。

Jetson 上，`ultralytics` 从 PyPI 拉取的通用 `torch` 不是 JetPack CUDA 版本；如需 GPU 推理或通用 wheel 无法安装，请按 [NVIDIA 的 PyTorch for Jetson 说明](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html) 安装与 JetPack 匹配的 PyTorch，并确保项目环境实际导入的是该版本。CPU 推理和无硬件 `./run.sh demo` 不需要 CUDA。

### 离线测试

创建环境后，可运行不依赖硬件的检查：

```bash
for test_file in tests/test_*.py; do
  ./run.sh shell "${test_file}"
done
```

GitHub Actions 会在每次 push 和 pull request 时运行完整测试和一组窄范围 Ruff 正确性检查。本地运行 lint：`conda activate tron2_visual_grasp && python -m ruff check .`。开发与拉取请求流程见 [CONTRIBUTING.md](CONTRIBUTING.md)。

---

## 3. 快速开始

所有功能通过 `./run.sh <命令>` 启动，不要直接运行 `python scripts/...`。

**没有硬件？先运行仿真 demo。** `./run.sh demo` 用模拟 TRON2 和腕部相机运行同一套拾取流程（CPU OpenCV 检测器），启动后打开 `http://localhost:8888/`；加 `--cycles 1 --web-port 0` 可只跑一轮且不开网页。见下文「无硬件仿真 Demo」。

> **升级或换机后先核对 ServoP 协议。** [默认配置](config/default.yaml) 面向新版普通臂。
> 旧版和过渡版必须先改 `robot.tron2.servo_pose_protocol`。协议选错时，连启动保姿的第一帧都可能被解释成移动目标。
> 确认前只运行 `./run.sh pose`，不要试发运动指令来判断版本。
> 这一步**仅真机需要**；`demo` 使用模拟机械臂，不连接真实控制器，不需要选择或验证 ServoP 协议。

> ⚠️ `dry-run`、`grasp --dry-run`、`demo`、`pose`、`detect`、`route-status`、`nav-map`、`route --offline`、`route-start --check` 和 `route-start --no-motion` 不会驱动机器人。其余命令或参数组合可能行走或挥臂，请始终手握急停；`shell` 可运行任意脚本，是否运动取决于该脚本。

| 命令 | 作用 |
|------|------|
| `pose [--watch] [--config 路径]` | 只读，打印原始反馈、关节角和换算后的位姿 |
| `detect` | 本机桌面预览：相机 + YOLO 检测，左键点击读取深度。不打开网页，无桌面的 SSH 会话无法使用 |
| `home [--pose park\|ready\|watch] [--open-gripper] [--config 路径]` | 机械臂移动到 `park`（默认收臂）、`ready`（观察位）或 `mission.watch_joints`；`--open-gripper` 先开爪 |
| `calib [--config 路径]` | 自动采集 ArUco 样本并求解手眼标定；会自动移动机械臂 |
| `dry-run` | 不连接 TRON2、不读取手眼标定，仅用相机做检测和相机坐标系下的抓取候选估计；不能验证标定、基座抓取点或运动安全 |
| `grasp` | 原地观察 → 靠近 → 下蹲抓取 → 站起，循环执行 |
| `demo [--cycles N] [--web-port PORT]` | 无硬件仿真：用模拟 TRON2 和腕部相机运行相同的观察 → 靠近 → 下蹲 → 抓取 → 投放 → 站起流程 |
| `route-status [--seconds N]` | 巡线只读 JSON 诊断（工作区、导航进程、地图目录，可选实时话题监听） |
| `route [--offline] [--allow-motion]` | 网页手绘巡线拾取；离线仅预览，实车须显式允许和逐任务确认 |
| `route-start [--check] [--no-motion]` | 一键预检并启动网页服务，由网页按地图启动导航栈；`--check` 只检查不启动，`--no-motion` 不允许网页授权实车运动 |
| `nav-map list\|add\|check` | 管理 `config/nav_maps/` 下的巡线地图目录 |
| `shell <脚本>` | 用项目环境运行任意脚本 |

推荐的首次上手顺序：

```bash
./run.sh demo          # 1. 无硬件仿真
./run.sh pose          # 2. 确认能连上机器人
./run.sh detect        # 3. 在本机桌面确认网球能被稳定识别
./run.sh dry-run       # 4. 只用相机确认检测和相机侧抓取候选；不验证标定
./run.sh calib         # 5. 手眼标定（首次必做，会移动机械臂）
./run.sh grasp         # 6. 清场后在急停下实际抓取
./run.sh route-start   # 7. 巡线拾取（见第 7 节）
```

当前参数值见 [config/default.yaml](config/default.yaml)；本页说明行为，不重复抄录调参数值。历史调参记录见[开发记录](docs/development-notes.md)。

`dry-run` **不能替代手眼标定验收**：它不连接机器人、不加载 `config/calibration/` 下的手眼结果，也不解算机械臂基座坐标系下的抓取位姿或检查 `min_base_x_m`。它能检查的是相机画面、检测候选和相机侧几何；标定是否正确、基座抓取点和运动安全仍要在清场并握好急停的条件下做实机低速验收。

### 术语表

| 术语 | 含义 |
|------|------|
| ServoP | TRON2 普通臂的流式笛卡尔位姿接口（`request_yg_servop`）。本工程常用 `separate` 普通臂模式；具体报文坐标约定见上文协议表。 |
| WBT | TRON2 的全身控制模式。它与普通臂共用部分话题，但使用世界坐标；本工程只接受 `separate`，检测到 WBT 会拒绝启动。 |
| accid | TRON2 控制器上报的机器人身份字符串（如 `WF_TRON2A_xxx`、`SF_...`），用于识别 WF/SF 机型；它不是固件版本号。 |
| SCAN | 巡线导航栈的 SCAN-Planner 局部规划器，输出 `/sdk_cmd_vel`。它与本页的“全场扫描”（抬臂寻找网球的视觉功能）不是同一个概念。 |
| Dry-run | 两个入口不同：`./run.sh dry-run` 只做相机侧感知，不连接机器人；巡线网页的 Dry-run 演练使用真实定位跑任务状态机，但不授权底盘运动，也不初始化抓取硬件。 |
| WF / SF | 轮足（Wheel-Foot）和平足（Sole-Foot）构型；姿态与导航限速按机型分别配置。 |

### 停止与异常退出

按 `Ctrl+C` 会抛出 `KeyboardInterrupt`，任务和标定脚本会先执行各自的 `finally` 清理再退出。机械臂相关入口已安装 SIGTERM 处理器，因此普通 `kill <PID>` 也会进入同一清理路径；清理期间的后续 SIGTERM 会被忽略。抓取和标定的机器人清理会调用 `Tron2Driver.end()` 的默认行为；在允许的情况下，它会尝试把机械臂收到配置的 park 关节。**因此退出过程中机械臂仍可能运动，人员要远离并握好急停。** 通过同一清理路径的异常也会尝试收臂；清理过程中的错误会被打印，但可能留下未关闭的设备。

强制结束进程（`kill -9`）、SSH 突然断开/挂断或掉电/断网，可能完全绕过这些清理步骤。此时程序不会再发送停止或收臂指令；能依靠的是控制器对指令流中断的超时/保持行为以及硬件急停，不要指望机械臂已经收回 park 位。SIGTERM 处理无法让这些非正常退出变安全。`route-start` 会捕获 `SIGINT`/`SIGTERM` 以正常停止网页和导航栈，但强杀和 SSH 断线同样不在保证范围内。

### 网页控制台

`dry-run`、`grasp`、`demo`、`calib`、`route`、`route-start` 默认只在 `127.0.0.1` 监听并打印本机地址。
要从另一台电脑打开，优先使用 SSH 端口转发（例如
`ssh -L 8888:127.0.0.1:8888 user@robot`，巡线控制台用 8899），或显式传入
`--web-host 0.0.0.0`（也可设 `mission.web_host` / `navigation.web_host`）开放到局域网。
开放后的页面没有用户认证和 TLS，只能在可信隔离网络使用；巡线页面的控制令牌只用于
单一任务所有者协调，不是身份认证。控制台会拒绝带有跨站 `Origin`/`Referer` 或
`Sec-Fetch-Site: cross-site` 的来源对写入/控制接口的请求；这降低跨站请求风险，但不能替代身份认证和网络隔离。
任务运行时不要在同一浏览器中访问不可信网站，也不要把开放到局域网的页面暴露给不受信网络。

### 无硬件仿真 Demo

不需要机器人、RealSense 相机或 GPU 即可运行完整任务：

```bash
./run.sh demo                             # 浏览器打开 http://localhost:8888/
./run.sh demo --cycles 1 --web-port 0     # 运行一轮，不开网页控制台
```

`demo` 会选择运动学模拟的 TRON2 与合成的腕部 RGB-D 相机（`drivers/sim/`），两者共享
同一个仿真世界。任务、靠近、姿态、抓取和投放使用与真机相同的代码，只有驱动以及
[config/default.yaml](config/default.yaml) 中的 `sim.overrides` 不同。仿真使用 CPU
OpenCV 检测器（`detection.tennis`），真机仍使用 YOLO（`detection.yolo`）；把
`sim.seed` 设为整数可重复球位。可选的第三人称 3D 视图需要
[environment.yml](environment.yml) 中的 `mujoco`，首次使用会下载固定提交的 TRON2
模型（约 50 MB）。仿真适合验证任务流程的端到端改动，不能代替真机实跑。

### 普通臂 ServoP 协议

按**实车安装的控制器版本**选择，不按 WF/SF 机型推断。普通臂和 WBT 共用话题，但 WBT 使用世界坐标。
连接及重连时程序通过 `request_yg_get_control_mode` 只读确认 `separate`；无法确认或处于 WBT 时拒绝启动，
不会代替操作者切换模式。任务运行期间不要从其他程序切换控制模式。

| `robot.tron2.servo_pose_protocol` | `request_get_yg_arm_pose` 反馈 | `request_yg_servop` 输入 |
|---|---|---|
| `base_link`（默认） | 整机 `base_Link` 绝对位姿 | 整机 `base_Link` 绝对位姿 |
| `mixed` | 整机 `base_Link` 绝对位姿 | 相对 `prepare_ee_pose` |
| `prepare` | 相对 `prepare_ee_pose` | 相对 `prepare_ee_pose` |

三者都使用 `[x, y, z, qw, qx, qy, qz]`。`pose` 输出的 `Wire xyz,wxyz` 是原始反馈；
`TCP / arm base` 是本工程使用的机械臂基座坐标。若机器人**已经处于标准准备姿态**，可对照：

- `prepare` 的原始反馈约为 `[0, 0, 0, 1, 0, 0, 0]`。
- `base_link` 和 `mixed` 的原始位置 WF 约为 `[0.248598, 0, 0.498349]` m，SF 约为 `[0.254598, 0, 0.498349]` m。
  **仅看反馈不能区分这两版**，须核对控制器的 ServoP 输入定义。
- 正确换算后两种机型的准备位置均约为 `[0.238598, 0, 0.229199]` m。
  新协议仅在收发时减去或加回 `robot.tron2.arm_mount_xyz`，不再叠加准备位姿或旋转。
  手眼标定、抓取限位和相机投影仍使用机械臂基座；不要把安装偏移再加进手眼补偿。

`mixed` 需要准确的 `prepare_ee_pose`。旧配置未指定新字段时保留 `apply_prepare_offset` 的兼容行为
（`true` 为 `prepare`，`false` 为旧版原样透传）；迁移时移除旧字段，不能同时配置两者。
`robot.tron2.max_cartesian_velocity` 限制阻塞插值和跟踪目标的线速度；动作完成仍按实测反馈判定。

---

## 4. 网球检测

检测使用 Ultralytics YOLO 模型，实现在 [utils/yolo_tennis.py](utils/yolo_tennis.py)，
由 [utils/yolo_utils.py](utils/yolo_utils.py) 的 `load_yolo` 加载，依赖 `ultralytics`（已加入 `environment.yml`）。
模型路径由 `detection.yolo.model` 指定（默认 `models/tennis_0904_best.pt`），支持 detect / segment / OBB 模型
（`.pt`/`.onnx`/`.engine`）。分割模型用实例掩膜求抓取深度，纯检测框模型用框内切椭圆。

Ultralytics YOLO 的许可证为 AGPL-3.0；`ultralytics` 软件包和随仓库提供的训练权重不属于本仓库的 Apache-2.0 授权范围。见[许可证与第三方声明](#10-许可证与第三方声明)与 [NOTICE](NOTICE)。

参数集中在 `config/default.yaml` 的 `detection.yolo`：

| 参数 | 说明 |
|------|------|
| `model` | 模型路径，相对项目根目录或绝对路径 |
| `classes` | 只保留这些模型类别名；`null` 保留全部 |
| `class_name` | 输出类别统一改名，需与 `mission.target_class` 匹配；`null` 保留模型类别名 |
| `imgsz` / `iou` / `max_det` / `device` / `half` | 推理参数；`device: null` 自动选择。`half` 仍控制 FP16，新版 Ultralytics 自动使用 `quantize` 参数，无需改配置 |
| `roi_side_margin_ratio` | 左右**各**排除的画面宽度比例，`0.10` 表示保留中间 80%；范围 `[0, 0.5)`，`0` 或不配置关闭 ROI。球的完整检测框必须在 ROI 内。所有识别阶段（含腕部抓取和预览）生效，修改后重启进程。 |
| `reject_edge` | 丢弃贴画面边缘的框 |

`detection.conf_threshold` 是 YOLO 模型置信度阈值。`reject_edge: true` 时贴着画面边缘的球会被丢弃，因为轮廓不完整时中心和尺寸不可靠。

ROI 在 `max_det` 截断前过滤整个候选，不裁图、不改变检测与深度坐标。
网页相机/观察/腕部/抓取快照，以及独立检测预览会显示黄色 ROI 框、
压暗的左右忽略区和保留宽度百分比。关闭 ROI 后不再显示；原始录像保持不变。

**现场调参**：`./run.sh detect` 只在本机桌面打开 OpenCV 窗口，**不提供 `/vision` 页面**；无桌面的 SSH 会话不能使用这个窗口。`/vision` 由网页控制台提供：`dry-run`、`grasp`、`demo` 的调试页（默认 `http://127.0.0.1:8888`）和 `route` 的巡线控制台（默认 `http://127.0.0.1:8899`）。如果显式开放了局域网访问，改用主机 IP。调节只对当前进程有效，确认合适后把数值写回配置文件。

只有相机、没有机器人时，可用 `./run.sh dry-run --web-port 8888` 打开 8888 调试页，再通过 SSH 端口转发打开 `/vision`；它不连接 TRON2，所以适合只调曝光和白平衡。需要同时观察机器人姿态时再用 `grasp`，但 `grasp` 可能驱动底盘和机械臂。

`camera.auto_exposure_setpoint` 可选地设置 D405 自动曝光的目标亮度；当前值和实测
说明见 [config/default.yaml](config/default.yaml)。它要求 RealSense 高级模式已启用，
且彩色与深度共用传感器；不支持时明确报错，手动曝光时忽略此项。安全停止并重启相机
业务后生效；设为 `null` 只是不修改设备当前值。恢复运动任务前，用 `./run.sh detect`
检查亮处、暗处的球以及深度效果。

**光照变化时漏检**：先用 `./run.sh detect` 同时检查亮处、暗处的球以及无球背景，再恢复运动任务。
降低 `conf_threshold` 可找回低置信度的球，但会增加误识别；过曝发白或白平衡导致的偏色，
仍需结合真实画面调整相机。

**白平衡**：自动白平衡会随日光变化改变球的色相。`camera.auto_white_balance: null`（默认）
不改设备当前设置；`true` 强制自动；`false` 锁定为 `camera.white_balance_k`（D405：2800–6500 K，步长 10）。
先在 `/vision` 页面实时试值，再手动写入配置并重启相机业务；锁定色温会改变色相，之后须重新检查识别效果。

---

## 5. 手眼标定

**`calib` 会自动移动机械臂。** 运行前清空机械臂周围和上方，移开人员与杂物并握好急停；整个过程不要触碰标定板或机械臂。程序会让腕部绕标定板做小幅平移、倾斜，并尝试约 26 个位姿；不可达的位姿会被跳过，退出时仍可能收臂，按上文「停止与异常退出」处理。

1. **摆放标定板。** 按 100% 比例打印 [aruco100x100.pdf](aruco100x100.pdf)（`DICT_4X4_50`，目标标记 ID 0），将纸板平放在固定台面或地面上，图案朝上并固定，避免反光、折弯或被手臂遮挡。用卡尺量黑色边框的**外边**长度，填入 `calibration.aruco.marker_length_m`；该长度直接按比例影响手眼平移结果。

   ```text
   摆放示意（不按比例）：

        腕部相机/夹爪（朝下）
               │
               ▼
       ┌─────────────────┐
       │    ▣ ArUco 板    │  平放、固定、完整入镜
       └─────────────────┘
   ```

   起始姿态下应能完整看到标记；相机距标记建议在约 0.5 m 内。太远或灯光/反光导致深度与 PnP 距离偏差过大时，程序会打印比例警告，但仍可能记录该样本；只有明显不合理的距离才拒绝样本。移动标定板后须重新采集，不能只移动板而沿用旧样本。
2. **运行。** 执行 `./run.sh calib`。程序先在起始视野等待标记，然后自动遍历位姿并采样；输入 `q`、`c` 或网页上的 Finish 可提前结束并求解。至少需要 5 个有效样本，建议 15 个以上；样本数量显示在终端和网页上。
3. **判断是否合格。** 采集结束后日志会打印旋转 RMS、平移 RMS 和样本旋转跨度。只有全部质量门限通过才会写入 `config/calibration/realsense_d405/hand_eye.npz`：样本间旋转跨度至少 25°、旋转 RMS 不超过 3°、平移拟合 RMS 不超过 20 mm，且解出的相机平移长度不超过 0.30 m。任一不合格、样本不足或求解异常时，终端会显示原因，**已有的标定文件保持不变**。
4. **实机复核。** 上述门限只是防止明显错误，不构成精度保证。写入后先清场，在低速、手握急停的条件下实际抓取一次；仍有固定偏差时，才微调 `calibration.hand_eye_compensation_m` 的 x / y / z（米）。

标定与实际抓取要求有效的控制器 TCP 反馈。缺少反馈时，只有只读 `pose` 可以用 `pyAgxArm`
估算并显示法兰位姿，不能当作 TCP。旧 `prepare` 协议未配置准备位姿时，也需要该库推算参考位姿。

---

## 6. 抓取任务（`grasp`）

入口为 [scripts/squat_grasp.py](scripts/squat_grasp.py)。自主抓取和巡线共用 [靠近](grasping/approach.py)、[下蹲与起身](grasping/posture.py) 和 [连续拾取](grasping/pickup.py) 流程。主要配置在 `mission`：

| 配置 | 说明 |
|------|------|
| `watch_joints` | 观察姿态下的机械臂关节角 |
| `detect_on_frames` / `detect_window_frames` | 连续若干帧看到球才开始动作 |
| `approach` | 视觉伺服靠近；`enabled: false` 时底盘不动，球必须已经在下蹲后的可达范围内 |
| `posture` | SF 分步升降和俯仰参数；`posture.wf` 为 WF 独立站跪参数 |
| `drop_joints` | 投放姿态 |
| `drop_alternate_side` | 默认 `true`：首次按配置的 J1 符号投放，每次松爪后左右换侧，其余关节不变。同一任务跨下蹲轮次保持顺序，新任务重置；失败或跳过投放不换侧。优先于随机模式。 |
| `drop_random_side` | 旧随机 J1 正负号模式，默认 `false`，仅关闭交替时生效。两项均为 `false` 或不配置则保留原符号。 |
| `repeat` | 抓完后回到观察状态继续 |
| `crouched_pick.enabled` | 一次下蹲连续抓取、投放附近目标，不限制数量；设为 `false` 或不配置则只尝试一次，但仍在站起前投放 |
| `crouched_pick.next_target_timeout_s` | 回观察位后寻找下一颗球的时间窗口；必须为有限正数（当前值见 `config/default.yaml`） |
| `web_port` / `web_host` / `web_record` | 调试网页端口（0 关闭）、监听地址（默认 `127.0.0.1`；`0.0.0.0` 为显式局域网开放，安全条件见「网页控制台」）和运行录像（默认关闭，开启 `web_record.enabled` 后保存到 `captures/runs/`） |

抓取位姿参数在 `grasp_pipeline.grasp`（预抓取偏移、插入深度、最低高度、夹爪朝向等）。

`grasp_pipeline.grasp.min_base_x_m` 限制机械臂基座坐标系的前向距离：
球的位置或加入插入/类别偏移后的最终抓取 TCP 的**基座 X 小于配置值**时拒绝抓取，
等于阈值允许；不使用相机深度、三维距离，也不会把不安全位置强行改成边界位置。
选球时过滤过近候选，仍可选择其他安全候选；没有可选目标而存在安全拒绝时立即结束本次尝试，
不会一直蹲着等待检测超时。巡线锁定目标不会改抓其他球。
阻塞抓取和跟踪抓取共用此限制；跟踪中发现目标越界会停止伺服，不能当成丢失目标后盲抓。
日志/网页显示拒绝原因。缺少基座变换时不允许实际抓取；纯感知 `dry-run` 不验证此距离。
旧配置未设置此项或设为 `null` 时保留原行为。修改后须安全停止并重启任务。
**此配置值不是已验证的碰撞边界**：须按实机本体、夹爪尺寸、标定误差及姿态留足余量，
此检查不覆盖整条机械臂轨迹、收臂或投放，也不替代控制器防碰撞和急停。

`grasp_pipeline.grasp.roi`（`left` / `right` / `top` / `bottom`，腕部画面四边各排除的比例，
取值 `[0, 1)`，全为 `0` 关闭）限制蹲下后可选的球：抓取点（球心像素）在框外的候选标为无效，
继续选其他球，不会因此直接结束拾取。只作用于蹲姿腕部相机选球（`grasp` 与 `route`），
不影响站立观察/靠近；可选跟踪中的重检测不受限。网页 `wrist` 画面以青色框显示，可用 `dry-run` 调整。

默认 `grasp_pipeline.grasp.tracking.enabled: false`：下蹲到观察位后，选定一颗球，
一次求解其机械臂基座坐标和抓取朝向，再直接移动、合爪、收臂；机械臂运动期间不重新检测、
不更新抓取目标，避免多个球互相干扰。网页实时画面仍可更新，但只作预览。
完成投放并回到观察位后，才重新定位下一颗。`grasp` 和 `route` 共用此设置，
抓取前的底盘视觉靠近保持不变。此模式不会追随定位后滚动的球。
如需恢复机械臂边识别边跟踪，可显式设为 `true`。配置在启动时加载，已运行的任务需安全停止后重启；
不会自动热更新。

`grasp` 和 `route` 默认左右交替投放：首次按配置的 `drop_joints` 符号投放，
每次完成投放后下一次翻转 J1；旧的 `drop_random_side` 仅在关闭交替时显式启用。
`drop_joints: null` 仍跳过投放位移动。启用任一模式前，请确认左右两侧均无障碍物，
包括蹲姿下机械臂扫过的低处空间。

常用参数：`--display`（本地预览窗口）、`--web-port <端口>`（`0` 关闭网页）、`--grasp-timeout <秒>`、`--config <路径>`。

### 精确靠近与后退调整

`grasp` 和巡线拾取共用 `mission.approach.control`。设置 `stop_bottom_ratio` 时启用
2D 靠近，对齐检测框底边，不依赖深度。`bottom_far_tolerance_ratio` /
`bottom_near_tolerance_ratio` 定义 `stop_bottom_ratio` 两侧的到位带；未设置或为
`null` 的一侧沿用 `bottom_tolerance_ratio`。比例越小表示越远；这些是画面高度比例，
不是实际距离。`arrive_frames` 决定到位所需的连续对齐帧数。

进入到位带后立即停止前进/后退，转向仍可对准。启用 `strict_arrival` 时，越线后
须在同一侧带外连续看到 `stop_line_restart_frames` 帧才重新前进或后退；直接跨过
整个带也会先停车确认。丢球、缺帧或回到带内会清零计数，带外等待不算到位。
深度模式（`stop_bottom_ratio: null`）使用 `target_distance_m` /
`distance_tolerance_m`，沿用相同确认逻辑。

- `forward_slowdown_enabled` 选择 2D 前进控制方式：关闭时，到位带前请求
  `max_forward_mps`，入带即发零速度；开启时使用下方的 PD/斜坡。后退纠偏在两种
  模式下都有效。
- `forward_kp` 非 null 时，2D 速度控制为 PD：`forward_kp`、`forward_kd`、
  `forward_kd_filter_s`；设为 `null` 时使用 `slow_zone_ratio` 斜坡。输出下限为
  `min_forward_mps`，上限为 `max_forward_mps` / `max_reverse_mps`；微分项可以
  刹车但不能让底盘反向。转向仍为 `yaw_gain` 比例控制。
- `strict_arrival` 还使用转向迟滞（`yaw_start_tolerance`）、短暂缺帧滑行
  （`coast_frames`）和加速度限制（`max_accel_mps2`、`max_yaw_accel_rps2`）。
  `deadzone_mps` / `yaw_deadzone_rps` 非零时会把小修正抬高到死区之上。
- 连续看不到目标超过 `lost_timeout_s` 会提前放弃靠近（0 关闭）；总靠近超时为
  `mission.approach.timeout_s`。巡线锁定、丢失停止、走廊边界和运动授权在后退
  纠偏期间仍然有效；一次下蹲连续捡球期间底盘不移动。

`mission.approach` 下各键的当前数值和实测调参说明在
[config/default.yaml](config/default.yaml) 的注释中。配置只在启动时加载；修改后须
安全停止并重启任务。足式底盘对频繁开关/反向的短指令可能原地踏步；请同时调整
死区、迟滞和加速度限制，不要照搬其他机器人的旧值。**倒车前确认后方无障碍并准备
急停；腕部相机不提供后方避障。** `dry-run` 和 `detect` 只检查感知，不能验证停车
或姿态安全。

### WF / SF 自动选择下蹲方式

`grasp` 和 `route` 共用 `navigation.ros2.robot_type`（默认 `auto`）。纯视觉模式从已有的
TRON2 连接读取 `accid`，不启动 ROS 2。若配置了 `robot.tron2.accid` 则优先使用它。
识别不到底盘时不会尝试猜测动作；核实机型后可显式指定 `WF` 或 `SF`。已识别的身份与指定机型冲突时拒绝拾取。

| 机型 | 下蹲和观察 | 收臂后起身 |
|---|---|---|
| WF 轮足 | 发 `request_wf_stand_kneel` 的 `kneel`；跪下/复位俯仰/低头等待及 `body_pitch_rad` 由 `mission.posture.wf` 配置；然后把机械臂移至观察位 | 发 `stand` 并等待 `mission.posture.wf.stand_dwell_s`；不发送高度步进 |
| SF 平足 | 机械臂移至观察位的同时用 `request_base_height` 下蹲；步数、每步等待和 `body_pitch_rad` 由 `mission.posture` 配置 | 按实际完成步数向上恢复，每步等待 `mission.posture.stand_dwell_s` |

WF 站跪回包须与请求 GUID 匹配且 `result` 为 `success`。这只表示控制器接受了请求，不表示已经到位。
`robot.tron2.posture_timeout_s` 控制回包超时；`mission.posture.wf` 控制上述稳定等待和俯仰角。
跪下超时或被拒不会切换到 SF 指令或继续抓取；因机器人可能已经动作，仍会先收臂再尝试站起。
站起后第一次关节动作若断线或收到 `fail_invalid_cmd`，驱动可在 `robot.tron2.arm_reacquire_timeout_s`
窗口内重连机械臂（设为 `0` 关闭）。这不会重新启动导航任务。

首次换机型时，请在急停就绪、周边清空的条件下核对姿态稳定时间及抓取高度。`dry-run` 不驱动机器人，不能验证实际下蹲动作。

### 一次下蹲连续捡球

原地拾取流程：**靠近一次 → 下蹲一次 → 观察 → 抓取 → 收臂 → 左右交替投放 → 收臂 → 回观察位找下一颗**。
连续捡球期间底盘不移动，每次重新使用腕部图像和当前机械臂位姿求解。结束后先确认收臂，再恢复俯仰、站起。

- SF 默认下蹲完成即发低头指令；指令返回且机械臂到达观察位后，立即用腕部相机识球，有有效抓取点就捡，不等满超时。
  如现场需要留出稳定时间，可调 `mission.posture.pitch_delay_s`（低头前）和 `pitch_dwell_s`（低头后），当前值见 [config/default.yaml](config/default.yaml)。
- 第一次找球使用 `mission.grasp_timeout_s`（`grasp` 可用 `--grasp-timeout` 覆盖），
  后续使用 `crouched_pick.next_target_timeout_s`。这个时间只限制检测窗口，后续抓取跟踪和运动仍使用各自超时。
- 窗口内没有有效目标、一次抓取失败或收到停止请求，即结束本轮连续拾取。
  已完成的投放仍计数，最后一次没有目标不代表整轮失败。停止后不再启动新的投放或抓取。
- 收臂、投放位移动、回观察位任一步失败都会报错并进入姿态恢复；投放位未到达时**不会盲目松爪**。
  起身仍以收臂成功为前提。
- `mission.repeat` 控制是否重复整个“下蹲—起身”循环，不限制蹲姿拾取数量。
  默认循环运行的 `grasp` 在靠近时丢球或超时，只会停下底盘，不会下蹲或退出任务。
  等待 `cycle_delay_s` 后原地重新观察，重新确认目标才移动。手动停止或硬件报错不会触发重试。
  设置 `mission.repeat: false` 时，靠近失败仍结束任务。
  关闭 `crouched_pick.enabled` 可恢复每次下蹲只尝试一次。`dry-run` 仍只进行一次感知，不启动机器人。

计数表示抓取、投放指令完成次数，不是传感器确认的球数：TRON2 夹爪没有夹持反馈。
无人值守运行前，请在急停就绪的情况下验证蹲姿下左右两个投放方向。

### Cycle 提速

整轮速度由 `config/default.yaml` 控制，本 README 不再抄录当前数值。主要配置组：

- `mission.approach.control`：底盘前进/转向上限、增益、到位带、迟滞、加速度限制和靠近超时。
- `mission.posture` / `mission.posture.wf`：SF/WF 下蹲、俯仰和稳定等待。
- `robot.tron2.joint_speed_rad_s` / `robot.tron2.speed_percent`：观察、收臂、投放等关节动作。
- `grasp_pipeline.grasp.move_duration_s` / `grasp_pipeline.grasp.tracking`：非跟踪笛卡尔动作时长和腕部跟踪限制。
- `robot.gripper.tron2.settle_s`、`mission.camera_switch_delay_s`、`mission.cycle_delay_s`：夹爪、相机切换和周期间隔等待。
- `navigation.ros2.profiles`：巡线行走限速，与拾取分开。

各键旁的 YAML 注释记录了实测历史和调参方向。每次只改一组，停止/重开任务后在空旷
区域、急停就绪条件下验证。指令速度不等于实测整轮吞吐量，也不等于已验证的硬件上限。
早期调参表保存在 [开发记录](docs/development-notes.md) 中，仅作历史参考，可能和当前配置不同。

---

## 7. 网页手绘巡线拾取（`route`）

`route` 和 `route-start` 必须运行在机器人 Orin NX 上；导航栈与本项目的 conda 环境都装在这台 NX 上，程序在本机启动导航栈。控制台默认只监听本机，远程访问见上文「网页控制台」。

现场操作请按 [标准启动 SOP](docs/route-startup-sop.md) 执行：
包含首次部署、日常启动检查、网页操作、正常退出及常见故障处理。

### 三种巡线拾取方式

| 模式 | 路线来源与开关 | 实际拾取规则 |
|------|----------------|--------------|
| 普通巡线（默认） | 网页手绘路线；`navigation.route_pickup.enabled: false`，不需要画拾取区 | 沿路线行驶时由相机发现并确认目标后停车，再用普通视觉靠近/下蹲抓取。不按地图距离筛选，球不必在路线附近；不启用走廊目标锁定。 |
| 手画路线走廊拾取 | 网页手绘路线，并设 `navigation.route_pickup.enabled: true`，配合 `half_width_m` | 相机、深度、手眼/TCP 与新鲜定位把球换到地图坐标；只考虑距**原始路线**左右各 `half_width_m` 内的球，按底盘中心水平距离由近到远逐球拾取。 |
| 全场扫描 | 网页画拾取区并点「全场扫描」；使用 `navigation.court_scan`，不需要打开 `route_pickup.enabled` | 先抬臂扫描全场、投影网球并生成路线；执行时路线只作找球参考，当前视野内发现球即停车，按当前视野就近拾取，不限制球在拾取区内或距路线 1 m。 |

一条路线带有拾取区时按全场扫描规则执行；`route_pickup.enabled` 只控制手绘路线的走廊拾取。画定禁区用于规划路线，不是偏离路线拾球时的实时避障。

巡线导航使用 LimX 开源 [tron2-navigation-ros2](https://github.com/limxdynamics/tron2-navigation-ros2)
（运行在机器人 Orin NX `10.192.1.3` 的 ROS 2 Humble 上）：RoboSense 雷达驱动 → FAST-LIO 定位 →
PCT 全局规划 → SCAN-Planner 局部规划（实时避障）。用其 `./install.sh full-nx` 编译，
检出路径填在 `navigation.ros2.navigation_root`。FAST-LIO 和 PCT 分别来自 GPL 伴随仓库
`tron2-navigation-fastlio-gpl`、`tron2-navigation-pct-gpl`，作为独立进程运行，不属于本仓库。

- 网页按地图自行启停导航栈（`run_fast_lio_navigation_humble.sh`，显式传入 `LOCALIZATION_MAP` /
  `PCT_TOMOGRAM`，`CHASSIS_OUTPUT_MODE=off`、`START_PAUSED=true`）；导航栈自带的底盘 WebSocket 桥保持关闭。
- ROS 2 经子进程桥 [navigation/ros_bridge.py](navigation/ros_bridge.py) 访问：source `/opt/ros/humble/setup.bash`
  后用系统 `/usr/bin/python3` 运行，conda 环境从不导入 `rclpy`。订阅 `/pose_stamped`、`/sdk_cmd_vel`；
  发布 `/pct_path`（手绘路线加密后作为 SCAN 参考路径）、`/scan_planner/pause`（电平触发）、
  `/navigation/cancel` 和 `/initialpose`。`ROS_DOMAIN_ID` 默认 26（`navigation.ros2.domain_id`）。
- SCAN 的 `/sdk_cmd_vel` 只经唯一运动门 [RouteMotionGate](route/motion.py) 通过 TRON2 WebSocket
  `request_twist` 下发，且须 `--allow-motion` 和网页明确确认。存在第二个 `/sdk_cmd_vel` 订阅者
  （如带底盘桥运行的 LimX `navi.sh nav`）时拒绝运动。
- [NavRouteClient](navigation/client.py) 与 [RouteExecutor](navigation/executor.py) 执行各段：
  离 A 超过 `approach_threshold_m` 时先前往 A、去程、回程、端点停留、往返，暂停后回到原线段。
  安全门禁：任务租约、位姿新鲜度（`pose_timeout_s`）、位姿时间戳年龄（`pose_stamp_age_limit_s`，
  雷达时钟未与 NX 同步时可设 `null` 关闭）、SCAN 速度超时（`cmd_timeout_s`）→ 零速、
  导航栈/桥接退出 → 故障；不自动恢复。

巡线拾取与纯视觉模式共用下蹲流程。WF 跪下和站起期间，速度门释放底盘，暂停发送速度指令。
入口为 `./run.sh route`，在 8899 控制台提供专用路线页面（默认仅本机监听）。

完整流程：网页选图定位 → 点选折线、设速、确认 → 巡线检测 → 发现球后暂停并确认停车 →
视觉靠近/下蹲抓取投放/收臂起身 → 检查定位和姿态 → 回到原有序线段继续。支持单程、
有限往返和持续往返；仅就地投放。

巡线找球按相机新帧运行，每帧识别后不额外等待 50 ms。每累计约 1 秒实际检测时间，
终端（`route-start` 的 `web.log`）输出 `[RouteScan]`：`fps` 为巡线检测帧率，
`frame_wait_ms`、`detect_ms`、`cycle_ms` 分别为每帧平均取帧等待（含复制）、检测（含前后处理）及整轮耗时。
未运行检测的时间以及停车抓取时间不计入，不代表网页预览帧率。

### 全场扫描前置条件与拾取边界

全场扫描不是单纯的地图计算：确认扫描前，机器人会连接机械臂/腕部相机，把手臂抬到
`navigation.court_scan.scan_joints` 的高位并停留采样，然后再尝试降到观察位。**启动前必须清空机械臂
上方和两侧、移开人员，并握好急停；确认该 6 关节姿态在实车上可达且不会碰撞。**

以下参数程序只会检查“是否配置”，不会替你判断数值是否正确，必须在实车上确认：

- `navigation.court_scan.scan_joints`：6 个抬臂关节角。默认配置是一个高位俯视姿态；换机、换夹爪或
  改变相机安装后要重新确认可达性，不要沿用别台机器的姿态。
- `navigation.court_scan.ground_z_in_body_m`：地面相对定位本体原点的高度（通常为负）。
  **必须在站立姿态实测，不能直接沿用默认的 `-0.72` 占位值**；远处低角度视线对误差很敏感，5 cm
  误差在 10 m 外可造成约 0.3 m 的水平投影误差。它还会直接影响扫描出的路线。
- `navigation.court_scan.planner.robot_radius_m`：底盘中心到外轮廓的最大距离，用于初始规划时给
  拾取区和禁区留余量。当前默认值为 `0`，等于没有确认外廓余量；必须按实车测量后填写。
- 机器人需站在球场长边、保持站立并已获得稳定定位；扫描要求有效的眼在手标定、TCP 反馈和
  新鲜地图姿态。距离由彩色视线与配置的地面求交得到，不使用腕部深度。定位丢失、手眼标定缺失或任一关节不可达时，扫描会报错并停止。

扫描结束后先尝试降回 `mission.watch_joints`，再按关闭流程退出；不要把“扫描完成”当成机械臂已收臂。

**全场扫描**：框只用于初次选球和规划，规划路线仍须在按 `robot_radius_m` 内缩的框内。
执行时路线只作找球参考：前往起点、对齐、往返、回线和端点停留时，一帧检测到目标类别就先暂停导航。
停车后仍须用有效深度稳定定位并锁定目标才会靠近；不因球在框外、未在初次扫描中出现或距路线超过 1 m 而跳过。
捡完继续找当前视野内最近的球；本轮结束后恢复原路线，下一帧即可再次触发。没有全局或同位置重试冷却，
持续可见但不可抓的目标可能导致反复停车。定位失效仍停车，人工暂停和路线完成不会自动启动拾取。
请给框内外都留出安全空间。画定禁区用于规划路线，不是偏离路线捡球时的实时避障。

**手画路线走廊拾取**（`navigation.route_pickup.enabled: true`）：默认关闭；开启后才使用下述原路线走廊。
此拾取模式覆盖 `mission.target_priority` 和蹲姿连续拾取设置，即使前者为 `centered`，
巡线拾取也按底盘水平实际距离选最近球，全程锁定，逐球起身后重新排序。

1. 在站姿观察视野中，仅保留有有效深度、且位于**原始确认折线左右各 1 m** 内的球。
   通过相机内参、现有手眼标定、机械臂 TCP 和新鲜完整地图姿态换算到 map 坐标，
   按球到当前底盘中心的**水平米制距离**由近到远排序，不按画面居中、置信度或单独光轴深度排序。
   无深度不回退到“凭图像向前走”；候选数量、无深度/越界数量和排序距离会显示在视觉状态中。
2. 锁定一颗后才靠近；靠近和腕部抓取定位时都匹配同一 map 目标，不因为另一颗球更居中而切换。
   丢失、匹配歧义或目标离开走廊会停止本次靠近。默认腕部定位成功后固定抓取位姿，
   伸手期间不再检测；若显式启用机械臂跟踪，仍匹配同一目标且不以目标丢失作为盲目提交依据。
3. 每颗球单独执行“靠近 → 停稳 → 下蹲 → 抓取 → 原有投放 → 收臂起身”。
   **复用 `mission.drop_joints`，默认 `drop_alternate_side: true`，左右交替而非随机投放。**
   是否真正投到身上的筐仍取决于已标定的原投放动作，左右两侧扫掠/投放空间都必须安全。
4. 起身后重新观察当前视野，按当前位置重新排序剩余合规球，继续下一颗；
   无球、失去锁定或靠近受边界限制时结束本轮并回到原路线。成功投放逐颗计数。
   刚尝试过的位置短时抑制，避免立即重复追同一颗；匹配范围内无法区分的球不冒险替换目标。
5. 1 m 限制作用于**底盘中心**，不是车身外轮廓。参照线始终是原路线，不随每次拾取位置平移。
   启动时中心需在走廊软边界内；初始前往 A 或正在回线时不插入捡球。
   运动门每次发送移动命令前检查新鲜位姿、路线身份、预测轨迹；
   靠近将越界时先发零速并结束靠近，真实中心已越界或定位失效时故障停车。
   回线仍保留原 route_id、方向、线段，不重新从 A 开始。

页面蓝色带是允许的中心走廊（宽度由 `navigation.route_pickup.half_width_m` 决定），绿色仍是名义预计搜索覆盖，两者不同。
`stop_margin_m` / `prediction_s` 用于提前拦截软件命令，当前值见 `config/default.yaml`；
**这不是物理防越界保证**，实际定位误差、底盘制动惯性及控制延迟必须现场验证，必要时缩小半宽/速度。
`arm_base_in_body` 明确表示手眼“机械臂基座”到导航“机身坐标”的安装变换，当前保持原工程的同基座约定；
若实际安装不同，必须填入测量值，不可把机械臂坐标直接当 map 坐标。

修改走廊拾取配置后，正常停任务并重启 `./run.sh route --allow-motion`、
刷新页面、重新取得控制权和确认路线即可生效，不自动恢复旧任务。

### 启动概览

首次部署（导航工作区、conda 环境、建图）和日常网页操作按
[标准启动 SOP](docs/route-startup-sop.md) 执行；本节只保留启动边界。

```bash
cd tron2_visual_grasp
./run.sh route-start             # 预检、启动网页；导航栈由网页按地图启动
./run.sh route-start --check     # 只读检查，不启动
./run.sh route-start --no-motion # 网页不能授权实车任务
```

- 启动前停掉其他占用雷达或自行定位的服务；预检不杀其他进程。
- 启用实车权限时网页先预热 YOLO；相机、动作驱动和机械臂只在网页明确启动实车任务后初始化。
  `--check`、离线模式和 `--no-motion` 不加载模型。
- 退出前先在网页停止任务，再在启动终端按一次 `Ctrl+C`；日志在
  `captures/route-start/<本次目录>/`，失败的进程不会自动重启，旧运动许可不会恢复。
- 检查通过不代表定位已收敛；`route-start` 不会自动启动任务或机器人运动。

网页操作以实际页面和 SOP 为准；**只有网页明确启动实车任务后才初始化腕部相机、连接动作驱动并准备机械臂/夹爪。**
不要在网页之外另开 LimX `navi.sh` 会话，它不能与网页同时控制路线。

地图预览只由本地文件生成，不修改定位原图，也不放宽控制器限制；缩略图可能省略细小特征，不能据此证明通路安全。
绿色层是名义覆盖范围，不证明实际检测、找球成功或碰撞安全。页面控制令牌不是用户认证，远程访问和信任边界见上文
[网页控制台](#网页控制台)。缩略图和端口复用细节移到[开发记录](docs/development-notes.md)。

### 定位、避障与机型

**定位**：页面「设置初始位姿」工具在机器人所在位置按下、朝机器人朝向拖动；未设置时用
`navigation.ros2.default_initial_pose`。「使用此图定位」按所选地图启动导航栈、发送 `/initialpose`，
并在 `localization_timeout_s` 内等待 ICP 匹配成功；「重发位姿」重新发送初始位姿。

**实时避障**：`navigation.ros2.obstacle_avoidance`（默认 `true`）与页面「实时避障」勾选框在定位时生效，
切换会重启导航栈。关闭时不检测人员/障碍物，导航栈将线速度限制在 0.60 m/s 以内。

**机型**：`navigation.ros2.robot_type: auto|WF|SF` 选择轮足（WF）或平足（SF）。`auto` 读取机器人经
`ws://10.192.1.2:5000` 推送的底盘身份（accid，如 `WF_TRON2A_xxx` / `SF_...`），若配置了 `robot.tron2.accid` 则用它。
各机型限制在 `navigation.ros2.profiles.{WF,SF}`：`max_linear_mps`（同时限制网页路线速度）、
`max_angular_rps`、`max_reverse_mps`、`allow_lateral`、`base_yaw_offset_deg`（60 为 LimX TRON2 取值）
和 `stack_env`（传给启动脚本的额外环境变量）。SF 数值是保守初值。

### 巡线地图

项目地图目录为 `config/nav_maps/<名称>/`：`limx.yaml` + `limx.pgm`（网页预览，
`config/drawn_routes` 中的路线按地图名保存）和 `nav.yaml`（`localization_pcd` 与 tomogram 路径）。

```bash
./run.sh nav-map list
./run.sh nav-map add <地图> [--force]  # 登记 LimX navi.sh 建的地图
./run.sh nav-map check <地图>          # 重新评估预览与 PCD 的对齐
```

`add` 登记用 LimX `./navi.sh map/save/pct` 建的地图（`fast_lio_<名称>` 文件），并从 PCD 生成预览 PGM。

### 暂停、停止与恢复边界

- 发现球：先输出零速度、暂停 SCAN（`/scan_planner/pause`），运动门交接后由视觉靠近接管底盘。
- 抓取返回后结束视觉速度流，回到原路线的原线段继续。
- 人工暂停不会自动恢复；点击“确认继续”才继续。停止撤销路线许可，需要重新确认。
  软件停止是协作式停止，正在执行的抓取会尝试安全收臂/姿态恢复，不等同于硬件急停。
- 当前 `navigation.ros2.browser_heartbeat_required: false`：页面关闭、刷新或心跳丢失
  **不结束已启动的健康任务**，本机监督者继续检查并续租。2 秒只用于页面控制权的活跃判断；
  原页面断开超过 2 秒后，新页面可点击“取得控制权”接管，旧令牌随即失效，不清空路线/拾取计数。
  没有开始的 READY 任务不会因此自动启动，人工暂停也不会因重连自动继续。
  设为 true（或省略配置）恢复页面心跳超时终止任务的旧行为。
- SDK 断开、导航栈/桥接退出、位姿过期、相机没有新帧、姿态恢复失败、任务阶段超时或任务租约失效仍停止任务；
  不靠旧图像/旧速度继续巡线，不自动从 fault 恢复。**关网页不再是停止方式**：
  正常结束应点“停止”，危险时使用硬件急停。
- `RouteMotionGate` 是底盘速度的唯一写入者，在 SCAN 输出与视觉靠近间切换，两者都沿用 `request_twist`。
  其他独立遥控/导航/SDK 客户端仍必须隔离或由已验证的硬件仲裁处理。
  软件零速不替代硬件制动、命令超时和急停验收。

配置位于 `navigation.ros2`（完整注释见 [config/default.yaml](config/default.yaml)）：

- `navigation_root` / `ros_setup` / `system_python` / `domain_id`：导航工作区、ROS 2 环境脚本、
  桥接用系统 Python 和 `ROS_DOMAIN_ID`。
- `pose_timeout_s` / `pose_stamp_age_limit_s` / `cmd_timeout_s`：位姿新鲜度、位姿时间戳年龄和 SCAN 速度超时。
- `localization_timeout_s` / `stack_startup_timeout_s` / `stack_stop_timeout_s`：定位匹配及导航栈启停等待。
- `task_lease_timeout_s`：任务监督者续租期限；心跳线程不能自行授权。
- `browser_heartbeat_required`：是否因浏览器心跳丢失而结束任务（当前值见 `config/default.yaml`）。
  此项不关闭本机任务监督、导航/SDK/相机看门狗。
- `map_catalog` / `route_directory`：项目地图目录和路线草稿目录。
- `handoff_timeout_s`：等待路线暂停、导航与拾取交接底盘的确认期限。
- `pickup_timeout_s`：准备/拾取阶段的监督超时；不会沿用无限等待来持续续租。

```bash
# 只读 JSON 诊断：工作区问题、导航进程、地图目录；不发送任何命令。
./run.sh route-status
./run.sh route-status --seconds 3   # 另外监听实时话题 3 秒

# 离线网页：可查看本地地图、绘线和保存草稿；不启动 ROS 2/相机/执行器。
./run.sh route --offline
```

每次重启 Python 后，应刷新网页并重新点“取得控制权”；旧页面令牌不属于新进程。
仅刷新浏览器时，若当前页面策略为 false，等待原页面控制租约失效后即可重新取得控制权，
任务本身继续运行。未取得控制权的页面不能修改任务，不会自动申请运动权限。

只允许一套定位向 `/pose_stamped` 发布：不要在网页之外另开其他雷达驱动/定位服务或
LimX `navi.sh` 会话。用 `route-status` 检查残留的导航进程。

**默认不授权实车**：必须同时具备 `--allow-motion`、本次网页确认、唯一的 `/sdk_cmd_vel` 消费者
以及新鲜的位姿/租约。缺一项都不启动。dry-run 使用真实定位，不模拟机器人移动。
浏览器检查不能证明实车跟踪、拾取恢复、硬件停车和整机 CPU，这些仍须现场验收。

---

## 8. 目录结构

```
config/default.yaml      全部参数（唯一配置来源）
calibration/             ArUco 位姿、自动采样与手眼标定求解
drivers/camera/          相机驱动（RealSense）
drivers/robot/           TRON2 驱动、反馈与运动学
drivers/sim/             无硬件仿真：运动学 TRON2、合成相机、可选 MuJoCo 3D 视图
utils/                   YOLO 检测、抓取几何、坐标变换与配置工具
grasping/                共用的视觉靠近、下蹲、腕部抓取与投放
navigation/              导航客户端、路线分段、ROS 2 子进程、地图登记与 WF/SF 机型适配
route/                   巡线任务、路线文件、全场扫描与路径规划
route/backend.py         巡线目标选择与抓取衔接
route/motion.py          RouteMotionGate，巡线时底盘速度的唯一写入者
web/                     抓取调试页、巡线控制台和共享的图像、状态、事件、视觉调参
models/                  随仓库提供的 YOLO 权重（tennis_0904_best.pt）
tests/                   离线单元测试（CI 使用）
docs/                    启动 SOP 与文档图片
THIRD_PARTY_LICENSES/    第三方许可声明
config/nav_maps/         巡线地图目录（预览 + PCD/tomogram 路径）
scripts/                 各命令的入口脚本
run.sh                   启动器
```

---

## 9. 常见问题

| 现象 | 处理 |
|------|------|
| 连接 TRON2 超时 | 检查 `robot.tron2.robot_ip` / `port`，主机需与机器人在同一网段 |
| 识别不到网球 / 误识别 | 在本地桌面用 `./run.sh detect` 观察，或运行 `./run.sh dry-run` 后在网页的 `/vision` 调整曝光和白平衡；再调整 `detection.conf_threshold` 或更换 YOLO 模型（`detection.yolo.model`）。`detect` 只有本机 OpenCV 窗口，不提供网页，SSH 无桌面时用不了 |
| 标定时提示 `Marker not in view` | 把标定板移到相机视野内 |
| 抓取位置整体偏移 | 重新标定，或调整 `calibration.hand_eye_compensation_m` |
| 球在边缘时不触发 | 正常行为：贴边的球会被丢弃，靠近后会重新识别 |
| 找不到 conda 环境 | 用 `conda env create -f environment.yml` 创建，或设置 `TRON2_PYTHON=/path/to/python`（兼容旧变量 `REBOT_PYTHON`） |
| 存在第二个 `/sdk_cmd_vel` 订阅者导致巡线运动被拒 | 停掉其他 LimX `navi.sh nav` 会话/底盘桥；只有网页可消费 SCAN 输出 |
| `route-start` 提示已有雷达/导航进程在运行 | 停掉其他导航栈或雷达驱动服务后重试 |

---

## 10. 许可证与第三方声明

除 [NOTICE](NOTICE) 中列明的第三方组件和资产外，本项目自有源码与文档采用
Apache License 2.0 许可；见 [LICENSE](LICENSE) 与 [NOTICE](NOTICE)。

相机驱动、手眼标定和抓取几何的部分代码衍生自 Seeed Studio 的
[reBot-DevArm-Grasp](https://github.com/Seeed-Projects/reBot-DevArm-Grasp)（MIT）。
涉及的文件、版权署名和上游许可全文记录在
[THIRD_PARTY_LICENSES/reBot-DevArm-Grasp-MIT.txt](THIRD_PARTY_LICENSES/reBot-DevArm-Grasp-MIT.txt)。

网球检测使用 [Ultralytics YOLO](https://github.com/ultralytics/ultralytics)，其许可证为
GNU Affero General Public License v3.0（AGPL-3.0）；Ultralytics 也提供单独的商业许可。
`ultralytics` 软件包和随仓库提供的训练权重 `models/tennis_0904_best.pt`（其内嵌元数据带有
AGPL-3.0 声明）不属于本仓库的 Apache-2.0 授权范围。详见 [NOTICE](NOTICE) 与
https://www.ultralytics.com/license。

## 支持与贡献

- **状态**：由 LimX Dynamics 作为开源示例维护，社区支持按尽力而为原则提供，不保证响应时间。
- **问题、需求与咨询**：请在[本仓库提交 issue](https://github.com/limxdynamics/tron2_visual_grasp/issues)，并附上当前 commit、机器人型号和固件以及相关日志。
- **安全问题**：请勿公开提交 issue，按 [LimX Dynamics 安全政策](https://github.com/limxdynamics/.github/blob/main/SECURITY.md) 报告。
- **贡献**：请先阅读本仓库的[本地贡献指南](CONTRIBUTING.md)，其中说明环境、测试和拉取请求流程；也请参阅[组织级贡献指南](https://github.com/limxdynamics/.github/blob/main/CONTRIBUTING.md)。超出小修复的改动请先创建 issue 讨论。
- **测试与 CI**：安装章节中的离线测试和 Ruff 正确性检查会在每次 push 和 pull request 时由 GitHub Actions 运行；涉及运动的修改还应在真机上检查 `./run.sh dry-run` 与 `./run.sh detect`。
- **社区与商务合作**：加入[微信开发者社区](https://github.com/limxdynamics/limxdynamics/blob/main/doc/wechat_qr.png) 或联系 [opensource@limxdynamics.com](mailto:opensource@limxdynamics.com)。
