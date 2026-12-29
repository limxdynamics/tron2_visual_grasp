# TRON2 Tennis Ball Pickup

<p align="center">
  <img src="docs/media/banner_yolo.png" alt="TRON2 visual grasping: TRON2 reaches for a tennis ball with a wrist camera" width="100%">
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

Autonomous tennis ball pickup for the TRON2 robot. A wrist RealSense D405 finds balls with
an Ultralytics YOLO model, the robot visual-servos up to the ball, squats, then picks and
drops nearby balls while crouched before standing up. The route mode (`route`) follows a
web-drawn route with the LimX open-source ROS 2 navigation stack and pauses to pick up
balls it finds along the way.

This release has been verified on a real robot.

<p align="center">
  <img src="docs/media/demo.gif" alt="Recorded example of TRON2 picking up several tennis balls in the simulation demo" width="800">
  <br><sub>Hardware-free simulation: run the same mission with <code>./run.sh demo</code>.</sub>
</p>

```mermaid
flowchart LR
    A[Route / watch] --> B[Ball detected]
    B --> C[Visual-servo approach]
    C --> D[Squat]
    D --> E[Wrist-camera grasp pose]
    E --> F[Grasp + retract]
    F --> I[Drop while crouched + return to observe]
    I -->|Next valid target| E
    I -->|No target or grasp failed| J[Retract + stand]
    J --> A
```

> **Part of the TRON2 open-source ecosystem.** Start with the [TRON2 quick start](https://github.com/limxdynamics/limxdynamics/blob/main/doc/quickstart.md#tron2).

## Related LimX Dynamics projects

| Project | What it is |
|---------|------------|
| [tron2_env](https://github.com/limxdynamics/tron2_env) | Gym-style TRON2 runtime: WebSocket transport, motion control, multi-camera observation |
| [tron2_openpi](https://github.com/limxdynamics/tron2_openpi) | OpenPI (π0.5) policy serving and fine-tuning for TRON2 manipulation |
| [TRON2_YG_LAB](https://github.com/limxdynamics/TRON2_YG_LAB) | Isaac Lab RL training for TRON2A with 6-DoF arm and gripper |
| [tron2-robot-description](https://github.com/limxdynamics/tron2-robot-description) | URDF / MJCF / USD models for TRON2A |

---

## 1. Hardware

| Component | Model |
|-----------|-------|
| Robot | TRON2 (upper-layer WebSocket API, factory default `10.192.1.2:5000`; override `robot.tron2.robot_ip` / `port`) |
| Gripper | AgxGripper |
| Camera | Intel RealSense D405 (wrist, USB 3.0) |
| Host | Ubuntu 22.04 (x86_64 or Jetson) for standalone robot tasks; the D405 must be attached to that host |
| Route pickup | Robot Orin NX (factory default `10.192.1.3`) with ROS 2 Humble, a built [tron2-navigation-ros2](https://github.com/limxdynamics/tron2-navigation-ros2), and this project's conda environment; `route` and `route-start` run on the NX |

`grasp` can use a separate x86_64/Jetson host only when the D405 is attached to that host and it can reach TRON2; the hardware-free `demo` runs on any Ubuntu 22.04 host with this project's environment installed. `route` and `route-start` must run on the robot's Orin NX because they start the ROS 2 navigation stack locally.

If the camera hits permission errors on first use, install Intel's udev rules for RealSense devices and replug the camera:

```bash
sudo curl -fsSL -o /etc/udev/rules.d/99-realsense-libusb.rules \
  https://raw.githubusercontent.com/IntelRealSense/librealsense/v2.58.4/config/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Do not use a blanket `chmod` on `/dev/bus/usb`; it opens every USB device and does not survive replugging.

The TRON2 upper-layer endpoint uses plain `ws://` without TLS or client
authentication. The addresses above are LimX's publicly documented factory
defaults, not deployment secrets; override `robot.tron2.robot_ip` and
`robot.tron2.port` to match your network. Keep the robot network on an isolated,
trusted segment and never expose this endpoint to the internet.

---

## 2. Installation

```bash
git clone https://github.com/limxdynamics/tron2_visual_grasp.git
cd tron2_visual_grasp
conda env create -f environment.yml
```

`run.sh` uses the `tron2_visual_grasp` env defined by `environment.yml` under the current conda base (`$CONDA_EXE`, else `CONDA_BASE`, default `~/miniconda3`); it still recognizes the legacy `pickpicktron2` env as a fallback. Set `TRON2_PYTHON=/path/to/python` (legacy alias `REBOT_PYTHON`) to use another interpreter.

Install a Linux conda distribution first if conda is not already available; on Jetson it must be the aarch64 build (for example Miniforge).

On Jetson, the generic PyPI `torch` dependency pulled in by `ultralytics` is not a JetPack CUDA build. For GPU inference, or if the default wheel cannot be installed, follow [NVIDIA's PyTorch for Jetson instructions](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html) for your JetPack release and make sure the project environment imports that PyTorch build. CPU inference and the hardware-free `./run.sh demo` do not require CUDA.

### Offline tests

After creating the environment, run the hardware-free checks:

```bash
for test_file in tests/test_*.py; do
  ./run.sh shell "${test_file}"
done
```

GitHub Actions runs the complete suite and a narrow Ruff correctness check on every push and pull request. To run lint locally: `conda activate tron2_visual_grasp && python -m ruff check .`. See [CONTRIBUTING.md](CONTRIBUTING.md) for development and pull-request guidance.

---

## 3. Quick start

Launch everything with `./run.sh <command>`, never `python scripts/...` directly.

**No hardware? Start with the demo.** `./run.sh demo` runs the same pickup mission with a simulated TRON2 and wrist camera (CPU OpenCV detector) and opens the console at `http://localhost:8888/`; add `--cycles 1 --web-port 0` for one headless cycle. See [Hardware-free demo](#hardware-free-demo).

> **Check the ServoP protocol before enabling motion.** The [default configuration](config/default.yaml)
> targets the current separate-arm controller. Older and transitional releases require a different
> `robot.tron2.servo_pose_protocol`. A mismatch can turn the very first hold packet into a move.
> Use the read-only `./run.sh pose` first. Never probe the protocol by commanding motion.
> This check is **for the real robot only**; `demo` uses simulated hardware and never connects to the controller.

> ⚠️ `dry-run`, `grasp --dry-run`, `demo`, `vision`, `pose`, `detect`, `route-status`, `nav-map`, `route --offline`, `route-start --check` and `route-start --no-motion` do not drive the robot. Other commands or option combinations may move the base or arm; keep the emergency stop in hand. `shell` runs an arbitrary script, so whether it moves depends on that script.

| Command | Purpose |
|---------|---------|
| `pose [--watch] [--config PATH]` | Print wire feedback, joints and converted pose (read-only) |
| `detect` | Local-desktop camera + YOLO preview; left-click samples depth. It opens no web page and cannot be used from a desktop-less SSH session |
| `home [--pose park\|ready\|watch] [--open-gripper] [--config PATH]` | Move the arm to `park` (default stow), `ready` (observe pose), or `mission.watch_joints`; `--open-gripper` opens the gripper first |
| `calib [--config PATH]` | Automatically collect ArUco samples and solve hand-eye calibration; moves the arm |
| `dry-run` | No TRON2 connection and no hand-eye calibration; skips the approach arrival gate and performs one camera-only detection/candidate pass. It does not validate calibration, a base-frame grasp point or motion safety |
| `vision [--web-port PORT] [--web-host HOST]` | Camera and web `/vision` preview only for exposure/white-balance tuning; no robot connection, no detection, and the page stays open with or without a ball |
| `grasp` | Watch in place → approach → squat and grasp → stand up, repeating |
| `demo [--cycles N] [--web-port PORT]` | Hardware-free simulation: the same watch → approach → squat → grasp → drop → stand mission with simulated TRON2 and wrist camera |
| `route-status [--seconds N]` | Read-only route diagnostics as JSON (workspace, navigation processes, map catalog, optional live topics) |
| `route [--offline] [--allow-motion]` | Web-drawn route pickup; offline preview or explicitly permitted task execution |
| `route-start [--check] [--no-motion]` | One-command preflight and web startup; the web app starts the navigation stack per map. `--check` inspects and starts nothing; `--no-motion` disallows real-motion authorization |
| `nav-map list\|add\|check` | Manage the route map catalog in `config/nav_maps/` |
| `shell <script>` | Run any script in the project environment |

Recommended first-run order:

```bash
./run.sh demo          # 1. no-hardware simulation
./run.sh pose          # 2. robot is reachable
./run.sh detect        # 3. balls are detected reliably on the local desktop
./run.sh dry-run       # 4. camera detection and camera-frame candidates only; not calibration
./run.sh calib         # 5. hand-eye calibration (required once; moves the arm)
./run.sh grasp         # 6. real grasp in a clear area with the emergency stop ready
./run.sh route-start   # 7. route pickup (see below)
```

Current parameter values are in [config/default.yaml](config/default.yaml); this page describes behavior and intentionally does not duplicate tuning numbers. Historical tuning records are in [development notes](docs/development-notes.md).

`dry-run` **is not a hand-eye calibration check**: it does not connect to the robot, load the hand-eye result under `config/calibration/`, solve a grasp pose in the arm-base frame or apply `min_base_x_m`. It skips the visual approach/arrival gate, **but it still waits for a target in the watch camera**, then performs one wrist-camera candidate pass and exits. If no target ever appears, it waits on the watch view until Stop or Ctrl+C. It checks the camera image, detections and camera-side geometry only; calibration accuracy, the base-frame grasp point and motion safety still require a cleared area, the emergency stop and a low-speed real-robot test.

For exposure/white-balance tuning use `./run.sh vision`: it opens only the camera and web page, does not detect or connect to the robot, and stays open with or without a ball in view.

### Terminology

| Term | Meaning here |
|------|--------------|
| ServoP | TRON2's streaming Cartesian pose request (`request_yg_servop`). This project normally uses the `separate` arm mode; see the protocol table above for frame conventions. |
| WBT | TRON2 whole-body control mode. It shares some arm topics but uses world coordinates; this project accepts only `separate` and refuses to start in WBT. |
| accid | Robot identity string reported by the TRON2 controller (for example `WF_TRON2A_xxx` or `SF_...`), used to identify WF/SF chassis type. It is not a firmware version. |
| SCAN | The route navigation stack's SCAN-Planner local planner, which publishes `/sdk_cmd_vel`. It is unrelated to this project's “full-court scan” arm-raised ball search. |
| Dry-run | Two different things: `./run.sh dry-run` skips the approach and runs one camera-only pass without a robot; the route page's Dry-run uses real localization to run the task state machine without chassis-motion authorization or grasp hardware. |
| WF / SF | Wheel-Foot and Sole-Foot TRON2 configurations, with separate posture and navigation-profile settings. |

### Stopping and abnormal exits

`Ctrl+C` raises `KeyboardInterrupt`, and the mission/calibration scripts unwind through their `finally` blocks before exiting. Arm-driving entry points install a SIGTERM handler, so a normal `kill <PID>` triggers the same cleanup path; repeated SIGTERMs are ignored while cleanup is running. Robot cleanup calls `Tron2Driver.end()` with its default setting in grasp and calibration, which may try to fold the arm to the configured park joints. **The arm can therefore keep moving during shutdown; stay clear and keep the emergency stop ready.** Exceptions that pass through the same cleanup also try to park the arm; errors during cleanup are printed and may leave devices open.

A hard kill (`kill -9`), an abrupt SSH disconnect/hangup, or loss of power/network can bypass cleanup entirely. The program then does not send stop or park commands; the remaining safeguards are the controller's command-stream timeout/hold behavior and the hardware emergency stop, and the arm is not guaranteed to be folded. SIGTERM handling cannot make these ungraceful exits safe. The route launcher catches `SIGINT`/`SIGTERM` to stop the web service and navigation stack gracefully, but hard kills and broken SSH sessions have the same limitation.

### Web consoles

`dry-run`, `grasp`, `demo`, `vision`, `calib`, `route`, and `route-start` serve HTTP consoles only on
`127.0.0.1` by default and print the loopback URL. To view one from another
machine, either forward the port over SSH (`ssh -L 8888:127.0.0.1:8888 user@robot`,
use 8899 for the route console) or explicitly expose it with `--web-host 0.0.0.0`
(or `mission.web_host` / `navigation.web_host`). Exposed pages have no user
authentication or TLS; use them only on a trusted isolated network. The route
ownership token coordinates one operator and is not authentication. Console
write/control endpoints reject cross-site browser requests identified by
`Origin`/`Referer` or `Sec-Fetch-Site: cross-site`. When bound to loopback it
also accepts only Host `localhost` or `127.0.0.1`, reducing DNS-rebinding risk.
LAN mode still relies on network trust; these checks do not replace authentication.
Do not browse untrusted sites in the same browser while a task is running, and
do not expose a LAN-enabled console to an untrusted network.

### Hardware-free demo

Run the full mission without a robot, RealSense camera, or GPU:

```bash
./run.sh demo                             # web console at http://localhost:8888/
./run.sh demo --cycles 1 --web-port 0     # one cycle, no web console
```

`demo` selects a kinematic TRON2 and a synthetic wrist RGB-D camera
(`drivers/sim/`), which share one simulated world. The mission, approach, posture,
grasp, and drop code is the same as a real run; only the drivers and the
`sim.overrides` block in [config/default.yaml](config/default.yaml) change. The demo
detects balls with the CPU OpenCV detector (`detection.tennis`), while real runs keep
using YOLO (`detection.yolo`). Set `sim.seed` to an integer to repeat ball placement.

The optional third-person 3D view needs MuJoCo (`mujoco` in
[environment.yml](environment.yml)) and downloads the pinned TRON2 model (~50 MB) on
first use. The demo is useful for checking mission-flow changes end to end, but it is
not a substitute for a real-robot run.

### Separate-arm ServoP protocol

Select the protocol from the controller **installed on the robot**, not from WF/SF.
Separate and WBT modes share topics, but WBT uses world poses. On each connection the
driver queries `request_yg_get_control_mode` and requires `separate`. It never switches
the controller. Do not switch modes from another client during a mission.

| `robot.tron2.servo_pose_protocol` | `request_get_yg_arm_pose` feedback | `request_yg_servop` target |
|---|---|---|
| `base_link` (default) | Absolute TRON2 `base_Link` | Absolute TRON2 `base_Link` |
| `mixed` | Absolute TRON2 `base_Link` | Relative to `prepare_ee_pose` |
| `prepare` | Relative to `prepare_ee_pose` | Relative to `prepare_ee_pose` |

All use `[x, y, z, qw, qx, qy, qz]`. `pose` prints `Wire xyz,wxyz` and the project's
`TCP / arm base` pose. If the robot is **already in the standard prepare pose**:

- `prepare` reports approximately `[0, 0, 0, 1, 0, 0, 0]` on the wire.
- `base_link` and `mixed` report approximately `[0.248598, 0, 0.498349]` m on WF and
  `[0.254598, 0, 0.498349]` m on SF. **Feedback cannot distinguish these two versions.**
  Check the controller's ServoP input contract.
- Both chassis should yield `[0.238598, 0, 0.229199]` m in the arm frame. For `base_link`,
  the driver subtracts `robot.tron2.arm_mount_xyz` on input and adds it on output.
  It does not apply the prepare translation or rotation. Calibration, clearance limits and
  camera projection keep the arm frame. Do not add the mount again to hand-eye compensation.

`mixed` requires an exact `prepare_ee_pose`. Old files without the selector retain
`apply_prepare_offset` behavior (`true`: `prepare`, `false`: legacy pass-through).
Remove the old flag when migrating. `robot.tron2.max_cartesian_velocity` limits
interpolation and tracking targets. Arrival still requires feedback.

---

### Web route pickup (`route`)

`route` and `route-start` must run on the robot's Orin NX with the navigation stack
and this project's conda environment installed there; they start the stack locally.
The console is loopback-only by default; see [Web consoles](#web-consoles).

**Language note:** Runtime diagnostics are in English. The route web console and
its parameter labels are still Chinese-only; the UI labels quoted below are the
Chinese text.

#### Three route pickup modes

| Mode | Route source and switch | Pickup rule |
|------|-------------------------|-------------|
| Ordinary route (default) | Draw the route in the web page; `navigation.route_pickup.enabled: false`, no pick area needed | While following, the camera confirms a target, the route pauses, and the normal visual approach/squat/grasp runs. Targets are not filtered by map distance and need not be near the route; corridor target locking is off. |
| Hand-drawn corridor pickup | Draw the route and set `navigation.route_pickup.enabled: true` with `half_width_m` | Camera, depth, hand-eye/TCP and fresh localization project the ball into map coordinates. Only balls within `half_width_m` of the **original route** are considered, and they are picked nearest-first by horizontal base-centre distance. |
| Full-court scan | Draw a pick area and press “全场扫描”; uses `navigation.court_scan`, not `route_pickup.enabled` | Raises the arm, scans and generates a route. See the next section for prerequisites, authorization and pickup boundaries. |

A route with a pick area follows full-court-scan rules; `route_pickup.enabled` only controls the hand-drawn corridor mode. Drawn no-go zones guide planning, not reactive collision avoidance during off-route pickup.

Route pickup uses the LimX open-source
[tron2-navigation-ros2](https://github.com/limxdynamics/tron2-navigation-ros2) stack
(ROS 2 Humble on the robot's Orin NX, `10.192.1.3`): RoboSense LiDAR driver → FAST-LIO
localization → PCT global planner → SCAN-Planner local planner with real-time obstacle
avoidance. Build it with its `./install.sh full-nx` and set its path in
`navigation.ros2.navigation_root`. FAST-LIO and PCT come from the GPL companion
repositories `tron2-navigation-fastlio-gpl` and `tron2-navigation-pct-gpl`; they run as
separate processes and are not part of this repository.

- The web app starts/stops the stack per map itself
  (`run_fast_lio_navigation_humble.sh` with explicit `LOCALIZATION_MAP`/`PCT_TOMOGRAM`,
  `CHASSIS_OUTPUT_MODE=off`, `START_PAUSED=true`). The stack's own chassis WebSocket
  bridge stays off.
- ROS 2 is reached through a subprocess bridge, [navigation/ros_bridge.py](navigation/ros_bridge.py),
  run with the system `/usr/bin/python3` after sourcing `/opt/ros/humble/setup.bash`;
  the conda env never imports `rclpy`. It reads `/pose_stamped` and `/sdk_cmd_vel` and
  publishes `/pct_path` (the drawn route densified as SCAN's reference path),
  `/scan_planner/pause` (level-triggered), `/navigation/cancel` and `/initialpose`.
  `ROS_DOMAIN_ID` defaults to 26 (`navigation.ros2.domain_id`).
- SCAN's `/sdk_cmd_vel` reaches the base only through the single motion gate
  [RouteMotionGate](route/motion.py), via the TRON2 WebSocket `request_twist`, after
  `--allow-motion` and explicit web confirmation. A second `/sdk_cmd_vel` subscriber
  (e.g. LimX `navi.sh nav` with its bridge) blocks motion.
- [NavRouteClient](navigation/client.py) and [RouteExecutor](navigation/executor.py)
  run the legs: approach to A when farther than `approach_threshold_m`, outbound, return,
  endpoint dwell, round trips, and rejoining the original segment after a pause.
  Safety: task lease, pose freshness (`pose_timeout_s`), pose stamp age
  (`pose_stamp_age_limit_s`; `null` disables it when the LiDAR clock is not synced with the NX),
  SCAN command timeout (`cmd_timeout_s`) → zero velocity, stack/bridge exit → fault.
  There is no automatic recovery.

Recommended everyday entry:

```bash
./run.sh route-start
```

Preflight checks that the navigation workspace is built, no stray LiDAR/navigation
processes are running and the web port is free;
it then runs the web app and waits for the bridge. It never localizes or starts motion:
use the web flow. Keep the launcher terminal open; Ctrl+C stops the web app, which stops
the stack. Logs are in `captures/route-start/<run>/`. Failed processes are not
auto-restarted. After normal shutdown, the same web port can be reused immediately.

Any other service that runs its own LiDAR driver or localization must be stopped
before startup; preflight refuses to start while such processes are alive.
`--check` inspects configuration/processes only and starts nothing; `--no-motion` omits
real-motion permission.

For operator startup, shutdown and troubleshooting, follow the
[standard startup SOP (Chinese)](docs/route-startup-sop.md).

**Localization.** In the page, the "设置初始位姿" tool sets the initial pose (press at
the robot's position, drag toward its heading; otherwise
`navigation.ros2.default_initial_pose` is used). "使用此图定位" starts the stack for the
map, sends `/initialpose` and waits for the ICP match up to `localization_timeout_s`;
"重发位姿" re-sends the pose. Refresh the browser and acquire control again after
restarting Python; old tokens cannot control the new process.

**Obstacle avoidance.** `navigation.ros2.obstacle_avoidance` (default `true`) and the
web checkbox "实时避障" are applied when localizing; switching restarts the stack.
With it off, people and obstacles are not detected and the stack caps linear speed
at 0.60 m/s.

**Robot type.** `navigation.ros2.robot_type: auto|WF|SF` selects wheel-foot (WF) or
sole-foot (SF). `auto` reads the chassis identity (accid such as `WF_TRON2A_xxx` /
`SF_...`) that the robot pushes over `ws://10.192.1.2:5000`, or `robot.tron2.accid` if
set. Per-type limits live in `navigation.ros2.profiles.{WF,SF}`: `max_linear_mps` (also
caps the web route speed), `max_angular_rps`, `max_reverse_mps`, `allow_lateral`,
`base_yaw_offset_deg` (60 = LimX TRON2 value) and `stack_env` (extra launcher
environment). The SF values are conservative defaults.

**Maps.** The project catalog is `config/nav_maps/<name>/`: `limx.yaml` + `limx.pgm`
(web preview; routes in `config/drawn_routes` are keyed by map name) and `nav.yaml`
(`localization_pcd` and tomogram paths).

```bash
./run.sh nav-map list
./run.sh nav-map add <map> [--force]  # register a LimX navi.sh map
./run.sh nav-map check <map>          # re-score preview/PCD alignment
```

`add` registers a map built with LimX `./navi.sh map/save/pct` (`fast_lio_<name>` files)
and generates a preview PGM from the PCD.

```bash
./run.sh route-status                          # read-only JSON diagnostics
./run.sh route-status --seconds 3              # plus live topic listening
```

The `route` command serves the route editor on port 8899 (loopback only by default):
map localization, ordered
points, numeric speed, save/load, outbound/round trips, explicit start, pause/resume and
stop. Hardware is created only after the user confirms a real task. On detection, the
mission pauses the route, waits for the motion gate to hand over and fresh observed
stationarity, runs existing approach/pick/drop/stand logic, and rejoins the same route
segment. Manual pauses and faults do not automatically resume. Balls are only dropped
locally in this mode.

Active route scanning waits for a new camera frame without an extra delay after detection.
The `[RouteScan]` line in the terminal (`web.log` for `route-start`) reports active detection FPS
and mean frame wait, detector (including pre/postprocessing), and complete scan cycle times in ms.
Skipped scans and pickup time are excluded; this is not browser preview FPS.

The page is a full-screen map (drawing tools top-left, wrist-camera picture-in-picture
bottom-right) with a side panel: **Task** guides 1 localize → 2 plan route (hand-drawn
or full-court scan) → 3 run with a "next step" hint, **Params** holds the live runtime
tuning, **Log** shows task events and raw diagnostics. The sticky action bar holds
Dry-run / Start / Pause / Resume / Stop. Right-click or Esc ends drawing; Ctrl+Z undoes.

#### Full-court scan prerequisites and pickup boundary

This is not a map-only calculation. To confirm a scan, the robot connects the arm and
wrist camera, raises the arm to `navigation.court_scan.scan_joints`, dwells to sample,
then tries to lower it to the watch pose. **Before starting, clear the space above and
to both sides of the arm, remove people, keep the emergency stop ready, and verify on
the real robot that the six-joint pose is reachable and collision-free.**

The program only checks that the following values are configured; it cannot know whether
they are correct for your robot:

- `navigation.court_scan.scan_joints`: six raised-arm joints. The shipped value is a high
  downward-looking pose. Re-check reachability after changing robot, gripper or camera mount.
- `navigation.court_scan.ground_z_in_body_m`: ground height relative to the localized body
  origin (normally negative). **Measure it while standing; do not blindly reuse the
  shipped `-0.72` placeholder.** Far, shallow rays are sensitive: 5 cm of error at 10 m
  can move a projection by about 0.3 m, and it changes the generated route.
- `navigation.court_scan.planner.robot_radius_m`: maximum distance from base centre to
  the outer footprint, used to leave clearance around the pick area and no-go zones during
  initial planning. The shipped value is `0`, meaning no footprint clearance has been verified;
  measure it for the actual robot.
- With the robot standing on the long side of the court, localization must be stable. Scanning
  requires valid eye-in-hand calibration, TCP feedback and a fresh map pose; it projects color
  detections using the configured ground plane rather than wrist depth.
  Loss of localization, missing calibration or an unreachable scan joint stops the scan.
- **Real-robot authorization:** when starting with `./run.sh route`, pass `--allow-motion` and
  confirm the scan in the web page; without authorization the scan button/API is rejected.
  `route-start` allows real motion by default but still requires a per-scan web confirmation.

At the end the arm tries to return to `mission.watch_joints`; do not treat “scan complete”
as an arm-stowed state. Full-court scans use the drawn area and `robot_radius_m` clearance for initial planning only.
During execution, the first frame with a matching ball pauses navigation, including on the way
to the start, during turns, rejoining and endpoint dwell. Pickup still requires a stable depth
lock, but the ball need not be inside the area or near the route. Scanning resumes without a
cooldown, even for the same ball; a persistent unpickable detection can interrupt the route repeatedly.
The area is not a live geofence: the base can cross its edge without stopping.
Keep space clear on both sides of the edge. Stale localization still stops motion.
Drawn no-go zones guide planning, not reactive obstacle avoidance during pickup.

For hand-drawn routes, `navigation.route_pickup.enabled` (off by default) enables
the route corridor and nearest-first per-ball pickup described below. It overrides
`mission.target_priority` and crouched multi-pick in this mode only; the
`grasp` entry is unchanged. Targets need real aligned depth, intrinsics, hand-eye/TCP and fresh full
map orientation; they are ranked by horizontal metric distance from the base,
not image center, confidence or optical-axis depth. Only targets within `half_width_m`
of the **original confirmed polyline** are considered. A world-space target is
locked during approach and wrist grasp localization; missing/ambiguous targets
do not trigger blind creep. By default, a successful wrist solve fixes the grasp
pose for the entire arm motion without further detection. Explicitly enabling arm
tracking retains the same target lock and disables blind near-field commit.

Each ball gets its own approach/stop/squat/grasp/drop/stand cycle, then the current
view is re-ranked. Batch collection returns to the original route when no eligible
ball remains or an attempt fails/reaches the movement boundary. Existing
`mission.drop_joints` and its side-selection settings are reused, with alternating
sides enabled by default in all mission modes. Both drop directions must be safe
and calibrated for the intended receptacle.

The blue route band (`half_width_m`) constrains the base **center**, not its full footprint.
The motion gate checks fresh poses, route identity and predicted center motion
before every command. Its reference never shifts to the last pickup. The
soft-stop margin and prediction horizon are set by
`navigation.route_pickup.stop_margin_m` / `prediction_s` in `config/default.yaml`.
These are software constraints, not a physical guarantee against overshoot or
localization error.
`arm_base_in_body` must match the measured mounting transform if the arm and
localized body frames differ (the default preserves the existing shared-base
convention). The original route ID, leg and segment are retained on return.

`RouteMotionGate` is the only chassis velocity writer: it switches between SCAN's
route output and the visual approach, both through `request_twist`. It releases the
base during WF kneeling and standing. External independent command sources must still be isolated or
handled by verified hardware arbitration.

```bash
./run.sh route --offline          # local map/draft UI, no ROS 2/camera/actuators
./run.sh route                    # localization and dry-run, no real task permission
./run.sh route --allow-motion     # still requires web confirmation per task
```

Real motion needs the CLI option, per-task web confirmation, a single `/sdk_cmd_vel`
consumer and fresh poses/leases. The configured
`navigation.ros2.browser_heartbeat_required: false` lets a healthy started
task continue when the browser closes, refreshes or disconnects. The 2-second
browser lease still controls who may issue commands: after expiry a new page can
claim ownership, invalidating the old token without resetting the route/count.
Claiming never starts a READY task or resumes a manual pause automatically.
Setting this option to true (also the default when omitted) retains the previous
browser-timeout termination policy. The local task supervisor, task lease, pose and
SCAN command timeouts, SDK watchdog and phase timeout remain in effect.

The task still stops on SDK disconnect, navigation stack/bridge exit, stale poses,
stale camera frames or failed recovery.
**Closing the browser is not a stop command** in the configured mode; use Stop
or the hardware emergency stop as appropriate. Software stop is cooperative
and may finish safe arm/body recovery; it is not a hardware emergency stop.
Remote access and the trust boundary are covered in [Web consoles](#web-consoles).
Map previews are generated locally and do not modify localization maps or relax controller
limits. Thumbnails may omit small features, and the green sector is nominal geometry, not
verified detection or collision proof. Implementation limits for map previews and port reuse
are in [development notes](docs/development-notes.md). Dry-run uses real localization, not
simulated motion; browser checks do not certify real pickup, braking or total CPU.

Ensure only one localization chain publishes `/pose_stamped`: do not run
another LiDAR driver/localization service or a separate LimX `navi.sh` session
alongside the web app.

---

## 4. Ball detection

Detection uses an Ultralytics YOLO model, implemented in [utils/yolo_tennis.py](utils/yolo_tennis.py)
and loaded by `load_yolo` in [utils/yolo_utils.py](utils/yolo_utils.py); `ultralytics` is listed
in `environment.yml`. Point `detection.yolo.model` at the model (default
`models/tennis_0904_best.pt`); detect / segment / OBB models (`.pt`/`.onnx`/`.engine`) are
supported. Segmentation models use the instance mask for grasp depth; box-only models use
the box's inscribed ellipse.

Ultralytics YOLO is licensed under AGPL-3.0; the `ultralytics` package and the included trained weight are not covered by this repository's Apache-2.0 license. See [License and third-party notices](#9-license-and-third-party-notices) and [NOTICE](NOTICE).

Parameters are under `detection.yolo` in `config/default.yaml`:

| Key | Meaning |
|-----|---------|
| `model` | Model path, relative to the project root or absolute |
| `classes` | Keep only these model class names; `null` keeps all |
| `class_name` | Rename every output class; must match `mission.target_class`; `null` keeps the model's names |
| `imgsz` / `iou` / `max_det` / `device` / `half` | Inference parameters; `device: null` selects automatically. `half` still controls FP16; newer Ultralytics uses its `quantize` argument automatically, no config change needed |
| `roi_side_margin_ratio` | Exclude this fraction of image width on **each** side; `0.10` keeps the middle 80%. Range `[0, 0.5)`; `0` or omitted disables the ROI. The entire detection box must fit inside it. Applies to all detection stages, including wrist grasp and previews; restart the process after editing. |
| `reject_edge` | Drop boxes touching the image border |

`detection.conf_threshold` is the YOLO confidence threshold. With `reject_edge: true`, balls touching the image border are dropped, since a clipped silhouette gives an unreliable centre and size.

The ROI filters whole candidates before `max_det`, without cropping the image or
shifting detection/depth coordinates.
Web camera/watch/wrist/grasp-shot panels and the standalone detection preview
show a yellow ROI outline, dimmed ignored sides and the retained width percentage.
Disabling the ROI removes the overlay. Raw recordings remain unchanged.

**Tuning on site**: `./run.sh detect` opens only a local OpenCV window and **does not provide `/vision`**. A desktop-less SSH session cannot use that window. `/vision` is provided by a web console: the `vision`, `dry-run`, `grasp` and `demo` debug page (`http://127.0.0.1:8888`) and the `route` console (`http://127.0.0.1:8899`). For continuous camera-only tuning run `./run.sh vision`: it opens only the camera and web page, never connects to TRON2, runs no detector, and stays open with or without a ball. Forward port 8888 over SSH and open the page. If you explicitly exposed a console to the LAN, use that host IP instead. Changes only last for the running process; copy good values back into the config.

`camera.auto_exposure_setpoint` optionally sets the D405 automatic-exposure
brightness target; the shipped value and measured notes are in
[config/default.yaml](config/default.yaml). It requires enabled RealSense advanced
mode and color sharing the depth sensor; unsupported settings fail explicitly.
Manual exposure ignores this setting. Restart the camera task to apply it; `null`
leaves the device's current target unchanged. Check bright/shaded balls and depth
in `./run.sh detect` before resuming motion.

For lighting-related misses, check bright/shaded balls and empty backgrounds in
`./run.sh detect` before restarting motion tasks. Lowering `conf_threshold` can
recover low-confidence balls at the cost of more false positives. Overexposure or
white-balance colour shifts still need camera tuning using real frames.

Auto white balance moves the ball's hue as daylight changes. `camera.auto_white_balance:
null` (default) leaves the device setting untouched; `true` forces auto; `false`
locks `camera.white_balance_k` (D405: 2800–6500 K, step 10). Try values live on the
`/vision` page first, write them into the config by hand, restart the camera task,
then recheck detection, because the locked colour temperature shifts the hue.

---

## 5. Hand-eye calibration

**`calib` moves the arm automatically.** Clear the area around and above it, keep people and loose objects away, and keep the emergency stop ready. Do not touch the marker or the arm during the run. The wrist orbits and tilts around the marker through roughly 26 candidate poses; unreachable poses are skipped. Shutdown may still stow the arm; follow [Stopping and abnormal exits](#stopping-and-abnormal-exits).

1. **Place the marker.** Print [aruco100x100.pdf](aruco100x100.pdf) at 100% (`DICT_4X4_50`, target marker ID 0), lay it flat on a fixed table or floor with the pattern facing up, and secure it. Avoid glare, folds and occlusion by the arm. Measure the **outer** edge of the black border with calipers and set `calibration.aruco.marker_length_m`; that value scales the hand-eye translation.

   ```text
   Placement sketch (not to scale):

        wrist camera / gripper (looking down)
                     │
                     ▼
         ┌─────────────────┐
         │    ▣ ArUco board │  flat, fixed, fully in view
         └─────────────────┘
   ```

   The full marker should be visible at the starting pose. Keep the camera within about 0.5 m of the marker. Very long range, poor light or glare can make depth/PnP distances disagree; after a large scale mismatch the program prints a ratio warning but may still record that sample. Only a grossly implausible range is rejected. If you move the board, collect a new data set rather than reusing the old samples.
2. **Run it.** Run `./run.sh calib`. The program waits for the marker at the starting pose, then automatically traverses poses and captures samples. Press `q`, `c`, or the web Finish button to finish early and solve. At least 5 valid samples are required; 15 or more are recommended. The sample count is shown in the terminal and web console.
3. **Judge the result.** The final log prints rotation RMS, translation RMS and rotation spread. A result is written to `config/calibration/realsense_d405/hand_eye.npz` only if every quality gate passes: rotation spread at least 25°, rotation RMS at most 3°, translation-fit RMS at most 20 mm, and solved camera-translation length at most 0.30 m. If a gate fails, there are too few samples, or the solve errors, the reason is printed and **the existing calibration file is left unchanged**.
4. **Verify on the robot.** These gates reject obviously bad solves; they are not an accuracy guarantee. After writing the file, clear the area and make a low-speed real grasp test with the emergency stop ready. If a constant offset remains, only then fine-tune x / y / z (meters) in `calibration.hand_eye_compensation_m`.

Calibration and motion require controller TCP feedback. Only read-only `pose` may use
`pyAgxArm` to display a flange estimate when TCP data is absent. The legacy `prepare`
protocol also needs that library if the reference pose is not configured.

---

## 6. Grasp mission (`grasp`)

The entry point is [scripts/squat_grasp.py](scripts/squat_grasp.py). Both standalone and route pickup share the [approach](grasping/approach.py), [crouch and recovery](grasping/posture.py), and [pickup cycle](grasping/pickup.py). Configure them under `mission`:

| Key | Meaning |
|-----|---------|
| `watch_joints` | Arm joints while watching for a ball |
| `detect_on_frames` / `detect_window_frames` | Frames with a ball in view before acting |
| `grasp_target_lock_enabled` | Shipped as `false`: `grasp` and `dry-run` reselect by `mission.target_priority` on every watch frame, and `grasp` also reselects on approach frames. `dry-run` skips approach. With `centered`, another ball can win when it is closer to the image center column. `true` (or an older config without this key) restores image locking. Does not change `route` or wrist grasp selection. |
| `approach` | Visual-servo approach; with `enabled: false` the base never moves and the ball must already be within reach of the squatted arm |
| `posture` | SF height steps and pitch; `posture.wf` contains separate WF kneel/stand timings |
| `drop_joints` | Drop pose |
| `drop_alternate_side` | Default `true`: alternate the sign of J1 after each release, starting with the configured sign; other joints stay unchanged. State persists across squat cycles in one task and resets for a new task. Failed/skipped drops do not advance it. Takes priority over random mode. |
| `drop_random_side` | Legacy random J1 sign selection, default `false`. Used only when alternation is disabled. If both options are `false` or omitted, preserve the configured sign. |
| `repeat` | Return to watching after each cycle |
| `crouched_pick.enabled` | Keep grasping/dropping nearby targets in one squat, without a count limit; `false` or omitted makes one attempt, still dropping before standing |
| `crouched_pick.next_target_timeout_s` | Detection window after returning to observe for the next ball; must be positive and finite (current value in `config/default.yaml`) |
| `web_port` / `web_host` / `web_record` | Debug page port (0 disables it), listen address (`127.0.0.1` by default; `0.0.0.0` is an explicit LAN opt-in; see [Web consoles](#web-consoles) for the security conditions), and recording (disabled by default; enable `web_record.enabled` to save to `captures/runs/`) |

Grasp-pose parameters (pre-grasp offset, insertion depth, minimum height, jaw orientation) are under `grasp_pipeline.grasp`.

`grasp_pipeline.grasp.min_base_x_m` rejects balls or final grasp TCP poses whose
**arm-base X is below the configured minimum**, including insertion/class offsets.
Equality is allowed; this is neither camera depth nor 3D range, and unsafe poses
are rejected, not clamped. Near-body candidates are excluded before selection,
so another safe ball can be chosen; if none can be selected and a safety rejection
occurred, the attempt ends immediately rather than waiting crouched for timeout.
Route target locks remain in force. Blocking and tracking grasps
share the guard; a rejected tracking target stops servoing instead of triggering
a blind lost-target commit. Logs/web status explain the rejection. Actual grasps
require a base transform; perception-only `dry-run` cannot validate clearance.
Omitting the setting or using `null` preserves legacy behavior. Safely stop and
restart tasks after edits. **This setting is not a validated collision
boundary**: allow for body/gripper dimensions, calibration error and posture.

`grasp_pipeline.grasp.roi` (`left` / `right` / `top` / `bottom`, fractions of the
wrist frame excluded on each side, each in `[0, 1)`; all `0` disables it) limits
which balls the crouched grasp may pick. A candidate whose grasp point (ball
centre pixel) lies outside the box is marked invalid and another ball is tried,
so an out-of-ROI ball never ends the pickup by itself. It applies only to the
crouched wrist-camera selection (`grasp` and `route`), not to watching/approach;
re-detections during optional tracking are not filtered. The box is drawn in cyan
on the web `wrist` view; tune it with `dry-run`.
This is not whole-arm trajectory, retraction or drop collision checking and does
not replace controller collision protection or an emergency stop.

The default `grasp_pipeline.grasp.tracking.enabled: false` selects one ball after
squatting into the observe pose, solves its base-frame grasp position/orientation
once, then moves directly, closes the gripper and retracts. No detections or goal
updates occur during arm motion, avoiding switches between nearby balls. The live
web camera may still update for preview only. A new ball is localized only after
dropping and returning to observe. This setting is shared by `grasp` and
`route`; the base's visual approach is unchanged. This mode does not follow
a ball that rolls after localization. Set the flag to `true` explicitly to restore
arm tracking. Configuration loads at startup: safely stop and restart an existing
task to apply the change; there is no hot reload.

The shipped configuration alternates drop sides in `grasp` and `route`: the first
release uses the configured `drop_joints` sign, and each completed release flips J1
for the next one. The legacy `drop_random_side` mode is an explicit opt-in only when
alternation is disabled. `drop_joints: null` still skips the drop move. Keep both
sides clear, including the low crouched arm sweep, before enabling either mode.

Common options: `--display` (local preview windows), `--web-port <port>` (`0` disables the page), `--grasp-timeout <s>`, `--config <path>`.

### Precise approach and reverse correction

`grasp` and route pickup share `mission.approach.control`. Setting
`stop_bottom_ratio` selects the 2D approach, which aligns the detection-box bottom
instead of relying on depth. `bottom_far_tolerance_ratio` and
`bottom_near_tolerance_ratio` define the arrival band around `stop_bottom_ratio`;
a side that is omitted or null falls back to `bottom_tolerance_ratio`. Smaller
ratios mean farther away. These are image-height ratios, not metric distances.
`arrive_frames` sets how many aligned frames are required.

Entering the band stops translation immediately; yaw can still align. When
`strict_arrival` is enabled, resuming forward or reverse motion after an overshoot,
or after crossing the whole band, requires `stop_line_restart_frames` consecutive
visible frames on the same side outside the band. Loss of the target or a frame
resets confirmation; waiting outside the band never counts as arrival. Depth mode
(`stop_bottom_ratio: null`) uses `target_distance_m` and `distance_tolerance_m`
with the same confirmation rules.

- `forward_slowdown_enabled` selects how 2D forward speed is scheduled. When
  disabled, the base requests `max_forward_mps` until the arrival band and then
  zero. When enabled, forward motion uses the PD/ramp logic below. Reverse
  correction remains active in both modes.
- 2D speed control uses a PD law with `forward_kp`, `forward_kd` and
  `forward_kd_filter_s` when `forward_kp` is non-null; set it to null to use the
  `slow_zone_ratio` ramp. The output is bounded by `min_forward_mps` and
  `max_forward_mps` / `max_reverse_mps`; the derivative term can brake but cannot
  reverse the base. Yaw stays proportional with `yaw_gain`.
- `strict_arrival` also uses yaw hysteresis (`yaw_start_tolerance`), brief
  target-loss coasting (`coast_frames`) and acceleration limits
  (`max_accel_mps2`, `max_yaw_accel_rps2`). `deadzone_mps` and `yaw_deadzone_rps`
  lift small corrections above a configured base dead band when nonzero.
- Continuous target loss longer than `lost_timeout_s` aborts the approach early
  (`0` disables this); the overall approach timeout is
  `mission.approach.timeout_s`. Route target locking, lost-target stops, corridor
  checks and motion authorization remain active during reverse correction. The
  base still does not drive between balls during a crouched batch.

The current values and measured tuning notes are beside the keys in
[config/default.yaml](config/default.yaml) under `mission.approach`. Configuration
loads at startup; safely stop and restart the task after editing. Repeated short
opposite commands can make a legged base step in place, so tune the dead band,
hysteresis and acceleration limits together rather than copying values from another
robot. **Keep the rear clear and the emergency stop ready; the wrist camera does
not provide rear obstacle avoidance.** `dry-run` and `detect` check perception
only, not stopping or posture.

### Automatic WF / SF posture selection

Both `grasp` and `route` use `navigation.ros2.robot_type` (default `auto`). Standalone
pickup reads `accid` on its existing TRON2 connection without starting ROS 2.
`robot.tron2.accid` takes precedence if set. Unknown IDs stop automatic pickup instead
of guessing a posture. Set `WF` or `SF` explicitly only after checking the hardware.
A known identity that conflicts with the setting blocks pickup.

| Chassis | Crouch and observe | After the arm is parked |
|---|---|---|
| WF (wheel-foot) | `request_wf_stand_kneel` with `kneel`; `mission.posture.wf` sets the kneel/reset/pitch waits and `body_pitch_rad`; then move the arm to observe | `stand`, waiting `mission.posture.wf.stand_dwell_s`; no height steps |
| SF (sole-foot) | Move the arm to observe while stepping down via `request_base_height`; `mission.posture` sets `squat_steps`, `squat_dwell_s` and `body_pitch_rad` | Reverse only the completed steps, waiting `mission.posture.stand_dwell_s` each |

WF requires a matching GUID and a `success` result. This confirms acceptance, **not**
completion. `robot.tron2.posture_timeout_s` controls the reply timeout, while
`mission.posture.wf` sets the pitch and settling times. A failed kneel never triggers a
grasp or an SF fallback. Because motion may have started, recovery still attempts to
park the arm before requesting `stand`. Only the first joint move after a WF stand can
reconnect on link loss or `fail_invalid_cmd`, within `robot.tron2.arm_reacquire_timeout_s`
(`0` disables retries). This does not restart navigation.

Check settling times and grasp height on each chassis in a clear area with the emergency
stop ready. Perception-only `dry-run` cannot validate physical posture.

### Several balls per squat

The in-place sequence is **approach once → squat once → observe → grasp → retract
→ alternating-side drop → retract → observe again**. The base does not drive between
balls. Each new detection uses a fresh wrist image and the current arm pose.
After the last ball, the arm parks before the body pitch/height are restored.

- On SF the pitch command is sent as soon as the squat finishes by default. Once it
  returns and the arm reaches the observe pose, wrist detection starts and the
  first valid grasp proceeds without waiting out the search window.
  `mission.posture.pitch_delay_s` (before pitching) and `pitch_dwell_s` (after
  pitching) can add settling time; read their current values in
  [config/default.yaml](config/default.yaml) and increase them if the body needs
  time to settle.
- The first search uses `mission.grasp_timeout_s` (or `--grasp-timeout` for `grasp`);
  later searches use `crouched_pick.next_target_timeout_s`. This bounds detection,
  not the subsequent arm motion or tracking, which retain their own timeouts.
- No valid target in that window, one failed grasp, or a stop request ends the
  batch. Already completed drops still count; an empty final search is not a
  failure of the whole batch. A stop does not initiate another drop or pickup.
- A failed retract, drop-pose move, or return to observe raises an error and
  enters posture recovery; an unreached drop pose is **not** opened blindly.
  Standing still requires successful arm parking.
- `mission.repeat` controls repeating the **whole** cycle, not how many balls are
  picked while crouched. In the default repeating `grasp`, losing the ball or
  timing out during approach stops the base without squatting. After `cycle_delay_s`
  the robot watches in place and must detect a target again before moving.
  An operator stop or hardware exception does not trigger a retry.
  With `mission.repeat: false`, a missed approach ends the task.
  Disable `crouched_pick.enabled` for one attempt per squat. `dry-run` remains
  one perception-only attempt and never starts the robot.

Counts describe completed grasp/drop commands, not sensor-verified ball delivery:
the TRON2 gripper has no jaw feedback. Validate both drop directions at crouched
height with the emergency stop ready before unattended use.

### Cycle speed

Cycle speed is controlled by `config/default.yaml`; this README deliberately does
not copy the current numbers. The main groups are:

- `mission.approach.control`: base forward/yaw caps, gains, stop band, hysteresis,
  acceleration limits and approach timeouts.
- `mission.posture` and `mission.posture.wf`: SF/WF steps, pitch and settling waits.
- `robot.tron2.joint_speed_rad_s` and `robot.tron2.speed_percent`: observe, retract,
  drop and other joint moves.
- `grasp_pipeline.grasp.move_duration_s` and `grasp_pipeline.grasp.tracking`:
  non-tracking Cartesian move time and wrist-tracking limits.
- `robot.gripper.tron2.settle_s`, `mission.camera_switch_delay_s` and
  `mission.cycle_delay_s`: gripper, camera-handoff and between-cycle waits.
- `navigation.ros2.profiles`: route-following speed limits, separate from pickup.

Read the inline comments beside each key for measured history and safe tuning
ranges. Change one group at a time, stop/restart the task and test in a clear area
with the emergency stop ready. Command limits are not a measured cycle-throughput
claim or a verified hardware limit. The earlier tuning tables are preserved as
[development notes](docs/development-notes.md); they are historical and may differ
from the shipped values.

---

## 7. Layout

```
config/default.yaml      all parameters (single source of truth)
calibration/             ArUco pose, automatic sampling and hand-eye solving
drivers/camera/          camera driver (RealSense)
drivers/robot/           TRON2 driver, feedback and kinematics
drivers/sim/             hardware-free demo: kinematic TRON2, synthetic camera, optional MuJoCo view
utils/                   YOLO, grasp geometry, transforms and configuration helpers
grasping/                shared visual approach, crouch, wrist grasp and drop
navigation/              navigation client, leg executor, ROS 2 subprocess, map catalog and WF/SF profiles
route/                   mission, saved routes, court scan and planning
route/backend.py         patrol target selection and handoff to grasping
route/motion.py          RouteMotionGate, the single chassis velocity writer during patrol
web/                     debug and route consoles, shared previews, events, status and vision tuning
models/                  included YOLO weights (tennis_0904_best.pt)
tests/                   offline unit checks used by CI
docs/                    startup SOP and documentation media
THIRD_PARTY_LICENSES/    third-party license notices
config/nav_maps/         route map catalog (preview + PCD/tomogram paths)
scripts/                 entry points for each command
run.sh                   launcher
```

---

## 8. Troubleshooting

| Symptom | Fix |
|---------|-----|
| TRON2 connection timeout | Check `robot.tron2.robot_ip` / `port`; the host must be on the robot's subnet |
| Balls missed or false detections | Watch `./run.sh detect` on a local desktop, or run `./run.sh vision` and tune exposure/white balance on the `/vision` page; then adjust `detection.conf_threshold` or the YOLO model (`detection.yolo.model`). `detect` has only a local OpenCV window, no web page, and cannot be used from a desktop-less SSH session; use `vision` for continuous camera tuning |
| `Marker not in view` during calibration | Move the marker into the camera view |
| Grasps consistently offset | Recalibrate, or adjust `calibration.hand_eye_compensation_m` |
| Ball near the image edge is ignored | Expected: border-touching balls are dropped and picked up again once closer |
| Conda env not found | Create it with `conda env create -f environment.yml`, or set `TRON2_PYTHON=/path/to/python` (legacy alias `REBOT_PYTHON`) |
| Route motion blocked by a second `/sdk_cmd_vel` subscriber | Stop other LimX `navi.sh nav` sessions/bridges; only the web app may consume SCAN output |
| `route-start` reports LiDAR/navigation processes already running | Stop the other navigation stack or LiDAR driver service, then retry |

---

## 9. License and third-party notices

Except for the third-party components and assets identified in [NOTICE](NOTICE),
the original source code and documentation in this project are licensed under the
Apache License 2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).

Parts of the camera driver, hand-eye calibration and grasp geometry are derived from
Seeed Studio's [reBot-DevArm-Grasp](https://github.com/Seeed-Projects/reBot-DevArm-Grasp)
under the MIT License. The files covered, the copyright attribution, and the upstream
license text are recorded in
[THIRD_PARTY_LICENSES/reBot-DevArm-Grasp-MIT.txt](THIRD_PARTY_LICENSES/reBot-DevArm-Grasp-MIT.txt).

Ball detection uses [Ultralytics YOLO](https://github.com/ultralytics/ultralytics), which is
licensed under the GNU Affero General Public License v3.0 (AGPL-3.0); Ultralytics also offers
separate commercial licensing. The `ultralytics` package and the included trained YOLO weight
`models/tennis_0904_best.pt` (whose embedded metadata contains an AGPL-3.0 notice) are not
relicensed under Apache-2.0 by this repository. See [NOTICE](NOTICE) and
https://www.ultralytics.com/license.

## Support and contributing

- **Status**: maintained by LimX Dynamics as an open-source demo, with community support on a best-effort basis (no guaranteed response time).
- **Bugs, feature requests and questions**: [open an issue](https://github.com/limxdynamics/tron2_visual_grasp/issues); please include the commit you are on, your robot model and firmware, and the relevant log output.
- **Security issues**: do not open a public issue; follow the [LimX Dynamics security policy](https://github.com/limxdynamics/.github/blob/main/SECURITY.md).
- **Contributions**: start with the [local contributing guide](CONTRIBUTING.md) for this repository's setup, tests and pull-request workflow, and see the [organization-wide guide](https://github.com/limxdynamics/.github/blob/main/CONTRIBUTING.md) as well; for anything beyond a small fix, please open an issue first.
- **Tests and CI**: the hardware-free checks listed under Installation and the Ruff correctness check run in GitHub Actions on every push and pull request. For motion changes, also check `./run.sh dry-run` and `./run.sh detect` on the robot.
- **Community and partnership**: join the [WeChat developer community](https://github.com/limxdynamics/limxdynamics/blob/main/doc/wechat_qr.png) or contact [opensource@limxdynamics.com](mailto:opensource@limxdynamics.com).
