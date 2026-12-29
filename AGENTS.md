# AGENTS.md

Visual grasping stack for the **TRON2** whole-body robot with a wrist RealSense D405
RGB-D camera. The pipeline detects tennis balls (YOLO), estimates grasp poses, transforms
them to the robot base frame via hand-eye calibration, and drives the arm. The TRON2
mission ([scripts/squat_grasp.py](scripts/squat_grasp.py)) watches for a target,
visual-servos the base up to it (`mission.approach`), squats, grasps, and stands up.
Route pickup (`./run.sh route`, `route-start`) drives the base along web-drawn routes
with the open-source LimX ROS 2 stack (tron2-navigation-ros2: FAST-LIO, PCT,
SCAN-Planner).

Read [README.md](README.md) (or [README_zh.md](README_zh.md)) first — it is the
authoritative guide for setup, hardware wiring, per-script usage, and the full
`config/default.yaml` reference. Do not duplicate it here; link to it.

## Architecture

Hardware differences are isolated behind driver layers so task, perception, and
coordinate code stay hardware-independent. **Never branch on robot/camera model
inside scripts** — add new hardware behind these interfaces instead:

- `make_robot(cfg)` in [drivers/robot/__init__.py](drivers/robot/__init__.py)
  validates `robot.type` (`tron2`, plus `tron2_sim` for the demo) and creates the driver. Contract:
  [drivers/robot/base.py](drivers/robot/base.py).
- `make_camera(cfg)` selects a `CameraDriver` by `camera.type`
  (`realsense_d405`, plus `sim_d405` for the demo). Contract:
  [drivers/camera/base.py](drivers/camera/base.py).
- Perception/geometry live in [utils/](utils) (`ordinary_grasp`, `targets`,
  `yolo_utils`, `transforms`).
  Shared approach, posture and pick/drop logic lives in [grasping/](grasping).
  [route/](route) orchestrates patrol and pickup; [web/](web) serves both consoles.
  Keep runnable entry points in [scripts/](scripts); never import them from task code.
- Navigation: the project-side ROS 2 code is a Humble-Python subprocess
  ([navigation/ros_bridge.py](navigation/ros_bridge.py)) driven by
  [navigation/client.py](navigation/client.py); never import `rclpy` in the
  conda env. Chassis velocity has exactly one writer, `RouteMotionGate`
  ([route/motion.py](route/motion.py)); the LimX stack runs with its own
  chassis bridge off. Navigation limits live in `navigation.ros2.profiles`.
- Both pickup modes use `navigation.ros2.robot_type`. Keep identity parsing in
  [drivers/robot/chassis.py](drivers/robot/chassis.py), and paired crouch/recovery
  in [grasping/posture.py](grasping/posture.py).
- [ServoP wire conversions](drivers/robot/servo_frames.py) belong in the driver.
  Calibration, motion control and grasp geometry use the arm base frame, not TRON2 `base_Link`.

## Running

Always launch through [run.sh](run.sh), **not** raw `python scripts/...`. It
activates the conda env before dispatching. See
`./run.sh --help` for all commands (`grasp`, `demo`, `route`, `route-start`, `route-status`,
`nav-map`, `dry-run`, `calib`, `detect`, `home`, `pose`, `shell`).

`--dry-run` is perception-only and never touches actuators — use it to validate
perception changes safely (`./run.sh dry-run`).

`./run.sh demo` (`scripts/squat_grasp.py --sim`) runs the whole mission with no
hardware. `drivers/sim/` provides a kinematic TRON2 (`tron2_sim`) and a rendered
wrist camera (`sim_d405`) sharing one simulated world, selected through the normal
factories. The mission code is the same as a real run; `sim.overrides` only shortens
waits and selects the simulation-compatible grasp settings. The demo uses the CPU
OpenCV detector (`utils/opencv_tennis.py`, `utils/detection.py`); real runs keep using
YOLO. The optional MuJoCo 3D view is downloaded at a pinned commit, never vendored.
Keep the demo working when changing the `RobotDriver` or `CameraDriver` contract; it
is not a substitute for a real-robot run.

Run all offline checks with:

```bash
for test_file in tests/test_*.py; do
  ./run.sh shell "${test_file}"
done
```

The project uses `unittest`; do not add a pytest dependency. New offline checks
belong in `tests/test_*.py` so this loop and CI pick them up. CI also runs
`python -m ruff check .` using the narrow correctness rules in `ruff.toml`; do
not turn lint into a repository-wide reformat. Verify perception via `--dry-run`
and `./run.sh detect`.

Web consoles (`web/` and the route console) listen on loopback only by default.
LAN access must remain an explicit `--web-host 0.0.0.0` / `web_host` opt-in with a
startup warning: the pages stream cameras and can stop or start robot tasks, but
have no user authentication or TLS. Keep the route ownership token distinct from
authentication in documentation and UI text.

## Configuration

- [config/default.yaml](config/default.yaml) is the single source of truth, loaded by
  `load_config` in [utils/camera_utils.py](utils/camera_utils.py). Add config keys
  instead of hardcoding values in scripts.
- The extensive inline comments are **load-bearing experiment notes**. Preserve
  them — they come from measured runs.
- Current parameter values belong in [config/default.yaml](config/default.yaml).
  User-facing documentation should explain keys and behavior, not duplicate current
  tuning numbers. Put historical tuning records in
  [docs/development-notes.md](docs/development-notes.md).

## Conventions

- New scripts prepend the project root to `sys.path`
  (`PROJECT_ROOT = Path(__file__).resolve().parent.parent`), then import from
  `drivers.*` / `utils.*`. Keep this pattern.
- Units are **meters and radians** everywhere; orientations are **intrinsic ZYX**
  (roll, pitch, yaw); poses are 4x4 homogeneous matrices named `T_<from>2<to>`
  (see [utils/transforms.py](utils/transforms.py)).
- Python 3.10, `from __future__ import annotations`, type hints, `numpy<2`.

## Detector

`load_yolo` in [utils/yolo_utils.py](utils/yolo_utils.py) builds the ultralytics
model at `detection.yolo.model` ([utils/yolo_tennis.py](utils/yolo_tennis.py));
detect, segment or OBB models. Results mimic the ultralytics OBB result API (with
full-frame masks), so the grasp geometry code reads them unchanged.

The hardware-free demo instead loads the CPU HSV + contour detector in
[utils/opencv_tennis.py](utils/opencv_tennis.py) through `load_detector` in
[utils/detection.py](utils/detection.py). It returns the same result shape, so the
mission uses the same grasp code; real runs do not use it.
