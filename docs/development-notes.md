# Development notes

> **Historical material.** The tables and observations below record past tuning
> experiments. They are **not** the current defaults and must not be used to
> predict present speeds, waits or safety bounds. The only source of current values
> is [`config/default.yaml`](../config/default.yaml), together with the inline
> comments beside each key.
>
> **中文说明：** 本文件保存历史调参记录，不是当前默认值；当前参数值和生效语义以
> [`config/default.yaml`](../config/default.yaml) 及各键旁的注释为准。

## Cycle speed tuning history

These tables come from the earlier tuning passes. The arm values in the first
table were subsequently changed again by the arm-only pass that follows.

The initial cycle tuning targeted approximately 1.5x motion speed, with action
waits reduced to about two-thirds (rounded up to milliseconds). Both `grasp` and
the pickup portion of `route` used these settings; route-following speed was
unchanged.

| Stage / config key | Before → after initial tuning |
|--------------------|--------------------|
| Observe, retract, drop, return to watch: `robot.tron2.joint_speed_rad_s` | 1.2 → 1.8 rad/s |
| Base approach: `mission.approach.control.min_forward_mps` / `max_forward_mps` | 0.15 / 0.6 → 0.225 / 0.9 m/s |
| Base turning: `mission.approach.control.max_yaw_rps` | 0.7 → 1.05 rad/s |
| Approach gains: `mission.approach.control.forward_gain` / `yaw_gain` | 0.4 / 2.4 → 0.6 / 3.6 |
| Depth-mode creep: `mission.approach.control.creep_forward_mps` | 0.3 → 0.45 m/s (only an on/off flag in 2D mode) |
| Squat / stand step waits: `mission.posture.squat_dwell_s` / `stand_dwell_s` | 0.15 → 0.10 s each |
| Body pitch wait: `mission.posture.pitch_dwell_s` | 1.0 → 0.667 s |
| Tracking: `grasp_pipeline.grasp.tracking.max_speed_m_s` / `max_rot_speed_rad_s` | 0.25 / 1.5 → 0.375 m/s / 2.25 rad/s |
| Non-tracking grasp: `grasp_pipeline.grasp.move_duration_s` | 1.0 → 0.667 s |
| Final tracking move: `grasp_pipeline.grasp.tracking.final_duration_s` | 0.3 → 0.2 s |
| Gripper wait: `robot.gripper.tron2.settle_s` | 0.5 → 0.334 s |
| Between cycles: `mission.cycle_delay_s` | 0.5 → 0.334 s |
| Camera handoff: `mission.camera_switch_delay_s` | 1.0 → 0.667 s (unused when sharing the wrist camera) |

The subsequent **arm-only** pass raised commanded speeds by 30% from the settings
immediately before that pass. Durations were divided by 1.3, rounded up to
milliseconds (about 23% shorter, not 30%). Base motion, posture and all waits were
left unchanged by that pass.

| Arm config key | Previous → then-current |
|----------------|------------------------|
| `robot.tron2.joint_speed_rad_s` | 2.3 → 2.99 rad/s |
| `grasp_pipeline.grasp.tracking.max_speed_m_s` | 0.375 → 0.4875 m/s |
| `grasp_pipeline.grasp.tracking.max_rot_speed_rad_s` | 2.25 → 2.925 rad/s |
| `grasp_pipeline.grasp.move_duration_s` | 0.667 → 0.514 s |
| `grasp_pipeline.grasp.tracking.final_duration_s` | 0.2 → 0.154 s |

Other settings, such as detection/arrival confirmation frames, camera warm-up,
timeouts, squat count, poses, joint limits and the grasp height floor, were
intended to remain unchanged by that pass. Robot-level arm and gripper settings
also affect other commands that use the same configuration.

These were command-speed and wait changes, not measured cycle-throughput
improvements or verified hardware speed limits. Shorter posture/gripper waits did
not make the actuators physically faster, and this interface has no reliable
arrival feedback. New timings required validation on hardware in a clear area with
the emergency stop ready, especially gripper closure before retraction and body
settling before arm motion. `dry-run` and `detect` check perception only, not
motion safety. Values were to be restored if settling or grasp reliability
degraded.

One value changed again outside those tables: a bulk configuration update on
2026-11-26 changed `grasp_pipeline.grasp.move_duration_s` from 0.5 s to 0.3 s.
The commit message was only "update" and recorded neither a reason nor hardware
validation. The historical tables above therefore do not justify the current
0.3 s value. Confirm the intended non-tracking grasp speed on hardware before
relying on or changing it; the current YAML comment records this gap.

## Gait dead-band and short-pulse findings (2026-11-25)

Field notes on the legged base found that starting a gait step takes roughly
1–1.5 seconds. Repeatedly switching or reversing short commands mostly made the
legs step in place. The upper-level tuning therefore removed the minimum-speed
clamps and left small commands to the controller's `cmd_calib` dead-band policy.
Strict arrival handling later added:

- `yaw_start_tolerance`: yaw hysteresis, so turning starts above the threshold and
  stops inside the center tolerance;
- `coast_frames`: hold the previous command for a few frames during brief target
  loss;
- `max_accel_mps2` / `max_yaw_accel_rps2`: acceleration limits for speed commands;
- forward ramp/PD controls: `slow_zone_ratio`, `forward_kp`, `forward_kd` and
  `forward_kd_filter_s` (the ramp is used when `forward_kp` is null);
- `lost_timeout_s`: stop a free-target approach after the target has been lost for
  the configured duration.

The configuration comments retain the measured context, current values and safe
tuning directions. This section is retained only as historical rationale for why
the approach controller has explicit dead bands, hysteresis and acceleration
limits.

## Web console and map-preview implementation notes

These implementation details used to be repeated in the README. Operator setup and
shutdown remain in [the route SOP](route-startup-sop.md).

- **Port reuse after shutdown.** After a normal exit the web port can be reused
  immediately. Preflight and the web server share the bind/address-reuse policy:
  closed TCP connections in `TIME_WAIT` are not reported as occupied, while a
  different process still listening on that port is still rejected.
- **Bounded map thumbnails.** The route page builds a bounded preview locally
  without sending the whole map to the controller. Binary P5 images sample chosen
  rows and pixel centres into a nearest-neighbour thumbnail whose longest side is
  1600 pixels; the full source raster is not decoded. Supported inputs include
  8/16-bit PGM with at most 2 MB per decoded source row, an 8 GiB file cap and a
  1,000,000-pixel per-side cap. ASCII P2 keeps the earlier 32M-pixel / 128 MB
  budget and must be converted to P5 above that. Previews preserve the original
  map resolution, origin and rotation for coordinate conversion; they do not
  modify localization maps or relax controller map/collision limits. Thumbnails
  can omit small features and are not evidence that a path is clear.
- **GatedRobot forwarding.** `GatedRobot` gates chassis velocity only; arm servo
  and stop-servo calls still pass through to the underlying driver. Grasp
  capability detection checks the instance's actually bound method, so a wrapped
  TRON2 driver keeps tracking support when explicitly enabled. Tracking remains
  disabled by default for single-localization grasps, and drivers without a
  servo implementation keep the blocking grasp path.

## Route navigation and corridor implementation notes

The operator-facing route workflow and safety boundaries stay in the README; this
section records the implementation details that used to make that page much longer.

- **External stack.** Navigation uses LimX `tron2-navigation-ros2` (ROS 2 Humble on
  the robot Orin NX): RoboSense LiDAR → FAST-LIO localization → PCT global planner →
  SCAN-Planner local planner. FAST-LIO and PCT live in separate GPL companion
  repositories and run as separate processes. Build the stack with
  `./install.sh full-nx` and point `navigation.ros2.navigation_root` at it.
- **Process ownership.** The web app starts and stops the stack per map via
  `run_fast_lio_navigation_humble.sh`, explicitly passing `LOCALIZATION_MAP`,
  `PCT_TOMOGRAM`, `CHASSIS_OUTPUT_MODE=off` and `START_PAUSED=true`. The stack's own
  chassis WebSocket bridge remains off.
- **ROS 2 bridge.** `navigation/ros_bridge.py` is run by the system `/usr/bin/python3`
  after sourcing `/opt/ros/humble/setup.bash`; the conda environment never imports
  `rclpy`. It subscribes to `/pose_stamped` and `/sdk_cmd_vel`, and publishes
  `/pct_path` (the drawn route densified as SCAN's reference path),
  `/scan_planner/pause`, `/navigation/cancel` and `/initialpose`. `ROS_DOMAIN_ID`
  defaults to 26 (`navigation.ros2.domain_id`).
- **Single motion writer.** SCAN's `/sdk_cmd_vel` reaches the base only through
  `RouteMotionGate` via the TRON2 WebSocket `request_twist`, after `--allow-motion`
  and explicit web confirmation. A second `/sdk_cmd_vel` subscriber blocks motion.
  During WF kneel/stand the gate releases the base and stops sending velocity.
- **Route execution.** `NavRouteClient` and `RouteExecutor` execute the legs: go to A
  when farther than `approach_threshold_m`, outbound, return, endpoint dwell, round
  trips, and rejoining the original segment after a pause. The safety gates are task
  lease, pose freshness (`pose_timeout_s`), pose-stamp age
  (`pose_stamp_age_limit_s`; `null` disables it when the LiDAR clock is not synced
  with the NX), SCAN command timeout (`cmd_timeout_s`) → zero velocity, and stack or
  bridge exit → fault with no automatic recovery.
- **Scan timing log.** Active route detection uses each new camera frame with no
  extra 50 ms delay. Every ~1 s of active detection the terminal (`web.log` for
  `route-start`) prints `[RouteScan]` with active FPS and mean frame wait, detector
  time and full cycle time in ms. Skipped scans and pickup time are excluded; this is
  not the browser preview frame rate.

### Hand-drawn corridor pickup details

`navigation.route_pickup.enabled` is off by default. When enabled for a drawn route
without a pick area, it overrides `mission.target_priority` and crouched multi-pick
for that mode only; the `grasp` entry is unchanged. In the standing watch view it
keeps targets with valid depth within `half_width_m` of the **original confirmed
polyline**, projects them to map coordinates using camera intrinsics, hand-eye/TCP
and a fresh full map pose, and ranks them by horizontal metric distance from the
base center. Image centering, confidence and optical-axis depth are not the ranking
key. Missing depth never falls back to blind image-based creep; candidate counts and
missing/out-of-corridor counts are shown in the vision status.

The target is locked before approach and during wrist grasp localization; target
loss, ambiguous matching or leaving the corridor stops that approach. By default a
successful wrist solve fixes the grasp pose for the whole arm motion without further
detection. Explicit arm tracking keeps the same target lock and does not treat target
loss as permission for blind near-field commit.

Each ball gets its own approach → stop → squat → grasp → drop → stow arm → stand
cycle, then the current view is re-ranked. Batch pickup ends and returns to the
original route when no eligible ball remains, the target is lost or the movement
boundary is reached. It reuses `mission.drop_joints` and its side-selection settings
(alternating sides by default); both sweep/drop sides must be safe and the drop pose
must be calibrated for the intended receptacle.

The corridor boundary applies to the base **center**, not the full footprint, and the
reference line never shifts to the latest pickup. The center must be inside the soft
corridor at start; pickup is not inserted while initially going to A or while
rejoining the line. Before every commanded move the motion gate checks fresh pose,
route identity and predicted trajectory; approaching a boundary sends zero velocity
and ends that approach, while a real center outside the corridor or stale localization
faults the task. Rejoining keeps the original route ID, direction and segment and does
not restart from A.

The blue page band is the allowed center corridor
(`navigation.route_pickup.half_width_m`); the green overlay is nominal search
coverage. `stop_margin_m` and `prediction_s` are software limits, not a measured
braking guarantee; validate localization error, braking inertia and control latency
on site and reduce half-width or speed if needed. `arm_base_in_body` is the measured
transform from the hand-eye arm base to the navigation body frame; do not use arm
coordinates directly as map coordinates. Changes take effect after stopping the task,
restarting `./run.sh route --allow-motion`, refreshing the page, reacquiring control
and re-confirming the route; an old task is not resumed automatically.
