# Changelog

Notable changes to `tron2_visual_grasp`, newest first. There are no tagged
releases yet; the current state is tracked under **Unreleased**.

## Unreleased

### Added

- Hardware-free `unittest` coverage for visual approach, wrist clearance and
  dry-run behavior, grasp execution, hand-eye calibration, navigation client
  rejection rules, and route mission cleanup. CI and the README now run the
  complete `tests/test_*.py` suite.
- A narrow Ruff correctness check (`ruff.toml`), a local
  [contributing guide](CONTRIBUTING.md), and this changelog.

### Changed

- Runtime diagnostics in `route/`, `navigation/`, `scripts/`, `utils/`, and
  calibration are now English. Comments and docstrings are unchanged, and the
  route web console and its parameter labels remain Chinese-only.
- The conda environment is named `tron2_visual_grasp`. `run.sh` still accepts
  the legacy `pickpicktron2` environment as a fallback. Use `TRON2_PYTHON` to
  select another interpreter; `REBOT_PYTHON` remains a compatibility alias.
- Both READMEs now distinguish the camera-only `dry-run` from calibration and
  route dry-run, clarify `detect` versus `/vision`, list the real motion
  exceptions accurately, document `home` options, add a terminology table, and
  compare ordinary route pickup with corridor pickup and full-court scanning.
  The English README now keeps route pickup as its own Section 7, matching the
  Chinese structure, and both languages follow the condensed scan/startup flow.
  Initialization wording now includes a confirmed full-court scan, scan order
  and ROI retest guidance are corrected, and motion changes require documented
  low-speed real-robot validation rather than only `dry-run`/`detect`.
- Hand-eye calibration instructions now cover clearance, marker placement and
  quality gates; full-court scan instructions now require verifying
  `scan_joints`, measuring `ground_z_in_body_m` and `robot_radius_m`, and
  clearing the raised-arm workspace. Low-level map/port implementation notes
  moved to [development notes](docs/development-notes.md).

### Fixed

- Console write/control endpoints now reject cross-site browser requests using
  `Origin`, `Referer` and `Sec-Fetch-Site`, covering the legacy grasp debug
  commands, `/vision/settings`, click/set controls, and the route console. A
  loopback-bound console also accepts only `localhost`/`127.0.0.1` Host names,
  blocking DNS-rebinding requests.
- `dry-run` now skips the visual approach/arrival gate and goes directly from
  watch detection to one wrist-camera perception pass. A new `./run.sh vision`
  command opens only the camera and `/vision` web panel for continuous
  exposure/white-balance tuning without a robot or detector.
- Arm-driving CLI entry points handle a normal `SIGTERM` (`kill <PID>`) by
  unwinding through the same cleanup path as Ctrl+C. Repeated SIGTERM signals
  are ignored while cleanup is running; `kill -9` and broken SSH sessions still
  bypass cleanup.
- Documented Ultralytics YOLO as AGPL-3.0, corrected stale tuning comments and
  README defaults, and described which shutdown paths do or do not clean up.

### Pending

- Confirm whether the non-tracking `grasp_pipeline.grasp.move_duration_s` value
  of 0.3 s is intentional; the historical 0.5 → 0.3 change recorded no reason.
- Add real-robot validation details (chassis model, controller firmware/protocol,
  and commit) once the maintainers supply them.
