"""Third-person 3D view of the simulated TRON2 for the demo's web console.

Renders the SFYG_TRON2A (sole feet) or WFYG_TRON2A (wheel feet) model
(drivers/sim/model.py) with MuJoCo, posed from the SimWorld state every frame;
MuJoCo is used for kinematics and rendering only, there is no physics:

  torso   free joint = SimWorld.torso_world()
  legs    hip pitch and knee solved so the feet stay on the floor.
          Wheel feet: the knees point backward (the model zero); standing keeps
          the wheels under the hips, kneeling folds the legs and rests the knees
          on the floor behind the hips; the wheels roll with the base.
          Sole feet: like the real robot, each hip yaw is turned 180 deg from the
          model zero so the knees point forward (see the tron2-robot-description
          README). The soles stay flat on their planted spots: lowering the
          body (SimWorld SQUAT) folds the knees forward and up into a squat,
          hips sitting back, as the real robot does to pick a ball. While the
          base moves the legs step in turn, driven by the distance travelled,
          so the foot on the floor does not slide (a kinematic illustration,
          not the robot's walking controller).
  arm     the simulator's joints during joint moves (a joint-space path, like
          the real arm), else damped least-squares IK onto the simulated TCP
          (the model's arm has the same kinematics as the piper_x FK)
  gripper open / closed on the ball / closed empty
  balls   mocap spheres at the simulated ball positions (unused ones below the floor)

Optional: without MuJoCo, the model, or an OpenGL context, the demo runs
without this view. On a headless machine set MUJOCO_GL=egl (GPU) or
MUJOCO_GL=osmesa, or run under xvfb-run.
"""

from __future__ import annotations

import importlib.util
import math
import os
import sys
import threading
from pathlib import Path
from typing import Any, Optional

import numpy as np

from .world import BALL_RADIUS_M, MAX_CLUSTER_BALLS as _MAX_BALLS, TOOL_OFFSET, WHEEL_RADIUS_M, SimWorld

if sys.platform.startswith("linux") and not os.environ.get("MUJOCO_GL") and not os.environ.get("DISPLAY"):
    os.environ["MUJOCO_GL"] = "egl"          # headless Linux: GPU EGL; override with MUJOCO_GL

_ARM = [f"arm{i}_Joint" for i in range(1, 7)]
_KNEE_ON_FLOOR_Z = 0.06                      # knee link centre when kneeling
_KNEE_STAND_Z = 0.414                        # knee link centre when standing
_STAND_SEED = (0.47, -0.94)                  # hip pitch, knee (rad): knee behind the hip
_HIDDEN = (0.0, 0.0, -5.0)                    # parking spot for unused spheres, under the floor
_KNEEL_SEED = (1.3, -2.5)                    # legs folded, knees down, feet in front
# Sole feet, knees forward (hip yaw L -pi, R +pi: both inside the joint ranges).
_SOLE_YAW = {"L": -math.pi, "R": math.pi}
_SOLE_STAND_SEED = (-0.4, -0.8)              # thigh forward, shin back
_SOLE_SQUAT_SEED = (-1.7, -2.25)             # thigh forward and level, knee up, shin back
SOLE_CONTACT_R = 0.0025                      # radius of the model's sole contact spheres
# Flank ball baskets (torso frame, m; mirrored for the right side): they sit above
# the hips and under the drop TCP of mission.drop_joints [+-1.75, 0, ...], which is
# at about (-0.03, +-0.23, 0.50).
_BASKET_X = (-0.17, 0.17)
_BASKET_Y = (0.125, 0.40)
_BASKET_Z = (0.12, 0.30)
_BASKET_SLOTS = [(x, y, _BASKET_Z[0] + BALL_RADIUS_M + 0.005 + layer * 2 * BALL_RADIUS_M)
                 for layer in range(2) for y in (0.19, 0.26, 0.33) for x in (-0.12, -0.04, 0.04, 0.12)]
# Sole-foot gait while the base moves: a foot on the floor stays put in the world.
_STEP_LEN_M = 0.16                           # ankle travel relative to the hip per step
_STEP_HEIGHT_M = 0.05                        # swing foot clearance
_STEP_TURN_R = 0.12                          # turning in place counts as walking this far per rad
_STEP_TIME_S = 0.35                          # one step when settling the feet after the base stops


def _mat_to_quat(R: np.ndarray) -> np.ndarray:
    import mujoco
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


class Robot3DView:
    """Poses and renders the TRON2 model; create and render from one thread."""

    def __init__(self, world: SimWorld, xml: Path, width: int = 640, height: int = 480) -> None:
        import mujoco

        self._mj = mujoco
        self._world = world
        self.model = self._build(xml)
        self.data = mujoco.MjData(self.model)
        m = self.model
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)   # noqa: E731
        bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)    # noqa: E731
        self._qadr = lambda n: m.jnt_qposadr[jid(n)]                          # noqa: E731
        self._free = m.jnt_qposadr[0]
        self._arm_adr = np.array([self._qadr(n) for n in _ARM])
        self._arm_dof = np.array([m.jnt_dofadr[jid(n)] for n in _ARM])
        self._arm_lo = m.jnt_range[[jid(n) for n in _ARM], 0]
        self._arm_hi = m.jnt_range[[jid(n) for n in _ARM], 1]
        self._b_torso, self._b_arm_base, self._b_flange = bid("base_Link"), bid("arm_base_Link"), bid("arm6_Link")
        self._sole = bid("ankle_pitch_L_Link") >= 0              # sole feet; else wheels
        self._knee_stand_z = _KNEE_STAND_Z
        self._seeds = (_SOLE_STAND_SEED, _SOLE_SQUAT_SEED) if self._sole else (_STAND_SEED, _KNEEL_SEED)
        self._tilt = 0.0                                          # sole foot pitch: level, standing or kneeling
        self._heading = np.array([1.0, 0.0])
        self._ankle = {"L": 0.0, "R": 0.0}
        self._b: dict[str, dict[str, Any]] = {}
        for side in "LR":
            foot = bid(f"ankle_pitch_{side}_Link" if self._sole else f"wheel_{side}_Link")
            start, count = m.body_geomadr[foot], m.body_geomnum[foot]
            self._b[side] = {
                "foot": foot, "knee": bid(f"knee_{side}_Link"), "hip": bid(f"proximal_pitch_{side}_Link"),
                "soles": [g for g in range(start, start + count) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]}
        self._gait_phase = 0.0
        self._foot_xy: dict[str, np.ndarray] = {}
        self._swing: dict[str, Any] = {"L": None, "R": None}
        self._last_t: Optional[float] = None
        self._last_yaw = 0.0
        self._ball_mocap = [m.body_mocapid[bid(f"sim_ball{i}")] for i in range(_MAX_BALLS)]
        self._basket_mocap = {s: [m.body_mocapid[bid(f"basket_ball_{s}{i}")] for i in range(len(_BASKET_SLOTS))]
                              for s in "LR"}
        self._focus = np.array([1.0, 0.0, BALL_RADIUS_M])
        self._size = (width, height)
        self._renderer: Any = None
        self._cam = mujoco.MjvCamera()
        self._opt = mujoco.MjvOption()
        self._opt.geomgroup[0] = 0               # hide collision meshes
        self._lookat: Optional[np.ndarray] = None
        self._legs = {"L": self._seeds[0], "R": self._seeds[0]}
        self._arm_q = np.zeros(6)
        self._wheel_angle = 0.0
        self._last_xy: Optional[np.ndarray] = None
        self._lock = threading.Lock()

    # Scene

    def _build(self, xml: Path) -> Any:
        mj = self._mj
        spec = mj.MjSpec.from_file(str(xml))
        for tex in spec.textures:
            if tex.name == "texplane":                # match the simulated camera's floor
                tex.rgb1, tex.rgb2 = [0.62, 0.62, 0.62], [0.52, 0.52, 0.52]
        for geom in spec.geoms:
            if geom.name == "ground":
                geom.group = 2
                geom.rgba = [1.0, 1.0, 1.0, 1.0]     # the model default tints it blue and half transparent
        sky = spec.add_texture()
        sky.name, sky.type, sky.builtin = "sky", mj.mjtTexture.mjTEXTURE_SKYBOX, mj.mjtBuiltin.mjBUILTIN_GRADIENT
        sky.rgb1, sky.rgb2, sky.width, sky.height = [0.62, 0.70, 0.78], [0.20, 0.22, 0.26], 256, 256
        world = spec.worldbody
        sun = world.add_light()
        sun.type = mj.mjtLightType.mjLIGHT_DIRECTIONAL
        sun.pos, sun.dir, sun.diffuse, sun.castshadow = [1.5, -1.5, 3.0], [-0.4, 0.4, -1.0], [0.6, 0.6, 0.6], True
        self._add_baskets(spec)
        for side in "LR":
            for i in range(len(_BASKET_SLOTS)):
                ball = world.add_body(name=f"basket_ball_{side}{i}", mocap=True, pos=list(_HIDDEN))
                ball.add_geom(type=mj.mjtGeom.mjGEOM_SPHERE, size=[BALL_RADIUS_M, 0, 0],
                              rgba=[0.80, 0.88, 0.16, 1.0], contype=0, conaffinity=0, group=2)
        for i in range(_MAX_BALLS):
            ball = world.add_body(name=f"sim_ball{i}", mocap=True, pos=list(_HIDDEN))
            ball.add_geom(type=mj.mjtGeom.mjGEOM_SPHERE, size=[BALL_RADIUS_M, 0, 0],
                          rgba=[0.80, 0.88, 0.16, 1.0], contype=0, conaffinity=0, group=2)
        spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
        spec.visual.headlight.diffuse = [0.55, 0.55, 0.55]
        spec.visual.global_.offwidth = 1280
        spec.visual.global_.offheight = 960
        spec.visual.quality.shadowsize = 2048
        return spec.compile()

    def _add_baskets(self, spec: Any) -> None:
        """Wire ball baskets on both flanks of the torso, under the drop pose (the LimX
        tennis setup: mission.drop_joints swings the arm out over one of them)."""
        mj = self._mj
        torso = spec.body("base_Link")
        wire, panel = [0.46, 0.48, 0.52, 1.0], [0.93, 0.93, 0.95, 1.0]
        (x0, x1), (y0, y1), (z0, z1) = _BASKET_X, _BASKET_Y, _BASKET_Z
        r = 0.004

        def bar(a, b) -> None:
            torso.add_geom(type=mj.mjtGeom.mjGEOM_CAPSULE, fromto=[*a, *b], size=[r, 0, 0],
                           rgba=wire, contype=0, conaffinity=0, group=2)

        for s in (1.0, -1.0):
            ya, yb = s * y0, s * y1
            for z in (z0, z1):                                    # bottom and rim frames
                for p, q in (((x0, ya), (x1, ya)), ((x0, yb), (x1, yb)), ((x0, ya), (x0, yb)), ((x1, ya), (x1, yb))):
                    bar((*p, z), (*q, z))
            for x in (x0, x1):
                for y in (ya, yb):
                    bar((x, y, z0), (x, y, z1))
            for x in np.linspace(x0, x1, 8)[1:-1]:                # mesh on the long walls and the floor
                for y in (ya, yb):
                    bar((x, y, z0), (x, y, z1))
                bar((x, ya, z0), (x, yb, z0))
            for y in np.linspace(ya, yb, 6)[1:-1]:
                for x in (x0, x1):
                    bar((x, y, z0), (x, y, z1))
                bar((x0, y, z0), (x1, y, z0))
            for z in np.linspace(z0, z1, 4)[1:-1]:
                bar((x0, yb, z), (x1, yb, z))
                bar((x0, ya, z), (x1, ya, z))
            torso.add_geom(type=mj.mjtGeom.mjGEOM_BOX, pos=[0.5 * (x0 + x1), yb + s * 0.006, z0 + 0.35 * (z1 - z0)],
                           size=[0.32 * (x1 - x0), 0.002, 0.25 * (z1 - z0)], rgba=panel,
                           contype=0, conaffinity=0, group=2)      # the white sign on the outer wall

    def _place_basket_balls(self, counts: dict[str, int]) -> None:
        T = np.eye(4)
        T[:3, 3] = self.data.xpos[self._b_torso]
        T[:3, :3] = self.data.xmat[self._b_torso].reshape(3, 3)
        for side, s in (("L", 1.0), ("R", -1.0)):
            for i, (x, y, z) in enumerate(_BASKET_SLOTS):
                mocap = self._basket_mocap[side][i]
                if i < counts.get(side, 0):
                    self.data.mocap_pos[mocap] = (T @ np.array([x, s * y, z, 1.0]))[:3]
                else:
                    self.data.mocap_pos[mocap] = _HIDDEN

    # Pose solving

    def _set_torso(self, T: np.ndarray) -> None:
        a = self._free
        self.data.qpos[a:a + 3] = T[:3, 3]
        self.data.qpos[a + 3:a + 7] = _mat_to_quat(T[:3, :3])

    def _set_leg(self, side: str, hip: float, knee: float) -> None:
        d = self.data
        d.qpos[self._qadr(f"proximal_pitch_{side}_Joint")] = hip
        d.qpos[self._qadr(f"knee_{side}_Joint")] = knee
        if self._sole:
            d.qpos[self._qadr(f"proximal_yaw_{side}_Joint")] = _SOLE_YAW[side]
            self._pitch_foot(side)
        self._mj.mj_kinematics(self.model, d)

    def _foot_tilt(self, side: str) -> float:
        """Foot pitch in the world: 0 = sole level, positive = toes down."""
        x = self.data.xmat[self._b[side]["foot"]].reshape(3, 3)[:, 0]   # points to the heel (hip yaw pi)
        return float(math.atan2(x[2], -float(x[:2] @ self._heading)))

    def _pitch_foot(self, side: str) -> None:
        """Set the ankle so the foot has pitch self._tilt (the hip pitch axis is slightly tilted)."""
        mj, m, d = self._mj, self.model, self.data
        adr = self._qadr(f"ankle_pitch_{side}_Joint")
        a = self._ankle[side]
        for _ in range(4):
            d.qpos[adr] = a
            mj.mj_kinematics(m, d)
            err = self._foot_tilt(side) - self._tilt
            if abs(err) < 1e-4:
                break
            d.qpos[adr] = a + 1e-3
            mj.mj_kinematics(m, d)
            slope = (self._foot_tilt(side) - self._tilt - err) / 1e-3
            a = float(np.clip(a - err / (slope if abs(slope) > 1e-3 else 1.0), -1.62, 1.62))
        d.qpos[adr] = a
        self._ankle[side] = a

    def _foot_bottom(self, side: str = "L") -> float:
        """Height of the lowest point of a foot above the floor."""
        b = self._b[side]
        if self._sole:
            return float(min(self.data.geom_xpos[g][2] for g in b["soles"])) - SOLE_CONTACT_R
        return float(self.data.xpos[b["foot"]][2]) - WHEEL_RADIUS_M

    def _leg_residual(self, side: str, hip: float, knee: float, kneel: float,
                      target: tuple[float, float]) -> np.ndarray:
        """target: (ankle ahead of the hip along the heading, foot clearance), sole feet only."""
        self._set_leg(side, hip, knee)
        x, b = self.data.xpos, self._b[side]
        knee_z = (1.0 - kneel) * self._knee_stand_z + kneel * _KNEE_ON_FLOOR_Z
        if not self._sole:
            return np.array([self._foot_bottom(side), x[b["knee"]][2] - knee_z])
        # Knees forward, like the real robot: the foot goes where the gait puts it (its
        # planted spot, or the swing path), flat on the floor; lowering the torso folds
        # the knees forward into a squat, the knees never touch the floor.
        dx_target, lift = target
        dx = float((x[b["foot"]][:2] - x[b["hip"]][:2]) @ self._heading)
        return np.array([self._foot_bottom(side) - lift, dx - dx_target])

    def _solve_leg(self, side: str, kneel: float, target: tuple[float, float]) -> tuple[float, float]:
        """Newton from the previous solution, falling back to a seed on the stand-kneel path.

        The knee height descends linearly with the kneel fraction. Blending the stand
        constraint (wheel under the hip) with the kneel one (knee on the floor) instead
        has no continuous solution midway, so the knee straightened and flipped branch.
        """
        seed = self._legs[side]
        best, best_err = seed, np.inf
        stand, knelt = self._seeds
        path_seed = tuple(np.add(np.multiply(stand, 1.0 - kneel), np.multiply(knelt, kneel)))
        for start in (seed, path_seed):
            q = self._newton_leg(side, start, kneel, target)
            err = float(np.max(np.abs(self._leg_residual(side, *q, kneel, target))))
            if err < best_err:
                best, best_err = q, err
            if err < 1e-3:
                break
        return best

    def _newton_leg(self, side: str, seed: tuple[float, float], kneel: float,
                    target: tuple[float, float]) -> tuple[float, float]:
        q = np.array(seed, float)
        for _ in range(12):
            r = self._leg_residual(side, *q, kneel, target)
            if np.max(np.abs(r)) < 1e-4:
                break
            J = np.empty((2, 2))
            for i in range(2):
                dq = np.zeros(2)
                dq[i] = 1e-4
                J[:, i] = (self._leg_residual(side, *(q + dq), kneel, target) - r) / 1e-4
            q -= np.linalg.lstsq(J + 1e-6 * np.eye(2), r, rcond=None)[0]
            q[0] = float(np.clip(q[0], -3.1, 2.6))
            q[1] = float(np.clip(q[1], -2.6, 0.26))
        return float(q[0]), float(q[1])

    def _gait(self, xy: np.ndarray, yaw: float, t: float, heading: np.ndarray,
              kneel: float) -> dict[str, tuple[float, float]]:
        """Step targets (ankle ahead of the hip, foot clearance) for sole feet.

        Each foot keeps a planted spot on the floor. The distance the base travels
        drives the gait phase: in stance a foot stays on its spot, in swing it lifts
        and moves to a new spot half a step ahead of its hip. When the base stops,
        the feet finish the step and settle under the hips, timed by the clock.
        """
        targets = {"L": (0.0, 0.0), "R": (0.0, 0.0)}
        if not self._sole:
            return targets
        self._mj.mj_kinematics(self.model, self.data)              # hip positions for this torso pose
        hip = {s: self.data.xpos[self._b[s]["hip"]][:2].copy() for s in "LR"}
        if self._last_xy is None or self._last_t is None:
            self._foot_xy = dict(hip)                              # first frame: feet under the hips
            self._swing = {"L": None, "R": None}
            self._last_t, self._last_yaw = t, yaw
            return {s: (0.0, 0.0) for s in "LR"}
        if kneel > 0.0:                                            # squatting: feet stay planted, flat
            for s in "LR":
                if self._swing[s] is not None:
                    self._foot_xy[s] = self._swing[s][1] if self._swing[s][1] is not None else self._foot_xy[s]
                    self._swing[s] = None
            self._last_t, self._last_yaw = t, yaw
            return {s: (float((self._foot_xy[s] - hip[s]) @ heading), 0.0) for s in "LR"}
        dt = max(t - self._last_t, 0.0)
        ahead = float((xy - self._last_xy) @ heading)
        turn = abs((yaw - self._last_yaw + math.pi) % (2 * math.pi) - math.pi) * _STEP_TURN_R
        self._last_t, self._last_yaw = t, yaw
        moving = dt > 0 and (abs(ahead) + turn) / dt > 0.02
        settled = all(self._swing[s] is None and np.linalg.norm(self._foot_xy[s] - hip[s]) < 0.02 for s in "LR")
        if moving:
            self._gait_phase += (abs(ahead) + turn) / (2.0 * _STEP_LEN_M)
        elif not settled:
            self._gait_phase += dt / (2.0 * _STEP_TIME_S)
        reach = 0.5 * _STEP_LEN_M * (1.0 if ahead >= 0 else -1.0) if moving else 0.0
        for side, offset in (("L", 0.0), ("R", 0.5)):
            p = (self._gait_phase + offset) % 1.0
            home = np.linalg.norm(self._foot_xy[side] - hip[side]) < 0.02
            if p < 0.5 or (not moving and self._swing[side] is None and home):   # stance: stay on the spot
                if self._swing[side] is not None:
                    self._foot_xy[side] = self._swing[side][1]
                    self._swing[side] = None
                foot, lift = self._foot_xy[side], 0.0
            else:                                                  # swing to a spot ahead of the hip
                if self._swing[side] is None:
                    self._swing[side] = (self._foot_xy[side].copy(), None)
                land = hip[side] + heading * reach
                self._swing[side] = (self._swing[side][0], land)
                u = 2.0 * (p - 0.5)
                blend = 0.5 - 0.5 * math.cos(math.pi * u)
                foot = self._swing[side][0] + (land - self._swing[side][0]) * blend
                lift = _STEP_HEIGHT_M * math.sin(math.pi * u)
            targets[side] = (float((foot - hip[side]) @ heading), lift)
        return targets

    def _solve_arm(self, T_flange_world: np.ndarray, iters: int = 60) -> None:
        mj, m, d = self._mj, self.model, self.data
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        q = self._arm_q.copy()
        for _ in range(iters):
            d.qpos[self._arm_adr] = q
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            p_err = T_flange_world[:3, 3] - d.xpos[self._b_flange]
            R = d.xmat[self._b_flange].reshape(3, 3)
            R_err = T_flange_world[:3, :3] @ R.T
            w_err = 0.5 * np.array([R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
            if np.linalg.norm(p_err) < 5e-4 and np.linalg.norm(w_err) < 5e-3:
                break
            mj.mj_jacBody(m, d, jacp, jacr, self._b_flange)
            J = np.vstack([jacp[:, self._arm_dof], 0.3 * jacr[:, self._arm_dof]])
            e = np.concatenate([p_err, 0.3 * w_err])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(6), e)
            step = float(np.max(np.abs(dq)))
            if step > 0.3:
                dq *= 0.3 / step
            q = np.clip(q + dq, self._arm_lo, self._arm_hi)
        self._arm_q = q
        d.qpos[self._arm_adr] = q

    def pose(self) -> None:
        """Copy the SimWorld state into the model."""
        w = self._world
        with w.lock:
            w.step()
            T_torso = w.torso_world()
            T_flange = w.base_world() @ w.tcp @ np.linalg.inv(TOOL_OFFSET)
            kneel = w.kneel_fraction()
            balls = [b.pos.copy() for b in w.balls][:_MAX_BALLS]
            basket = dict(w.basket)
            focus = w.ball.pos.copy()
            held, gripper_open = w.held_ball() is not None, w.gripper_open
            arm_q = None if w.arm_q is None else np.asarray(w.arm_q, float).copy()
            xy = np.array(w.base[:2])
            yaw, t = float(w.base[2]), float(w._t)
        heading = T_torso[:2, 0] / max(np.linalg.norm(T_torso[:2, 0]), 1e-9)
        self._set_torso(T_torso)
        self._heading = heading
        targets = self._gait(xy, yaw, t, heading, kneel)
        for side in "LR":
            self._legs[side] = self._solve_leg(side, kneel, targets[side])
        for side in "LR":
            self._set_leg(side, *self._legs[side])
        if not self._sole:
            if self._last_xy is not None:
                self._wheel_angle += float((xy - self._last_xy) @ heading) / WHEEL_RADIUS_M
            for side in "LR":
                self.data.qpos[self._qadr(f"wheel_{side}_Joint")] = self._wheel_angle
        self._last_xy = xy
        if arm_q is not None:
            # During a joint move the simulator knows the joints (joint-space path, like
            # the real arm): seed the IK with them so the model follows the same branch.
            self._arm_q = np.clip(arm_q, self._arm_lo, self._arm_hi)
        self._solve_arm(T_flange)
        open_m = 0.035 if gripper_open else (BALL_RADIUS_M - 0.002 if held else 0.0)
        self.data.qpos[self._qadr("gripper1_Joint")] = open_m
        self.data.qpos[self._qadr("gripper2_Joint")] = -open_m
        for i, mocap in enumerate(self._ball_mocap):
            self.data.mocap_pos[mocap] = balls[i] if i < len(balls) else _HIDDEN
        self._focus = focus
        self._mj.mj_kinematics(self.model, self.data)
        self._place_basket_balls(basket)
        self._mj.mj_kinematics(self.model, self.data)

    # Rendering

    def _update_camera(self) -> None:
        d = self.data
        torso = d.xpos[self._b_torso]
        ball = self._focus
        target = np.array([torso[0], torso[1], 0.6])
        if np.linalg.norm(ball[:2] - torso[:2]) < 2.5:
            target[:2] = 0.65 * torso[:2] + 0.35 * ball[:2]
        self._lookat = target if self._lookat is None else 0.8 * self._lookat + 0.2 * target
        yaw = math.degrees(math.atan2(d.xmat[self._b_torso][3], d.xmat[self._b_torso][0]))
        self._cam.lookat[:] = self._lookat
        self._cam.azimuth = yaw - 60.0               # from the left rear quarter, so the arm reach shows
        self._cam.elevation = -22.0
        self._cam.distance = 2.2

    def render(self) -> np.ndarray:
        """BGR image of the current scene."""
        with self._lock:
            if self._renderer is None:
                try:
                    self._renderer = self._mj.Renderer(self.model, self._size[1], self._size[0])
                except Exception as exc:
                    raise RuntimeError(
                        f"no OpenGL context ({type(exc).__name__}); on a headless machine set "
                        "MUJOCO_GL=egl (GPU) or MUJOCO_GL=osmesa, or run under xvfb-run") from None
            self.pose()
            self._update_camera()
            self._renderer.update_scene(self.data, self._cam, self._opt)
            rgb = self._renderer.render()
            return np.ascontiguousarray(rgb[..., ::-1])

    def close(self) -> None:
        with self._lock:
            if self._renderer is not None:
                self._renderer.close()
                self._renderer = None


def make_view3d(world: SimWorld, sim_cfg: dict[str, Any]) -> Optional[Robot3DView]:
    """Build the 3D view if MuJoCo and the model are available; None (with a note) otherwise."""
    cfg = (sim_cfg or {}).get("view3d") or {}
    if not cfg.get("enabled", True):
        return None
    if importlib.util.find_spec("mujoco") is None:
        print("[Sim3D] MuJoCo not installed; 3D robot view off (pip install mujoco to enable)")
        return None
    from .model import DEFAULT_VARIANT, ensure_model
    xml = ensure_model(variant=str(cfg.get("model", DEFAULT_VARIANT)))
    if xml is None:
        print("[Sim3D] TRON2 model unavailable; 3D robot view off")
        return None
    try:
        return Robot3DView(world, xml, int(cfg.get("width", 640)), int(cfg.get("height", 480)))
    except Exception as exc:
        print(f"[Sim3D] 3D robot view off: {exc}")
        return None
