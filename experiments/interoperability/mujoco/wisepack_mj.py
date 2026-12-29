"""WISEPACK's pick, carry and place sequence on the converted MuJoCo model.

What is reused UNCHANGED from the WISEPACK copy (third_party/wisepack):
  * simulators/isaac/robot.py      PlacementSequence  (the state machine)
  * simulators/isaac/adapters/kinematics.py           (differential IK, NumPy)
  * simulators/isaac/result.py     SettleMonitor, evaluate_placement
  * simulators/isaac/config.py     MotionConfig, PhysicsConfig
  * wisepack_core                  scenario generator, packing optimizer,
                                   transforms, robot registry, command contract
What is new here, because it is the simulator-specific part:
  * MjScene    item poses and velocities read from MuJoCo
  * MjAdapter  WISEPACK's IsaacRobotAdapter contract implemented on MuJoCo
  * a stub for the `isaacsim` package, so that robot.py's imports of scene.py
    and grasp.py resolve without Isaac Sim. No stubbed function is ever called.

The controller runs at WISEPACK's 60 Hz. MuJoCo takes `substeps` physics steps
of 1/(60*substeps) s per controller frame, so frame budgets (900 frames per
goal, 45 gripper frames, ...) mean the same simulated time as in Isaac Sim.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
import types
from typing import Any, Dict, List, Optional, Sequence, Tuple
from unittest import mock

import mujoco
import numpy as np

EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WISEPACK = os.path.join(EXP, "third_party", "wisepack")
for _pkg in ("wisepack_core", "wisepack_bringup"):
    _p = os.path.join(WISEPACK, "wisepack_ws", "src", _pkg)
    if _p not in sys.path:
        sys.path.insert(0, _p)
if WISEPACK not in sys.path:
    sys.path.insert(0, WISEPACK)


def _stub_isaacsim() -> None:
    """Make `import isaacsim...` succeed with inert placeholders."""
    if "isaacsim" in sys.modules:
        return

    class _Stub(types.ModuleType):
        def __getattr__(self, name):  # any attribute is a mock that must never run
            if name.startswith("__"):
                raise AttributeError(name)
            m = mock.MagicMock(name=f"{self.__name__}.{name}")
            setattr(self, name, m)
            return m

    for name in ("isaacsim", "isaacsim.core", "isaacsim.core.experimental",
                 "isaacsim.core.experimental.utils", "isaacsim.core.experimental.utils.stage",
                 "isaacsim.core.experimental.materials", "isaacsim.core.experimental.objects",
                 "isaacsim.core.experimental.prims", "isaacsim.storage", "isaacsim.storage.native"):
        mod = _Stub(name)
        mod.__path__ = []  # type: ignore[attr-defined]
        sys.modules[name] = mod
        if "." in name:
            parent, leaf = name.rsplit(".", 1)
            setattr(sys.modules[parent], leaf, mod)


_stub_isaacsim()

from wisepack_core.generator import build_scenario  # noqa: E402
from wisepack_core.isaac_contract import IsaacCommand, IsaacCommandType  # noqa: E402
from wisepack_core.isaac_transform import (  # noqa: E402
    dimensions_for, layout_for_robot, mm_to_m, placement_pose, pose_to_world,
    source_pose_for, table_pose_for_index)
from wisepack_core.packing import OptimizerConfig, pack_optimized  # noqa: E402
from wisepack_core.robots import load_registry  # noqa: E402
from wisepack_core.validator import PlacementValidator  # noqa: E402

from simulators.isaac.adapters.base import IsaacRobotAdapter  # noqa: E402
from simulators.isaac.adapters.kinematics import (  # noqa: E402
    DEFAULT_DAMPING, DEFAULT_SCALE, differential_ik_step)
from simulators.isaac.config import MotionConfig, PhysicsConfig  # noqa: E402
from simulators.isaac.robot import PlacementSequence  # noqa: E402
from simulators.isaac import scene as _wp_scene  # noqa: E402

CONTROL_HZ = 60.0


# --------------------------------------------------------------------------- #
# quaternion helpers (w, x, y, z)
# --------------------------------------------------------------------------- #
def q_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def q_mul(a, b):
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, np.asarray(a, float), np.asarray(b, float))
    return out


def q_rot(q, v):
    out = np.zeros(3)
    mujoco.mju_rotVecQuat(out, np.asarray(v, float), np.asarray(q, float))
    return out


def q_angle_deg(a, b):
    d = abs(float(np.dot(a, b)))
    return math.degrees(2 * math.acos(min(1.0, d)))


# --------------------------------------------------------------------------- #
# model
# --------------------------------------------------------------------------- #
class Cell:
    """The converted workcell plus the experiment's additions.

    Additions are made with MjSpec at load time, never in the MJCF file:
      * one (inactive) weld equality per pipe between the hand and the pipe,
        for the weld-grip variants;
      * optionally more pipes (benchmarks), built by `extra_items`.
    """

    def __init__(self, robot: str = "panda", *, substeps: int = 8,
                 xml: Optional[str] = None, extra_items: Optional[List[dict]] = None,
                 hollow_segments: int = 0, options: Optional[dict] = None,
                 pipe_solref: Optional[Tuple[float, float]] = None, raw: bool = False,
                 name_map: Optional[str] = None) -> None:
        # xml + name_map: another converted cell of the same robot (for example one whose items are
        # parts taken from the facility model); both files come from the same conversion.
        assets = os.path.join(EXP, "local_assets", robot)
        self.xml = xml or os.path.join(assets, "workcell.xml")
        self.name_map = json.load(open(name_map or os.path.join(EXP, "models", robot, "name_map.json")))
        self.manifest = json.load(open(os.path.join(EXP, "results", "raw", f"export_manifest_{robot}.json")))
        self.profile = load_registry().resolve(explicit=robot.split("_")[0])   # "panda_1bin" -> robot "panda"
        self.layout = layout_for_robot(self.profile)
        self.substeps = int(substeps)
        self.dt = 1.0 / (CONTROL_HZ * self.substeps)
        prim2body = {v: k for k, v in self.name_map["bodies"].items()}
        prim2joint = {v: k for k, v in self.name_map["joints"].items()}

        spec = mujoco.MjSpec.from_file(self.xml)
        spec.option.timestep = self.dt
        for k, v in (options or {}).items():
            setattr(spec.option, k, v)
        self.hand_body = prim2body[self.profile.end_effector_prim]
        self.item_bodies: Dict[str, str] = {}
        for prim, body in prim2body.items():
            if prim.startswith(_wp_scene.ITEMS_ROOT + "/"):
                self.item_bodies[prim.rsplit("/", 1)[-1].replace("_", "-")] = body
        template = spec.body(next(iter(self.item_bodies.values()))).geoms[0]
        self.item_dims: Dict[str, Tuple[float, float]] = {}
        for item_id, body in self.item_bodies.items():
            g = spec.body(body).geoms[0]
            self.item_dims[item_id] = (float(g.size[0]), 2 * float(g.size[1]))
        # extra pipes for the cost benchmark (same material and filter bits as the exported ones)
        for it in extra_items or []:
            b = spec.worldbody.add_body(name=it["body"], pos=it["pos"], quat=it["quat"])
            b.add_freejoint(name=it["body"] + "_free")
            r, h = it["radius"], it["length"]
            m_ = it["mass"]
            b.mass = m_
            b.ipos = [0, 0, 0]
            b.inertia = [m_ * (3 * r * r + h * h) / 12, m_ * (3 * r * r + h * h) / 12, m_ * r * r / 2]
            b.explicitinertial = True
            g = b.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[r, h / 2, 0],
                           friction=template.friction, solref=template.solref,
                           contype=template.contype, conaffinity=template.conaffinity,
                           rgba=[1, 0.65, 0, 1])
            self.item_bodies[it["item_id"]] = it["body"]
            self.item_dims[it["item_id"]] = (r, h)
        if hollow_segments:
            self._make_hollow(spec, hollow_segments)
        if pipe_solref:
            for body in self.item_bodies.values():
                for g in spec.body(body).geoms:
                    g.solref = list(pipe_solref)
        for item_id, body in self.item_bodies.items():
            e = spec.add_equality(name=f"weld_{item_id}", type=mujoco.mjtEq.mjEQ_WELD,
                                  objtype=mujoco.mjtObj.mjOBJ_BODY, name1=self.hand_body, name2=body)
            e.active = False
        self.spec = spec
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)

        m = self.m
        jname = lambda n: next(k for k, v in self.name_map["joints"].items() if v.endswith("/" + n))
        self.arm_j = [m.joint(jname(n)).id for n in self.profile.arm_joint_names]
        self.arm_q = [int(m.jnt_qposadr[j]) for j in self.arm_j]
        self.arm_v = [int(m.jnt_dofadr[j]) for j in self.arm_j]
        self.grip_j = [m.joint(jname(n)).id for n in self.profile.gripper_joint_names]
        self.grip_q = [int(m.jnt_qposadr[j]) for j in self.grip_j]
        act_of = {int(m.actuator_trnid[a][0]): a for a in range(m.nu)}
        self.arm_act = [act_of[j] for j in self.arm_j]
        # only joints with a USD drive have an actuator; a mimic joint follows by equality
        self.grip_act = [(act_of[j], k) for k, j in enumerate(self.grip_j) if j in act_of]
        vmax = self.name_map.get("max_joint_velocity", {})
        self.arm_vmax = np.array([vmax.get(m.joint(j).name) or np.inf for j in self.arm_j])
        self.arm_kd_over_kp = np.array([-m.actuator_biasprm[k][2] / m.actuator_gainprm[k][0] for k in self.arm_act])
        self.hand_id = m.body(self.hand_body).id
        self.item_id = {i: m.body(b).id for i, b in self.item_bodies.items()}
        self.item_qadr = {i: int(m.jnt_qposadr[m.body_jntadr[b]]) for i, b in self.item_id.items()}
        self.item_vadr = {i: int(m.jnt_dofadr[m.body_jntadr[b]]) for i, b in self.item_id.items()}
        self.weld_id = {i: m.equality(f"weld_{i}").id for i in self.item_bodies}
        self.robot_bodies = [m.body(k).id for k, v in self.name_map["bodies"].items()
                             if v.startswith(self.profile.root_prim_path + "/")]
        self.finger_bodies = [b for b in self.robot_bodies if "finger" in m.body(b).name]
        # patch 10b: PhysX angular damping of the loose bodies (value from the USD, via name_map.json)
        self.angular_damping = {} if raw else dict(self.name_map.get("angular_damping", {}))
        if self.angular_damping:
            self.set_angular_damping(None)
        self.reset()

    def set_angular_damping(self, value: Optional[float]) -> None:
        """PhysX damps a body's spin as dw/dt = -c w. In MuJoCo that is a damping
        of c x I on each rotational degree of freedom of the free joint."""
        m = self.m
        for item_id, b in self.item_id.items():
            c = value if value is not None else self.angular_damping.get(m.body(b).name, self.angular_damping.get("*", 0.0))
            a = self.item_vadr[item_id]
            m.dof_damping[a + 3:a + 6] = c * m.body_inertia[b]

    def _make_hollow(self, spec, n: int) -> None:
        """Replace each solid pipe cylinder by a ring of `n` boxes (a hollow tube).

        Wall thickness comes from the WISEPACK item; the body mass is kept (it
        already is the tube's mass) and the inertia becomes that of the tube.
        """
        walls = {it["item_id"]: it.get("wall_thickness_mm") for it in self.manifest["items"]}
        for item_id, body in self.item_bodies.items():
            b = spec.body(body)
            g0 = b.geoms[0]
            r, hl = float(g0.size[0]), float(g0.size[1])
            wall = (walls.get(item_id) or 3.0) / 1000.0
            fr, sr, ct, ca = list(g0.friction), list(g0.solref), g0.contype, g0.conaffinity
            spec.delete(g0)
            rm = r - wall / 2.0
            half_w = r * math.tan(math.pi / n)
            for k in range(n):
                a = 2 * math.pi * k / n
                b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[wall / 2, half_w, hl],
                           pos=[rm * math.cos(a), rm * math.sin(a), 0],
                           quat=[math.cos(a / 2), 0, 0, math.sin(a / 2)],
                           friction=fr, solref=sr, contype=ct, conaffinity=ca, rgba=[1, 0.65, 0, 1])
            m_ = float(b.mass)
            ri = r - wall
            b.inertia = [m_ * (3 * (r * r + ri * ri) + (2 * hl) ** 2) / 12,
                         m_ * (3 * (r * r + ri * ri) + (2 * hl) ** 2) / 12, m_ * (r * r + ri * ri) / 2]

    def apply_overrides(self, **ov) -> Dict[str, Any]:
        """Change model parameters after loading. Every call is a recorded
        deviation from the converted model; the caller stores the returned dict.

        gripper_max_force  N, force limit of the driven finger joint (USD: 7.2)
        gripper_kp         N/m, stiffness of the finger position drive (USD: 400)
        grasp_lower_mm     mm, lowers the hand at pick and place (profile tool_centre_point_m)
        finger_friction    sliding friction of the finger colliders (patched: 0.5)
        pipe_friction      sliding friction of the pipes (USD dynamic: 0.55)
        impratio, cone, noslip_iterations   MuJoCo contact solver options
        """
        m, done = self.m, {}
        if ov.get("gripper_max_force") is not None:
            for act, k in self.grip_act:
                j = self.grip_j[k]
                done["gripper_max_force"] = {"from": float(m.jnt_actfrcrange[j][1]), "to": float(ov["gripper_max_force"])}
                m.jnt_actfrcrange[j] = [-ov["gripper_max_force"], ov["gripper_max_force"]]
        if ov.get("gripper_kp") is not None:
            for act, k in self.grip_act:
                done["gripper_kp"] = {"from": float(m.actuator_gainprm[act][0]), "to": float(ov["gripper_kp"])}
                ratio = ov["gripper_kp"] / m.actuator_gainprm[act][0]
                m.actuator_gainprm[act][0] = ov["gripper_kp"]
                m.actuator_biasprm[act][1] = -ov["gripper_kp"]
                m.actuator_biasprm[act][2] *= ratio ** 0.5     # keep the damping ratio
        if ov.get("grasp_lower_mm") is not None:
            # the hand goes this much lower at the pick, so that the finger pads meet the pipe at its widest line
            import dataclasses
            old = self.profile.tool_centre_point_m
            self.profile = dataclasses.replace(self.profile, tool_centre_point_m=old - ov["grasp_lower_mm"] / 1000.0)
            done["grasp_lower_mm"] = {"from": 0.0, "to": float(ov["grasp_lower_mm"])}
        if ov.get("finger_friction") is not None:
            g = [i for i in range(m.ngeom) if m.geom_bodyid[i] in self.finger_bodies]
            done["finger_friction"] = {"from": float(m.geom_friction[g[0]][0]), "to": float(ov["finger_friction"])}
            m.geom_friction[g, 0] = ov["finger_friction"]
        if ov.get("pipe_friction") is not None:
            g = [i for i in range(m.ngeom) if m.geom_bodyid[i] in self.item_id.values()]
            done["pipe_friction"] = {"from": float(m.geom_friction[g[0]][0]), "to": float(ov["pipe_friction"])}
            m.geom_friction[g, 0] = ov["pipe_friction"]
        if ov.get("finger_condim") is not None:
            g = [i for i in range(m.ngeom) if m.geom_bodyid[i] in self.finger_bodies]
            done["finger_condim"] = {"from": int(m.geom_condim[g[0]]), "to": int(ov["finger_condim"])}
            m.geom_condim[g] = int(ov["finger_condim"])
        for k in ("impratio", "noslip_iterations"):
            if ov.get(k) is not None:
                done[k] = {"from": float(getattr(m.opt, k)), "to": float(ov[k])}
                setattr(m.opt, k, ov[k])
        if ov.get("cone") is not None:
            done["cone"] = {"from": int(m.opt.cone), "to": ov["cone"]}
            m.opt.cone = {"pyramidal": 0, "elliptic": 1}[ov["cone"]]
        self.overrides = getattr(self, "overrides", {}) | done
        return done

    def grasp_normal_force(self, item_id: str) -> float:
        """Sum of the normal contact forces between the fingers and one pipe, N."""
        m, d = self.m, self.d
        b = self.item_id[item_id]
        total, f = 0.0, np.zeros(6)
        for k in range(d.ncon):
            c = d.contact[k]
            b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            if (b1 == b and b2 in self.finger_bodies) or (b2 == b and b1 in self.finger_bodies):
                mujoco.mj_contactForce(m, d, k, f)
                total += float(f[0])
        return total

    def reset(self) -> None:
        mujoco.mj_resetData(self.m, self.d)
        self.m.eq_active0[list(self.weld_id.values())] = 0
        self.d.eq_active[list(self.weld_id.values())] = 0
        mujoco.mj_forward(self.m, self.d)

    def step_frame(self) -> None:
        """One controller frame: `substeps` physics steps."""
        mujoco.mj_step(self.m, self.d, self.substeps)


class MjScene:
    """The part of WisepackScene that PlacementSequence reads, on MuJoCo."""

    def __init__(self, cell: Cell) -> None:
        self.cell = cell
        self.layout = cell.layout
        self.items = dict(cell.item_id)

    def has_item(self, item_id: str) -> bool:
        return item_id in self.items

    def item_world_pose(self, item_id: str):
        b = self.items.get(item_id)
        if b is None:
            return None
        return self.cell.d.xpos[b].copy(), self.cell.d.xquat[b].copy()

    def item_velocities(self, item_id: str):
        b = self.items.get(item_id)
        if b is None:
            return None
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.cell.m, self.cell.d, mujoco.mjtObj.mjOBJ_BODY, b, v, 0)
        return v[3:].copy(), v[:3].copy()          # (linear, angular), world frame

    def wake_item(self, item_id: str) -> bool:
        return True                                 # MuJoCo bodies do not sleep here


class MjAdapter(IsaacRobotAdapter):
    """WISEPACK's robot adapter contract on MuJoCo.

    grip = "weld":     attach_object activates a weld equality between the hand
                       and the pipe (WISEPACK's temporary fixed joint).
    grip = "friction": attach_object only records what is held. The pipe stays
                       in the hand by finger friction or not at all.
    """

    def __init__(self, cell: Cell, grip: str = "weld") -> None:
        super().__init__(cell.profile)
        self.cell = cell
        self.grip = grip
        self._holding: Optional[str] = None
        self._offset = np.zeros(3)
        self._model_valid = True
        self.targets = np.zeros(len(cell.arm_act))
        self.grip_target = np.array(self.profile.open_gripper_positions, float)

    # -- lifecycle (nothing to load: the model is the converted MJCF)
    def load(self, *, base_position, base_orientation) -> None: ...
    def initialise(self) -> None: ...
    def validate_model(self, *, preset: str = "") -> None: ...

    def reset(self) -> None:
        self.release_object()
        self.open_gripper()
        self.command_home()

    def stop_motion(self) -> None:
        self.command_joint_positions(self.get_joint_state()[:len(self.cell.arm_q)])

    # -- state
    def get_joint_state(self) -> np.ndarray:
        c = self.cell
        return np.concatenate([c.d.qpos[c.arm_q], c.d.qpos[c.grip_q]])

    def get_tcp_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        c = self.cell
        return c.d.xpos[c.hand_id].copy(), c.d.xquat[c.hand_id].copy()

    def is_home(self) -> bool:
        home = np.asarray(self.profile.home_joint_positions, float)
        return bool(np.max(np.abs(self.cell.d.qpos[self.cell.arm_q] - home)) < self.profile.home_tolerance_rad)

    # -- commands
    def command_home(self) -> None:
        c = self.cell
        home = np.asarray(self.profile.home_joint_positions, float)
        c.d.qpos[c.arm_q] = home
        c.d.qvel[c.arm_v] = 0
        mujoco.mj_forward(c.m, c.d)
        self.command_joint_positions(home)
        self.open_gripper()
        mujoco.mj_forward(c.m, c.d)

    def command_joint_positions(self, positions: Sequence[float]) -> None:
        # PhysX clamps each joint's speed to physxJoint:maxJointVelocity. MuJoCo
        # has no such limit. The drive's torque is kp x lead - kd x speed, so the
        # speed it can sustain is kp x lead / kd: limiting the target's lead over
        # the joint to vmax x kd / kp limits the sustained speed to vmax (patch 9).
        c = self.cell
        q = c.d.qpos[c.arm_q]
        step = c.arm_vmax * c.arm_kd_over_kp
        self.targets = np.clip(np.asarray(positions, float), q - step, q + step)
        c.d.ctrl[c.arm_act] = self.targets

    def command_tcp_pose(self, position, orientation) -> None:
        c = self.cell
        jacp = np.zeros((3, c.m.nv))
        jacr = np.zeros((3, c.m.nv))
        mujoco.mj_jacBody(c.m, c.d, jacp, jacr, c.hand_id)
        jac = np.vstack([jacp[:, c.arm_v], jacr[:, c.arm_v]])[None, :, :]
        q = c.d.qpos[c.arm_q].copy()
        opt = self.profile.kinematics_options
        delta = differential_ik_step(
            jac, c.d.xpos[c.hand_id][None, :], c.d.xquat[c.hand_id][None, :],
            position, orientation,
            damping=float(opt.get("damping", DEFAULT_DAMPING)),
            scale=float(opt.get("scale", DEFAULT_SCALE)),
            positions=q, rest_posture=self.profile.home_joint_positions,
            rest_gain=float(opt.get("rest_gain", 0.0)),
            singular_damping=float(opt.get("singular_damping", 0.0)),
            manipulability_threshold=float(opt.get("manipulability_threshold", 0.0)),
            max_joint_step=float(opt.get("max_joint_step_rad", 0.0)))
        self.command_joint_positions(q + np.asarray(delta).reshape(-1))

    def _command_gripper(self, positions) -> None:
        self.grip_target = np.asarray(positions, float).copy()
        for act, k in self.cell.grip_act:
            self.cell.d.ctrl[act] = self.grip_target[k]

    def open_gripper(self) -> None:
        self._command_gripper(self.profile.open_gripper_positions)

    def close_gripper(self) -> None:
        self._command_gripper(self.profile.closed_gripper_positions)

    # -- grasp
    def attach_object(self, item_path, item_id, item_position, item_orientation) -> None:
        c = self.cell
        hp, hq = self.get_tcp_pose()
        rel_p = q_rot(q_conj(hq), np.asarray(item_position, float) - hp)
        rel_q = q_mul(q_conj(hq), np.asarray(item_orientation, float))
        self._holding, self._offset = item_id, rel_p.copy()
        if self.grip == "weld":
            e = c.weld_id[item_id]
            # eq_data for a weld: anchor(3) in body2, relpos(3) and relquat(4) of body2 in body1, torquescale
            c.m.eq_data[e, 0:3] = 0.0
            c.m.eq_data[e, 3:6] = rel_p
            c.m.eq_data[e, 6:10] = rel_q
            c.m.eq_data[e, 10] = 1.0
            c.d.eq_active[e] = 1

    def release_object(self) -> None:
        c = self.cell
        if self._holding is not None and self.grip == "weld":
            c.d.eq_active[c.weld_id[self._holding]] = 0
        self._holding = None
        self._offset = np.zeros(3)

    @property
    def holding(self) -> Optional[str]:
        return self._holding

    @property
    def held_offset_m(self) -> np.ndarray:
        return self._offset.copy()


# --------------------------------------------------------------------------- #
# plan (identical to WisepackIsaacApp.prepare_smoke_run, minus the ROS publish)
# --------------------------------------------------------------------------- #
def smoke_commands(cell: Cell, preset: str, seed: int, count: int, scenario: Any = None) -> Tuple[Any, List[IsaacCommand]]:
    scenario = scenario or build_scenario(preset, seed=seed)
    plan = pack_optimized(scenario, config=OptimizerConfig(seed=seed, restarts=6))
    PlacementValidator().validate_plan(plan, scenario)
    index_of = {i.item_id: n for n, i in enumerate(scenario.items)}
    cmds = []
    for index, placement in enumerate(plan.ordered_placements[:count]):
        item = scenario.item(placement.item_id)
        container = plan.container(placement.container_id)
        cmds.append(IsaacCommand(
            command=IsaacCommandType.EXECUTE_ITEM, run_id=f"smoke-{preset}-{seed}",
            sequence_index=index, item_id=item.item_id, dimensions=dimensions_for(item),
            source_pose=table_pose_for_index(index_of[item.item_id], item, cell.layout),
            target_pose=placement_pose(placement), container_id=container.container_id,
            container_inner_mm=container.inner_size.to_dict(), plan_id=plan.plan_id,
            preset=preset, seed=seed, robot_id=cell.profile.robot_id, scenario_revision=0))
    return scenario, cmds


def strict_success(cell: Cell, item_id: str, container_id: str, inner_mm: dict,
                   motion: MotionConfig, scene: MjScene) -> Dict[str, Any]:
    """Phase 0 success rule: the pipe rests inside the bin, below the rim,
    slower than WISEPACK's thresholds (0.01 m/s and 0.10 rad/s)."""
    pos, quat = scene.item_world_pose(item_id)
    lin, ang = scene.item_velocities(item_id)
    ox, oy, oz = cell.layout.container_origin_for(container_id)
    ix, iy, iz = (mm_to_m(float(inner_mm[k])) for k in ("x", "y", "z"))
    inside = (ox <= pos[0] <= ox + ix) and (oy <= pos[1] <= oy + iy)
    below_rim = oz <= pos[2] <= oz + iz
    slow = float(np.linalg.norm(lin)) < motion.linear_velocity_threshold and \
        float(np.linalg.norm(ang)) < motion.angular_velocity_threshold
    return {"inside_footprint": bool(inside), "below_rim": bool(below_rim), "at_rest": bool(slow),
            "success": bool(inside and below_rim and slow),
            "speed_mps": float(np.linalg.norm(lin)), "spin_radps": float(np.linalg.norm(ang)),
            "position_m": pos.tolist(), "quat_wxyz": quat.tolist()}


def perturb_items(cell: Cell, seed: Optional[int], max_mm: float = 5.0, max_deg: float = 5.0) -> Dict[str, Any]:
    """Shift each pipe by up to `max_mm` in the table plane and turn it by up
    to `max_deg` about the vertical. seed None = no change."""
    out = {}
    if seed is None:
        return out
    rng = np.random.default_rng(seed)
    for item_id in sorted(cell.item_qadr):
        a = cell.item_qadr[item_id]
        r = max_mm / 1000.0 * math.sqrt(rng.uniform())
        th = rng.uniform(0, 2 * math.pi)
        yaw = math.radians(rng.uniform(-max_deg, max_deg))
        cell.d.qpos[a] += r * math.cos(th)
        cell.d.qpos[a + 1] += r * math.sin(th)
        cell.d.qpos[a + 3:a + 7] = q_mul([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], cell.d.qpos[a + 3:a + 7])
        out[item_id] = {"dx_mm": 1000 * r * math.cos(th), "dy_mm": 1000 * r * math.sin(th), "yaw_deg": math.degrees(yaw)}
    mujoco.mj_forward(cell.m, cell.d)
    return out


def run_episode(*, robot: str = "panda", preset: str = "isaac_cylinders_smoke", seed: int = 42,
                count: int = 4, grip: str = "weld", substeps: int = 8,
                perturb_seed: Optional[int] = None, record: bool = False,
                cell: Optional[Cell] = None, cell_kwargs: Optional[dict] = None,
                settle_frames: int = 120, quiet: bool = True, overrides: Optional[dict] = None,
                replay: Optional[dict] = None, frame_hook=None, grip_dwell: int = 0,
                parts: Optional[str] = None) -> Dict[str, Any]:
    """Run `count` pick-carry-place cycles. Returns per-item results and timing.

    replay: {"targets": [[arm targets + gripper targets] per frame], "events": {frame: [..]}}
            recorded elsewhere (Isaac Sim); the controller is then bypassed.
    """
    import contextlib
    import io
    cell = cell or Cell(robot, substeps=substeps, **(cell_kwargs or {}))
    cell.reset()
    applied = cell.apply_overrides(**overrides) if overrides else {}
    motion, scene, adapter = MotionConfig(), MjScene(cell), MjAdapter(cell, grip=grip)
    scenario = None
    if parts:                                   # items are given parts (scripts/parts_scenario.py), not the preset's pipes
        sys.path.insert(0, os.path.join(EXP, "scripts"))
        from parts_scenario import scenario_from_parts
        scenario = scenario_from_parts(parts, preset, seed)
    scenario, commands = smoke_commands(cell, preset, seed, count, scenario)
    unplanned = sorted(set(cell.item_bodies) - {c.item_id for c in commands}) if parts else []
    offsets = perturb_items(cell, perturb_seed)
    results: List[Dict[str, Any]] = []
    done: Dict[str, Any] = {}
    seq = PlacementSequence(scene=scene, layout=cell.layout, motion=motion, physics_dt=1.0 / CONTROL_HZ,
                            on_state=lambda *a, **k: None,
                            on_done=lambda item, outcome: done.update(item=item, outcome=outcome))
    seq.attach_robot(adapter)
    sink = io.StringIO()
    out = contextlib.redirect_stdout(sink) if quiet else contextlib.nullcontext()
    traj: List[List[float]] = []
    ncon: List[int] = []
    t_wall0 = time.perf_counter()
    t_cpu0 = time.process_time()
    frames = 0
    with out:
        adapter.command_home()
        for _ in range(settle_frames):          # WISEPACK: 120 frames before READY
            cell.step_frame()
            frames += 1
        start_poses = {i: scene.item_world_pose(i) for i in scene.items}
        t_item_wall = time.perf_counter()
        t_item_cpu = time.process_time()
        for cmd in commands:
            done.clear()
            f0 = frames
            w0, c0 = time.perf_counter(), time.process_time()
            con0 = len(ncon)
            states: Dict[str, int] = {}
            grasp_force: Dict[str, float] = {}
            dropped_at = None
            if not seq.begin(cmd):
                results.append({"item_id": cmd.item_id, "ok": False, "reason": "refused"})
                continue
            hold = 0
            while not done and frames - f0 < 20000:
                prev = seq.state.value
                if hold > 0:
                    hold -= 1          # controller paused while the fingers close (recorded deviation)
                else:
                    seq.step()
                    if grip_dwell and prev != "LIFT" and seq.state.value == "LIFT":
                        hold = grip_dwell
                if frame_hook is not None:
                    frame_hook(cell, seq, adapter, frames)
                states[seq.state.value] = states.get(seq.state.value, 0) + 1
                if seq.state.value in ("ATTACH", "LIFT") and states[seq.state.value] == 1 + (grip_dwell if seq.state.value == "LIFT" else 0):
                    grasp_force[seq.state.value] = cell.grasp_normal_force(cmd.item_id)
                    grasp_force["finger_gap_mm"] = float(1000 * np.sum(cell.d.qpos[cell.grip_q]))
                if record:
                    traj.append(adapter.targets.tolist() + adapter.grip_target.tolist()
                                + [1.0 if (adapter.holding and grip == "weld") else 0.0])
                cell.step_frame()
                frames += 1
                ncon.append(int(cell.d.ncon))
                if adapter.holding and dropped_at is None:
                    # distance between the held pipe and where the hand carries it
                    hp, hq = adapter.get_tcp_pose()
                    ip = scene.item_world_pose(cmd.item_id)[0]
                    slip = float(np.linalg.norm(q_rot(q_conj(hq), ip - hp) - adapter.held_offset_m))
                    if slip > 0.05:
                        dropped_at = {"frame": frames - f0, "state": seq.state.value, "slip_m": slip}
            outcome = done.get("outcome")
            strict = strict_success(cell, cmd.item_id, cmd.container_id, cmd.container_inner_mm, motion, scene)
            tgt, _ = pose_to_world(cmd.target_pose, cell.layout)
            rec = {
                "item_id": cmd.item_id, "sequence_index": cmd.sequence_index,
                "wisepack_ok": bool(outcome.ok) if outcome else False,
                "settled": bool(outcome.settled) if outcome else False,
                "timed_out": bool(outcome.timed_out) if outcome else False,
                "position_error_mm": outcome.position_error_mm if outcome else None,
                "axis_error_deg": outcome.axis_error_deg if outcome else None,
                "reasons": list(outcome.reasons) if outcome else ["no outcome within 20000 frames"],
                "target_world_m": [float(v) for v in tgt],
                "frames": frames - f0, "sim_s": (frames - f0) / CONTROL_HZ,
                "wall_s": time.perf_counter() - w0, "cpu_s": time.process_time() - c0,
                "mean_contacts": float(np.mean(ncon[con0:])) if len(ncon) > con0 else 0.0,
                "frames_per_state": states, "dropped": dropped_at, "grasp": grasp_force, **strict,
            }
            results.append(rec)
    total_wall = time.perf_counter() - t_wall0
    final = {i: {"position_m": scene.item_world_pose(i)[0].tolist(), "quat_wxyz": scene.item_world_pose(i)[1].tolist()}
             for i in scene.items}
    return {
        "robot": robot, "preset": preset, "seed": seed, "grip": grip, "count": count,
        "overrides": applied, "grip_dwell_frames": grip_dwell, "substeps": cell.substeps, "timestep_s": cell.dt, "perturb_seed": perturb_seed, "offsets": offsets,
        "items": results, "n_success": sum(r.get("success", False) for r in results), "not_planned": unplanned,
        "item_model": {i: {"radius_m": cell.item_dims[i][0], "length_m": cell.item_dims[i][1], "mass_kg": float(cell.m.body_mass[b])} for i, b in cell.item_id.items()},
        "frames": frames, "sim_s": frames / CONTROL_HZ, "wall_s": total_wall,
        "cpu_s": time.process_time() - t_cpu0,
        "pick_wall_s": time.perf_counter() - t_item_wall, "pick_cpu_s": time.process_time() - t_item_cpu,
        "mean_contacts": float(np.mean(ncon)) if ncon else 0.0,
        "final_poses": final,
        "start_poses": {i: {"position_m": p[0].tolist(), "quat_wxyz": p[1].tolist()} for i, p in start_poses.items()},
        "trajectory": traj if record else None,
        "log_tail": sink.getvalue()[-1500:] if quiet else "",
        "nan": bool(not np.all(np.isfinite(cell.d.qpos))),
    }


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--grip", default="weld")
    ap.add_argument("--count", type=int, default=1)
    ap.add_argument("--substeps", type=int, default=8)
    ap.add_argument("--perturb-seed", type=int, default=None)
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()
    r = run_episode(grip=a.grip, count=a.count, substeps=a.substeps, perturb_seed=a.perturb_seed, quiet=not a.verbose)
    for it in r["items"]:
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in it.items()
               if k in ("item_id", "success", "wisepack_ok", "settled", "position_error_mm", "axis_error_deg", "frames", "wall_s", "mean_contacts", "dropped", "reasons", "frames_per_state")})
    print("sim_s", round(r["sim_s"], 2), "wall_s", round(r["wall_s"], 2), "dt", r["timestep_s"], "nan", r["nan"])
    if not r["n_success"]:
        print(r["log_tail"])
