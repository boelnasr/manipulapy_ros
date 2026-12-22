"""
Panda arm model on ManipulaPy's public API, free of ROS.

Units are SI (m, rad, s, Nm). Poses are 4x4 transforms of the tip link expressed in
the base link frame. Joint vectors follow ``PandaRobot.joint_names``.
"""

import time
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from ManipulaPy.dynamics import ManipulatorDynamics
from ManipulaPy.kinematics import SerialManipulator
from ManipulaPy.urdf import URDF
from ManipulaPy.utils import extract_omega_list, extract_r_list
from scipy.spatial.transform import Rotation

_GRAVITY = (0.0, 0.0, -9.81)  # m/s^2, base frame
_POSITION_TOLERANCE = 1e-4  # m
_ROTATION_TOLERANCE = 1e-3  # rad
_ITERATIONS_PER_ATTEMPT = 60


class InertiaMissingError(RuntimeError):
    """The model lacks the inertia data that inverse dynamics needs."""


@dataclass(frozen=True)
class ManipulabilityData:
    """
    Singularity measures of the space Jacobian at one configuration.

    The Jacobian mixes metres and radians, so ``sigma_min`` and ``condition_number``
    are comparable only for the same robot and base frame.
    """

    w: float  # sqrt(det(J J^T))
    sigma_min: float
    condition_number: float  # inf when singular
    near_singular: bool


@dataclass(frozen=True)
class IKResult:
    """Outcome of one IK request."""

    solution: np.ndarray | None  # rad, None when not solved
    attempts: int


def _fix_joints_off_chain(urdf_xml: str, tip_link: str) -> str:
    """
    Fix every movable joint that is not between the root and ``tip_link``, at zero.

    ManipulaPy drops the mass behind movable joints outside the chain (the fingers).
    """
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError as error:
        raise ValueError(f"robot description is not valid XML: {error}") from error

    # Direct children only: <ros2_control> holds <joint> elements too.
    joints = root.findall("joint")
    by_child = {joint.find("child").get("link"): joint for joint in joints}
    chain = set()
    link = tip_link
    while link in by_child:
        joint = by_child.pop(link)  # pop, so that a cyclic model cannot loop forever
        chain.add(joint.get("name"))
        link = joint.find("parent").get("link")

    for joint in joints:
        if joint.get("name") not in chain:
            joint.set("type", "fixed")
            for mimic in joint.findall("mimic"):
                joint.remove(mimic)
    return ET.tostring(root, encoding="unicode")


class PandaRobot:
    """Kinematics, inverse dynamics and manipulability of the arm up to ``tip_link``."""

    joint_names: tuple[str, ...]
    joint_limits: np.ndarray  # (n, 2), rad

    def __init__(
        self,
        urdf_xml: str,
        base_link: str = "panda_link0",
        tip_link: str = "panda_link8",
        near_singular_condition: float = 1000.0,
    ) -> None:
        urdf = URDF.from_xml_string(_fix_joints_off_chain(urdf_xml, tip_link))
        if urdf.root_link.name != base_link:
            raise ValueError(f"model root is {urdf.root_link.name}, expected {base_link}")
        # The tip is explicit: the default one is a finger and gives 8 joints.
        model = urdf.extract_screw_axes(tip_link=tip_link)
        self.joint_names = tuple(model["joint_names"])
        self.joint_limits = self._tightest_limits(urdf, model["joint_limits"])
        self._near_singular_condition = near_singular_condition
        self._massless_joints = self._find_massless_joints(urdf)

        omega_list = extract_omega_list(model["S_list"])
        self._kinematics = SerialManipulator(
            M_list=model["M"],
            omega_list=omega_list,
            S_list=model["S_list"],
            B_list=model["B_list"],
            joint_limits=[tuple(limit) for limit in self.joint_limits],
        )
        # Not to_manipulator_dynamics(): it has no tip option.
        self._dynamics = ManipulatorDynamics(
            M_list=model["M"],
            omega_list=omega_list,
            r_list=extract_r_list(model["S_list"]),
            b_list=None,
            S_list=model["S_list"],
            B_list=model["B_list"],
            Glist=model["G_list"],
            Mlist_per_link=model["Mlist_per_link"],
        )
        self._warm_up()

    def _tightest_limits(self, urdf: URDF, hard_limits: list) -> np.ndarray:
        """Intersect <limit> with the soft limits MoveIt enforces and ManipulaPy ignores."""
        limits = np.array(hard_limits, dtype=float)
        joints = {joint.name: joint for joint in urdf.joints}
        for row, name in zip(limits, self.joint_names):
            safety = joints[name].safety
            # URDF defaults both soft limits to 0 when only the gains are given.
            if safety and safety.soft_lower_limit < safety.soft_upper_limit:
                row[0] = max(row[0], safety.soft_lower_limit)
                row[1] = min(row[1], safety.soft_upper_limit)
        return limits

    def _find_massless_joints(self, urdf: URDF) -> list[str]:
        """
        Name the arm joints that move no mass, counting links fixed to their child.

        ManipulaPy would otherwise return plausible torques for them.
        """
        links = {link.name: link for link in urdf.links}
        joints = {joint.name: joint for joint in urdf.joints}
        massless = []
        for name in self.joint_names:
            body = [joints[name].child]
            for parent in body:  # grows while iterating
                body += [
                    joint.child
                    for joint in urdf.joints
                    if joint.parent == parent and joint.joint_type.name == "FIXED"
                ]
            mass = sum(links[link].inertial.mass for link in body if links[link].inertial)
            if mass <= 0.0:
                massless.append(name)
        return massless

    def _warm_up(self) -> None:
        """Compile ManipulaPy's kernels now, so that the first request is not slow."""
        middle = self.joint_limits.mean(axis=1)
        self.solve_ik(self.fk(middle))
        self.manipulability(middle)
        if not self._massless_joints:
            zero = np.zeros(len(self.joint_names))
            self.inverse_dynamics(middle, zero, zero)

    def _vector(self, values: Sequence[float], name: str) -> np.ndarray:
        """Return ``values`` as a finite float array with one entry per joint."""
        vector = np.asarray(values, dtype=float)
        if vector.shape != (len(self.joint_names),) or not np.isfinite(vector).all():
            raise ValueError(f"{name} must hold {len(self.joint_names)} finite values")
        return vector

    def fk(self, q: Sequence[float]) -> np.ndarray:
        """Pose of the tip in the base frame (4x4, m) at joint positions ``q`` (rad)."""
        return np.asarray(self._kinematics.forward_kinematics(self._vector(q, "q")))

    def solve_ik(
        self,
        target: np.ndarray,
        seed: Sequence[float] | None = None,
        timeout: float = 0.0,
        rng: np.random.Generator | None = None,
    ) -> IKResult:
        """
        Find joint positions (rad) that put the tip at ``target`` (4x4 in the base frame).

        The first attempt starts at ``seed``, clamped to the limits (default: middle of
        the range), later ones at random configurations until ``timeout`` (s) runs out.
        ``timeout <= 0`` means a single attempt. An attempt cannot be interrupted, so
        the call may overrun the timeout by one attempt.
        """
        start = time.monotonic()
        target = np.asarray(target, dtype=float)
        if not (
            target.shape == (4, 4)
            and np.isfinite(target).all()
            and np.allclose(target[:3, :3].T @ target[:3, :3], np.eye(3), atol=1e-6)
            and np.linalg.det(target[:3, :3]) > 0.0
            and np.allclose(target[3], [0.0, 0.0, 0.0, 1.0])
        ):
            raise ValueError("target must be a finite rigid 4x4 transform")
        if not np.isfinite(timeout):
            raise ValueError("timeout must be finite")
        lower, upper = self.joint_limits.T
        guess = (
            (lower + upper) / 2 if seed is None
            else np.clip(self._vector(seed, "seed"), lower, upper)
        )
        rng = rng or np.random.default_rng()

        attempts = 0
        while True:
            attempts += 1
            q, _, _ = self._kinematics.iterative_inverse_kinematics(
                target,
                guess,
                eomg=_ROTATION_TOLERANCE,
                ev=_POSITION_TOLERANCE,
                max_iterations=_ITERATIONS_PER_ATTEMPT,
            )
            q = np.array(q, dtype=float)
            if self._reaches(q, target):
                return IKResult(q, attempts)
            if time.monotonic() - start >= timeout:
                return IKResult(None, attempts)
            guess = rng.uniform(lower, upper)

    def _reaches(self, q: np.ndarray, target: np.ndarray) -> bool:
        """Check a candidate against the limits and FK instead of the solver's flag."""
        lower, upper = self.joint_limits.T
        if not np.all((q >= lower) & (q <= upper)):  # also rejects NaN
            return False
        pose = self.fk(q)
        rotation = Rotation.from_matrix(target[:3, :3].T @ pose[:3, :3]).magnitude()
        return bool(
            np.linalg.norm(pose[:3, 3] - target[:3, 3]) <= _POSITION_TOLERANCE
            and rotation <= _ROTATION_TOLERANCE
        )

    def manipulability(self, q: Sequence[float]) -> ManipulabilityData:
        """Singularity measures of the space Jacobian at ``q`` (rad)."""
        jacobian = np.asarray(self._kinematics.jacobian(self._vector(q, "q"), frame="space"))
        sigma = np.linalg.svd(jacobian, compute_uv=False)  # descending
        singular = sigma[-1] <= 1e-12 * sigma[0]
        condition = float("inf") if singular else float(sigma[0] / sigma[-1])
        return ManipulabilityData(
            w=float(np.prod(sigma)),
            sigma_min=float(sigma[-1]),
            condition_number=condition,
            near_singular=condition > self._near_singular_condition,
        )

    def inverse_dynamics(
        self,
        q: Sequence[float],
        dq: Sequence[float],
        ddq: Sequence[float],
        gravity: Sequence[float] | None = None,
    ) -> np.ndarray:
        """
        Joint torques (Nm) for the motion ``q`` (rad), ``dq`` (rad/s), ``ddq`` (rad/s^2).

        ``gravity`` is in the base frame (m/s^2), default [0, 0, -9.81]. No external
        force acts on the tip.
        """
        q, dq, ddq = self._vector(q, "q"), self._vector(dq, "dq"), self._vector(ddq, "ddq")
        g = np.asarray(_GRAVITY if gravity is None else gravity, dtype=float)
        if g.shape != (3,) or not np.isfinite(g).all():
            raise ValueError("gravity must hold 3 finite values")
        if self._massless_joints:
            raise InertiaMissingError(
                f"no mass moved by: {', '.join(self._massless_joints)}"
            )
        tau = np.asarray(self._dynamics.inverse_dynamics(q, dq, ddq, g, np.zeros(6)))
        if not np.isfinite(tau).all():  # finite inputs can still overflow
            raise ValueError("torques are not finite; the inputs are too large")
        return tau
