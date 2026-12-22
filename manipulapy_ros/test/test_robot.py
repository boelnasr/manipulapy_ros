import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from manipulapy_ros.robot import InertiaMissingError, PandaRobot

READY = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])
EXTENDED = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.571, 0.785])
ARM_JOINTS = tuple(f"panda_joint{i}" for i in range(1, 8))


def pose_error(actual: np.ndarray, expected: np.ndarray) -> tuple[float, float]:
    """Return (position error in m, rotation error in rad)."""
    rotation = Rotation.from_matrix(expected[:3, :3].T @ actual[:3, :3])
    return float(np.linalg.norm(actual[:3, 3] - expected[:3, 3])), float(rotation.magnitude())


def random_q(robot: PandaRobot, rng: np.random.Generator) -> np.ndarray:
    return rng.uniform(robot.joint_limits[:, 0], robot.joint_limits[:, 1])


def assert_solves(robot: PandaRobot, solution: np.ndarray, target: np.ndarray) -> None:
    position, rotation = pose_error(robot.fk(solution), target)
    assert position <= 1e-4 and rotation <= 1e-3
    assert np.all(solution >= robot.joint_limits[:, 0])
    assert np.all(solution <= robot.joint_limits[:, 1])


def test_joint_names_are_the_seven_arm_joints(robot, reference):
    assert robot.joint_names == ARM_JOINTS == tuple(reference["joint_names"])


def test_limits_use_soft_limits(robot, reference):
    np.testing.assert_allclose(robot.joint_limits, reference["joint_limits"], atol=1e-12)


def test_wrong_base_link_is_rejected(panda_xml):
    with pytest.raises(ValueError, match="panda_link1"):
        PandaRobot(panda_xml, base_link="panda_link1")


def test_fk_matches_reference(robot, reference):
    assert len(reference["states"]) == 20
    for state in reference["states"]:
        expected = np.eye(4)
        expected[:3, :3] = Rotation.from_quat(state["quaternion_xyzw"]).as_matrix()
        expected[:3, 3] = state["position"]
        position, rotation = pose_error(robot.fk(state["q"]), expected)
        assert position <= 1e-6 and rotation <= 1e-6


def test_dynamics_match_reference(robot, reference):
    assert len(reference["states"]) == 20
    for state in reference["states"]:
        tau = robot.inverse_dynamics(state["q"], state["dq"], state["ddq"])
        np.testing.assert_allclose(tau, state["tau"], rtol=0, atol=1e-6)


def test_zero_gravity_holding_torque_is_zero(robot):
    zero = np.zeros(7)
    tau = robot.inverse_dynamics(READY, zero, zero, gravity=[0.0, 0.0, 0.0])
    np.testing.assert_allclose(tau, zero, atol=1e-9)


def test_plain_panda_urdf_has_no_dynamics(plain_panda_xml):
    robot = PandaRobot(plain_panda_xml)
    assert robot.fk(READY).shape == (4, 4)
    zero = np.zeros(7)
    with pytest.raises(InertiaMissingError) as error:
        robot.inverse_dynamics(READY, zero, zero)
    for name in ARM_JOINTS:
        assert name in str(error.value)


def test_overflowing_dynamics_are_rejected(robot):
    zero = np.zeros(7)
    for huge in (np.full(7, 1e200), np.full(7, 1e308)):
        with pytest.raises(ValueError, match="torques"):
            robot.inverse_dynamics(READY, huge, zero)


def test_ik_round_trip_near_seed(robot):
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = random_q(robot, rng)
        target = robot.fk(q)
        result = robot.solve_ik(target, seed=q + rng.uniform(-0.1, 0.1, 7), timeout=0.2, rng=rng)
        assert result.solution is not None
        assert_solves(robot, result.solution, target)


def test_ik_cold_start(robot):
    rng = np.random.default_rng(2)
    solved = 0
    for _ in range(100):
        target = robot.fk(random_q(robot, rng))
        result = robot.solve_ik(target, timeout=0.2, rng=rng)
        if result.solution is not None:
            assert_solves(robot, result.solution, target)
            solved += 1
    assert solved >= 90, f"solved {solved}/100"


def test_ik_unreachable_returns_none_in_time(robot):
    target = robot.fk(READY)
    target[0, 3] = 2.0
    start = time.monotonic()
    result = robot.solve_ik(target, timeout=0.2, rng=np.random.default_rng(3))
    elapsed = time.monotonic() - start
    assert result.solution is None
    assert result.attempts > 1
    assert 0.2 <= elapsed < 0.35, elapsed


def test_ik_without_timeout_is_a_single_attempt(robot):
    target = robot.fk(READY)
    target[0, 3] = 2.0
    assert robot.solve_ik(target).attempts == 1


def test_ik_clamps_seed(robot):
    target = robot.fk(READY)
    seed = READY.copy()
    seed[0] = 10.0
    result = robot.solve_ik(target, seed=seed, timeout=0.2, rng=np.random.default_rng(4))
    assert result.solution is not None
    assert_solves(robot, result.solution, target)


def test_manipulability_ready_pose(robot):
    data = robot.manipulability(READY)
    assert data.w == pytest.approx(0.0802, rel=1e-2)
    assert data.sigma_min == pytest.approx(0.2106, rel=1e-2)
    assert data.condition_number == pytest.approx(9.40, rel=1e-2)
    assert data.near_singular is False


def test_manipulability_singular(robot):
    data = robot.manipulability(EXTENDED)
    assert data.near_singular is True
    assert data.condition_number > 1000.0


def test_rejects_bad_input(robot):
    zero = np.zeros(7)
    nan = np.full(7, np.nan)
    target = robot.fk(READY)
    for bad_q in (np.zeros(6), np.zeros(8), nan):
        with pytest.raises(ValueError):
            robot.fk(bad_q)
        with pytest.raises(ValueError):
            robot.manipulability(bad_q)
        with pytest.raises(ValueError):
            robot.inverse_dynamics(zero, bad_q, zero)
        with pytest.raises(ValueError):
            robot.solve_ik(target, seed=bad_q)
    with pytest.raises(ValueError):
        robot.inverse_dynamics(zero, zero, zero, gravity=[0.0, -9.81])
    scaled, mirrored, not_finite = target.copy(), target.copy(), target.copy()
    scaled[:3, :3] *= 1.1
    mirrored[:3, 0] *= -1.0
    not_finite[0, 3] = np.nan
    for bad_target in (scaled, mirrored, not_finite, np.eye(3)):
        with pytest.raises(ValueError):
            robot.solve_ik(bad_target)
    with pytest.raises(ValueError):
        robot.solve_ik(target, timeout=float("nan"))
