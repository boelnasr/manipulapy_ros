"""
ROS 2 interface to the Panda model: IK, FK, inverse dynamics and manipulability.

This file only converts, validates and sets status codes; the math is in ``robot.py``.
Units are SI (m, rad, s, Nm). Poses are the tip link in the base link frame and
quaternions are xyzw.
"""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from manipulapy_msgs.msg import Manipulability
from manipulapy_msgs.srv import ComputeDynamics, ComputeFK, SolveIK
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from manipulapy_ros.robot import InertiaMissingError, PandaRobot

# s; the executor is single-threaded, so one request must not hold it for long
_MAX_IK_TIMEOUT = 5.0


def _to_matrix(pose: Pose) -> np.ndarray:
    """Return the 4x4 transform of ``pose``, normalizing its quaternion."""
    q = pose.orientation
    quaternion = np.array([q.x, q.y, q.z, q.w])
    norm = np.linalg.norm(quaternion)
    if not (np.isfinite(norm) and norm > 0.0):
        raise ValueError("target_pose orientation must be a finite, non-zero quaternion")
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(quaternion / norm).as_matrix()
    matrix[:3, 3] = pose.position.x, pose.position.y, pose.position.z
    return matrix


class ManipulaPyNode(Node):
    """Serve one ``PandaRobot`` over services and publish its manipulability."""

    def __init__(self) -> None:
        super().__init__("manipulapy_node")
        urdf_xml = self.declare_parameter("robot_description", "").value
        if not urdf_xml:
            raise ValueError("parameter robot_description is required")
        self._base_link = self.declare_parameter("base_link", "panda_link0").value
        self._robot = PandaRobot(
            urdf_xml,
            base_link=self._base_link,
            tip_link=self.declare_parameter("tip_link", "panda_link8").value,
            near_singular_condition=self.declare_parameter(
                "near_singular_condition", 1000.0
            ).value,
        )
        self._period = 1.0 / self.declare_parameter("manipulability_rate", 10.0).value
        self._last_published = -math.inf

        self._state_publisher = self.create_publisher(Manipulability, "~/manipulability", 10)
        self._ik_publisher = self.create_publisher(Manipulability, "~/ik_manipulability", 10)
        # Best effort matches any publisher, and only the latest state is of interest.
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, qos_profile_sensor_data
        )
        self.create_service(SolveIK, "~/solve_ik", self._solve_ik)
        self.create_service(ComputeFK, "~/compute_fk", self._compute_fk)
        self.create_service(ComputeDynamics, "~/compute_dynamics", self._compute_dynamics)

    def _header(self) -> Header:
        return Header(stamp=self.get_clock().now().to_msg(), frame_id=self._base_link)

    def _manipulability(self, q: np.ndarray, header: Header) -> Manipulability:
        data = self._robot.manipulability(q)
        return Manipulability(
            header=header,
            w=data.w,
            sigma_min=data.sigma_min,
            condition_number=data.condition_number,
            near_singular=data.near_singular,
        )

    def _check_joint_names(self, names: list[str]) -> None:
        expected = list(self._robot.joint_names)
        if list(names) != expected:
            raise ValueError(f"expected joint_names {expected}, got {list(names)}")

    def _solve_ik(
        self, request: SolveIK.Request, response: SolveIK.Response
    ) -> SolveIK.Response:
        response.status = SolveIK.Response.INVALID_REQUEST
        header = request.target_pose.header
        try:
            if header.frame_id != self._base_link:
                raise ValueError(
                    f"target_pose must be in {self._base_link}, got {header.frame_id}"
                )
            self._check_joint_names(request.joint_names)
            if not math.isfinite(request.timeout):
                raise ValueError("timeout must be finite")
            target = _to_matrix(request.target_pose.pose)

            timeout = request.timeout
            stamp = header.stamp.sec + 1e-9 * header.stamp.nanosec
            # A single attempt has no time window, so it cannot expire.
            if stamp > 0.0 and timeout > 0.0:
                left = stamp + timeout - 1e-9 * self.get_clock().now().nanoseconds
                if left <= 0.0:
                    response.status = SolveIK.Response.EXPIRED
                    response.message = f"waited longer than {request.timeout:g} s"
                    return response
                timeout = min(timeout, left)  # the caller stops waiting at stamp + timeout

            seed = request.seed if len(request.seed) else None
            result = self._robot.solve_ik(
                target, seed=seed, timeout=min(timeout, _MAX_IK_TIMEOUT)
            )
        except ValueError as error:
            response.message = str(error)
            return response

        if result.solution is None:
            response.status = SolveIK.Response.NO_SOLUTION
            response.message = (
                f"no solution within {min(request.timeout, _MAX_IK_TIMEOUT):g} s"
                if request.timeout > 0.0
                else "no solution in one attempt"
            )
            return response
        response.status = SolveIK.Response.SUCCESS
        response.solution = result.solution.tolist()
        response.manipulability = self._manipulability(result.solution, self._header())
        self._ik_publisher.publish(response.manipulability)
        return response

    def _compute_fk(
        self, request: ComputeFK.Request, response: ComputeFK.Response
    ) -> ComputeFK.Response:
        try:
            self._check_joint_names(request.joint_names)
            transform = self._robot.fk(request.positions)
        except ValueError as error:
            response.status = ComputeFK.Response.INVALID_REQUEST
            response.message = str(error)
            return response
        response.status = ComputeFK.Response.SUCCESS
        response.pose.header = self._header()
        pose = response.pose.pose
        position, orientation = pose.position, pose.orientation
        position.x, position.y, position.z = transform[:3, 3].tolist()
        orientation.x, orientation.y, orientation.z, orientation.w = (
            Rotation.from_matrix(transform[:3, :3]).as_quat().tolist()
        )
        response.manipulability = self._manipulability(request.positions, response.pose.header)
        return response

    def _compute_dynamics(
        self, request: ComputeDynamics.Request, response: ComputeDynamics.Response
    ) -> ComputeDynamics.Response:
        try:
            self._check_joint_names(request.joint_names)
            gravity = request.gravity if len(request.gravity) else None
            tau = self._robot.inverse_dynamics(request.q, request.dq, request.ddq, gravity)
        except InertiaMissingError as error:
            response.status = ComputeDynamics.Response.UNAVAILABLE
            response.message = str(error)
        except ValueError as error:
            response.status = ComputeDynamics.Response.INVALID_REQUEST
            response.message = str(error)
        else:
            response.status = ComputeDynamics.Response.SUCCESS
            response.tau = tau.tolist()
        return response

    def _on_joint_state(self, message: JointState) -> None:
        now = time.monotonic()
        if now - self._last_published < self._period:
            return
        positions = dict(zip(message.name, message.position))
        q = np.array([positions.get(name, math.nan) for name in self._robot.joint_names])
        if not np.isfinite(q).all():  # an arm joint is missing or not a number
            return
        self._last_published = now
        header = Header(stamp=message.header.stamp, frame_id=self._base_link)
        self._state_publisher.publish(self._manipulability(q, header))


def main() -> None:
    rclpy.init()
    try:
        rclpy.spin(ManipulaPyNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
