"""Headless demo with mock hardware: MoveIt solves and plans through ManipulaPy. Units: m, rad."""

import os
import signal
import subprocess
import time
import unittest
from pathlib import Path

import launch_testing.actions
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from manipulapy_msgs.msg import Manipulability
from manipulapy_msgs.srv import ComputeFK
from moveit_msgs.msg import Constraints, MoveItErrorCodes, OrientationConstraint, PositionConstraint
from moveit_msgs.srv import GetMotionPlan, GetPositionIK
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
GOAL = [0.5, -0.5, 0.3, -2.0, 0.2, 1.7, 0.9]  # rad, collision free and away from the start state


def generate_test_description():
    demo = Path(get_package_share_directory("manipulapy_bringup"), "launch", "demo.launch.py")
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(demo)), launch_arguments={"rviz": "false"}.items()
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestDemo(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_demo")
        cls.ik_solves = []  # one message per IK solve by manipulapy_node
        cls.states = []  # one message per processed /joint_states
        cls.joints = []
        cls.node.create_subscription(
            Manipulability, "/manipulapy_node/ik_manipulability", cls.ik_solves.append, 10
        )
        cls.node.create_subscription(
            Manipulability, "/manipulapy_node/manipulability", cls.states.append, 10
        )
        cls.node.create_subscription(JointState, "/joint_states", cls.joints.append, 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, condition, timeout=60.0):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(condition())

    def call(self, service_type, name, request):
        client = self.node.create_client(service_type, name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=60.0), f"{name} is not up")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
            self.assertTrue(future.done(), f"no reply from {name}")
            return future.result()
        finally:
            self.node.destroy_client(client)

    def fk(self, q):
        response = self.call(
            ComputeFK,
            "/manipulapy_node/compute_fk",
            ComputeFK.Request(joint_names=ARM_JOINTS, positions=q),
        )
        self.assertEqual(response.status, ComputeFK.Response.SUCCESS, response.message)
        return response.pose

    def compute_ik(self, target: PoseStamped):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name, ik.pose_stamped = "panda_arm", "panda_link8", target
        ik.robot_state.is_diff = True
        ik.avoid_collisions = True
        return self.call(GetPositionIK, "/compute_ik", request)

    def wait_until_connected(self, target: PoseStamped):
        """
        Wait until MoveIt's IK requests get replies from a node that has just started.

        MoveIt sees the service slightly before replies reach it, so early requests time out.
        """
        start = time.monotonic()
        failures = 0
        while self.compute_ik(target).error_code.val != MoveItErrorCodes.SUCCESS:
            failures += 1
            self.assertLess(time.monotonic() - start, 5.0, "IK did not start working")
        print(f"IK connected after {time.monotonic() - start:.2f} s, {failures} failed requests")

    def assert_ik_solves(self, target: PoseStamped):
        self.ik_solves.clear()
        response = self.compute_ik(target)
        self.assertEqual(response.error_code.val, MoveItErrorCodes.SUCCESS)
        self.spin_until(lambda: self.ik_solves, 5.0)  # our solver, not another one

    def test_1_ik_and_planning_use_manipulapy(self):
        self.spin_until(lambda: self.states)  # mock hardware is publishing joint states
        target = self.fk(GOAL)
        self.wait_until_connected(target)
        self.assert_ik_solves(target)

        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = "panda_arm"
        plan.start_state.is_diff = True
        plan.allowed_planning_time = 5.0
        position = PositionConstraint(header=target.header, link_name="panda_link8", weight=1.0)
        position.constraint_region.primitives = [
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[1e-3])
        ]
        position.constraint_region.primitive_poses = [target.pose]
        orientation = OrientationConstraint(
            header=target.header,
            link_name="panda_link8",
            orientation=target.pose.orientation,
            absolute_x_axis_tolerance=1e-2,
            absolute_y_axis_tolerance=1e-2,
            absolute_z_axis_tolerance=1e-2,
            weight=1.0,
        )
        plan.goal_constraints = [
            Constraints(position_constraints=[position], orientation_constraints=[orientation])
        ]
        self.ik_solves.clear()
        response = self.call(GetMotionPlan, "/plan_kinematic_path", request).motion_plan_response
        self.assertEqual(response.error_code.val, MoveItErrorCodes.SUCCESS)
        self.spin_until(lambda: self.ik_solves, 5.0)  # the goal was sampled with our solver

        trajectory = response.trajectory.joint_trajectory
        last = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        reached = self.fk([last[name] for name in ARM_JOINTS]).pose.position
        for axis in "xyz":
            self.assertAlmostEqual(
                getattr(reached, axis), getattr(target.pose.position, axis), delta=2e-3
            )

    def run_example(self, *args):
        return subprocess.run(
            ["ros2", "run", "manipulapy_bringup", "example.py", *args],
            capture_output=True, text=True, timeout=60.0,
        )

    def hand_position(self):
        self.joints.clear()
        self.spin_until(lambda: self.joints)
        angles = dict(zip(self.joints[-1].name, self.joints[-1].position))
        return self.fk([angles[name] for name in ARM_JOINTS]).pose.position

    def test_2_example_script(self):
        start = self.hand_position()

        planned = self.run_example("--dz", "-0.1")
        self.assertEqual(planned.returncode, 0, planned.stderr)
        self.assertIn("Only planned", planned.stdout)
        self.assertAlmostEqual(self.hand_position().z, start.z, delta=1e-4)  # did not move

        unreachable = self.run_example("--dx", "5", "--execute")
        self.assertNotEqual(unreachable.returncode, 0)
        self.assertIn("solve_ik failed", unreachable.stderr)
        self.assertAlmostEqual(self.hand_position().z, start.z, delta=1e-4)

        executed = self.run_example("--dz", "-0.1", "--execute")
        self.assertEqual(executed.returncode, 0, executed.stderr)
        end = self.hand_position()
        for axis, offset in (("x", 0.0), ("y", 0.0), ("z", -0.1)):
            self.assertAlmostEqual(getattr(end, axis), getattr(start, axis) + offset, delta=5e-3)

    def test_3_ctrl_c_stops_the_motion(self):
        start = self.hand_position().x
        example = subprocess.Popen(
            ["ros2", "run", "manipulapy_bringup", "example.py", "--dx", "0.3", "--execute"],
            stderr=subprocess.PIPE, text=True, start_new_session=True,
            # A shell's background jobs ignore Ctrl-C and would pass that on to the example.
            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL),
        )
        try:
            self.spin_until(lambda: self.hand_position().x > start + 0.03, 30.0)
            os.killpg(example.pid, signal.SIGINT)  # like Ctrl-C in a terminal
            _, errors = example.communicate(timeout=20.0)
        finally:
            if example.poll() is None:
                os.killpg(example.pid, signal.SIGKILL)
        self.assertNotEqual(example.returncode, 0)
        self.assertIn("Motion cancelled", errors)
        stopped = self.hand_position().x
        self.assertLess(stopped, start + 0.25)
        time.sleep(1.0)
        self.assertAlmostEqual(self.hand_position().x, stopped, delta=1e-3)

    def test_4_node_killed_and_restarted(self, proc_info):
        self.spin_until(lambda: self.states)
        target = self.fk(GOAL)
        self.assert_ik_solves(target)

        name = next(n for n in proc_info.process_names() if "manipulapy_node" in n)
        pid = proc_info[name].pid
        command = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")[:-1]
        os.kill(pid, signal.SIGKILL)
        proc_info.assertWaitForShutdown(process=name, timeout=10.0)

        start = time.monotonic()
        response = self.compute_ik(target)  # a reply at all means move_group survived
        self.assertNotEqual(response.error_code.val, MoveItErrorCodes.SUCCESS)
        self.assertLess(time.monotonic() - start, 5.0)

        restarted = subprocess.Popen(command)
        self.addCleanup(restarted.wait, 10)
        self.addCleanup(restarted.terminate)  # cleanups run last in, first out
        rclpy.spin_once(self.node, timeout_sec=0.5)  # drain what the dead node had sent
        self.states.clear()
        self.spin_until(lambda: self.states)
        self.wait_until_connected(target)
        self.assert_ik_solves(target)
