#!/usr/bin/env python3
"""
Move the Panda's hand by a small offset, using ManipulaPy together with MoveIt.

Start demo.launch.py first. The script only plans, unless you pass --execute: then it moves
whatever arm MoveIt is connected to. In the demo that is always the simulated one.
"""

import argparse
import sys
import time

import rclpy
from manipulapy_msgs.srv import ComputeDynamics, ComputeFK, SolveIK
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
SPEED = 0.1  # fraction of the joint velocity and acceleration limits


def wait_for(node: Node, condition, timeout: float, what: str) -> None:
    """Process ROS messages until condition() is true; stop the script after timeout seconds."""
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            sys.exit(f"No {what} after {timeout:.0f} s. Is demo.launch.py running?")
        rclpy.spin_once(node, timeout_sec=0.05)


def call(node: Node, service_type, name: str, request):
    """Call one of manipulapy_node's services; stop the script if it reports a problem."""
    client = node.create_client(service_type, f"/manipulapy_node/{name}")
    wait_for(node, client.service_is_ready, 10.0, f"{name} service")
    future = client.call_async(request)
    wait_for(node, future.done, 10.0, f"reply from {name}")
    response = future.result()
    if response.status != service_type.Response.SUCCESS:
        sys.exit(f"{name} failed: {response.message}")
    return response


def current_joints(node: Node) -> list[float]:
    """Return the arm's joint angles in rad, in the order of JOINTS."""
    received = []
    subscription = node.create_subscription(JointState, "/joint_states", received.append, 10)
    wait_for(node, lambda: received, 10.0, "joint states")
    node.destroy_subscription(subscription)
    angles = dict(zip(received[-1].name, received[-1].position))  # also lists the fingers
    return [angles[name] for name in JOINTS]


def hand_pose(node: Node, q: list[float]):
    """Return the pose of panda_link8 in panda_link0 for the joint angles q (rad)."""
    return call(node, ComputeFK, "compute_fk", ComputeFK.Request(joint_names=JOINTS, positions=q)).pose


def show(label: str, pose) -> None:
    p = pose.pose.position
    print(f"{label:<18}x={p.x:z.3f} y={p.y:z.3f} z={p.z:z.3f} m")


def move(node: Node, q: list[float], execute: bool) -> None:
    """Let MoveIt plan a collision-free motion to the joint angles q (rad), and run it if asked."""
    goal = MoveGroup.Goal()
    goal.planning_options.plan_only = not execute
    goal.request.group_name = "panda_arm"
    goal.request.start_state.is_diff = True  # start from where the arm is now
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = SPEED
    goal.request.max_acceleration_scaling_factor = SPEED
    goal.request.goal_constraints = [
        Constraints(
            joint_constraints=[
                JointConstraint(
                    joint_name=name, position=angle, weight=1.0,
                    tolerance_above=1e-3, tolerance_below=1e-3,
                )
                for name, angle in zip(JOINTS, q)
            ]
        )
    ]

    client = ActionClient(node, MoveGroup, "/move_action")
    wait_for(node, client.server_is_ready, 10.0, "MoveIt action server")
    accepted = client.send_goal_async(goal)
    wait_for(node, accepted.done, 10.0, "answer from MoveIt")
    handle = accepted.result()
    if not handle.accepted:
        sys.exit("MoveIt rejected the request")
    result = handle.get_result_async()
    try:
        wait_for(node, result.done, 60.0, "result from MoveIt")
    except (KeyboardInterrupt, SystemExit):
        # Leaving without this would let the arm finish the motion on its own.
        cancelled = handle.cancel_goal_async()
        wait_for(node, cancelled.done, 5.0, "confirmation that the motion was cancelled")
        print("Motion cancelled", file=sys.stderr)
        raise

    result = result.result().result
    if result.error_code.val != MoveItErrorCodes.SUCCESS:
        sys.exit(f"MoveIt failed with error code {result.error_code.val} (see MoveItErrorCodes)")
    end = result.planned_trajectory.joint_trajectory.points[-1].time_from_start
    print(f"{'plan:':<18}{end.sec + end.nanosec * 1e-9:.1f} s of motion")


def main() -> None:
    parser = argparse.ArgumentParser(description="Move the Panda's hand by a small offset.")
    for axis, default in (("x", 0.0), ("y", 0.0), ("z", 0.1)):
        parser.add_argument(
            f"--d{axis}", type=float, default=default, metavar="M",
            help=f"offset along the base {axis} axis in m (default: {default})",
        )
    parser.add_argument("--execute", action="store_true", help="move the arm, not only plan")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    # Keep ROS alive on Ctrl-C, so that move() can still cancel a running motion.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("manipulapy_example")

    q = current_joints(node)
    target = hand_pose(node, q)
    show("current pose:", target)
    target.pose.position.x += args.dx
    target.pose.position.y += args.dy
    target.pose.position.z += args.dz
    show("target pose:", target)

    # Starting the search at the current angles favours a solution close to them.
    ik = call(
        node, SolveIK, "solve_ik",
        SolveIK.Request(target_pose=target, joint_names=JOINTS, seed=q, timeout=1.0),
    )
    solution = list(ik.solution)
    print(f"{'IK solution:':<18}{'  '.join(f'{angle:z.3f}' for angle in solution)} rad")
    quality = ik.manipulability
    print(f"{'manipulability:':<18}w={quality.w:.3f}, condition number={quality.condition_number:.1f}")
    if quality.near_singular:
        sys.exit("The target is too close to a singularity, stopping")

    still = [0.0] * len(JOINTS)
    torques = call(
        node, ComputeDynamics, "compute_dynamics",
        ComputeDynamics.Request(joint_names=JOINTS, q=solution, dq=still, ddq=still),
    ).tau
    print(f"{'holding torques:':<18}{'  '.join(f'{torque:z.2f}' for torque in torques)} Nm")

    move(node, solution, args.execute)
    if args.execute:
        show("reached pose:", hand_pose(node, current_joints(node)))
    else:
        print("Only planned. Add --execute to move the arm.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
