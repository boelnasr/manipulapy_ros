"""Start the real node process and talk to it over ROS. Units: m, rad, s, Nm."""

import json
import math
import subprocess
import sys
import time

import domain_coordinator
import numpy as np
import pytest
import rclpy
from manipulapy_msgs.msg import Manipulability
from manipulapy_msgs.srv import ComputeDynamics, ComputeFK, SolveIK
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
SEED = [0.1, -0.7, 0.1, -2.2, 0.1, 1.5, 0.7]
POSITION = (0.3070, 0.0, 0.5903)
QUATERNION = (0.9240, -0.3825, 0.0, 0.0)  # xyzw
HOLDING_TORQUE = [0.000, -4.407, -0.644, 22.647, 0.634, 2.395, 0.000]


def start_node(tmp_path, urdf_xml, namespace=""):
    """Run the node in its own process with this interpreter, which has ManipulaPy."""
    params = tmp_path / "params.yaml"  # JSON is valid YAML
    params.write_text(json.dumps({"/**": {"ros__parameters": {"robot_description": urdf_xml}}}))
    command = [sys.executable, "-m", "manipulapy_ros.node", "--ros-args"]
    command += ["--params-file", str(params)]
    if namespace:
        command += ["-r", f"__ns:={namespace}"]
    return subprocess.Popen(command)


def stop(process):
    process.terminate()
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


@pytest.fixture(scope="module")
def own_domain():
    """Keep our real node away from the plugin tests' fake one, even if the shell sets a domain."""
    with domain_coordinator.domain_id() as domain, pytest.MonkeyPatch.context() as patch:
        patch.setenv("ROS_DOMAIN_ID", str(domain))
        yield


@pytest.fixture(scope="module")
def client(own_domain):
    rclpy.init()
    node = rclpy.create_node("test_client")
    yield node
    node.destroy_node()
    rclpy.shutdown()


@pytest.fixture(scope="module")
def server(own_domain, tmp_path_factory, panda_xml):
    process = start_node(tmp_path_factory.mktemp("panda"), panda_xml)
    yield process
    stop(process)


def call(node, service_type, name, request):
    client = node.create_client(service_type, name)
    try:
        assert client.wait_for_service(timeout_sec=60.0), f"{name} is not up"
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        assert future.done(), f"no reply from {name}"
        return future.result()
    finally:
        node.destroy_client(client)


def spin_until(node, condition, timeout=10.0):
    end = time.monotonic() + timeout
    while not condition() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
    return condition()


def ik_request(position=POSITION, quaternion=QUATERNION, frame="panda_link0"):
    request = SolveIK.Request(joint_names=ARM_JOINTS, seed=SEED, timeout=0.2)
    request.target_pose.header.frame_id = frame
    pose = request.target_pose.pose
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    orientation = pose.orientation
    orientation.x, orientation.y, orientation.z, orientation.w = map(float, quaternion)
    return request


def solve(node, request, namespace=""):
    return call(node, SolveIK, f"{namespace}/manipulapy_node/solve_ik", request)


def fk(node, positions, names=ARM_JOINTS):
    request = ComputeFK.Request(joint_names=names, positions=positions)
    return call(node, ComputeFK, "/manipulapy_node/compute_fk", request)


def dynamics(node, namespace="", **fields):
    values = {"joint_names": ARM_JOINTS, "q": READY, "dq": [0.0] * 7, "ddq": [0.0] * 7}
    request = ComputeDynamics.Request(**{**values, **fields})
    return call(node, ComputeDynamics, f"{namespace}/manipulapy_node/compute_dynamics", request)


def pose_error(pose, position=POSITION, quaternion=QUATERNION):
    """Return (position error in m, rotation error in rad)."""
    p, o = pose.position, pose.orientation
    actual = Rotation.from_quat([o.x, o.y, o.z, o.w])
    error = (Rotation.from_quat(quaternion).inv() * actual).magnitude()
    return float(np.linalg.norm(np.subtract([p.x, p.y, p.z], position))), float(error)


def assert_reaches_ready_pose(node, solution):
    position, rotation = pose_error(fk(node, solution).pose.pose)
    assert position <= 5e-4 and rotation <= 2e-3  # the example pose is rounded to 4 digits


def assert_ready_manipulability(data):
    assert data.header.frame_id == "panda_link0"
    assert data.header.stamp.sec > 0
    assert data.w == pytest.approx(0.0802, rel=1e-2)
    assert data.sigma_min == pytest.approx(0.2106, rel=1e-2)
    assert data.condition_number == pytest.approx(9.40, rel=1e-2)
    assert data.near_singular is False


def test_ik_example(server, client):
    response = solve(client, ik_request())
    assert response.status == SolveIK.Response.SUCCESS, response.message
    assert len(response.solution) == 7
    assert_reaches_ready_pose(client, response.solution)
    # The Panda is redundant, so the manipulability is that of whichever solution came back.
    expected = fk(client, response.solution).manipulability
    assert response.manipulability.w == pytest.approx(expected.w, rel=1e-9)
    assert response.manipulability.header.frame_id == "panda_link0"


def test_ik_publishes_manipulability_on_success_only(server, client):
    received = []
    subscription = client.create_subscription(
        Manipulability, "/manipulapy_node/ik_manipulability", received.append, 10
    )
    try:
        assert spin_until(client, lambda: subscription.get_publisher_count() == 1, 60.0)
        assert solve(client, ik_request(position=(2.0, 0.0, 0.5))).status != 0
        response = solve(client, ik_request())
        assert spin_until(client, lambda: received)
        spin_until(client, lambda: False, 0.3)
        assert len(received) == 1
        assert received[0] == response.manipulability
    finally:
        client.destroy_subscription(subscription)


def test_ik_unreachable(server, client):
    start = time.monotonic()
    response = solve(client, ik_request(position=(2.0, 0.0, 0.5)))
    assert time.monotonic() - start < 1.0
    assert response.status == SolveIK.Response.NO_SOLUTION
    assert response.message == "no solution within 0.2 s"
    assert len(response.solution) == 0


def test_ik_huge_timeout_is_capped(server, client):
    request = ik_request(position=(2.0, 0.0, 0.5))
    request.timeout = 1e9  # nanoseconds passed as seconds
    response = solve(client, request)  # waits 10 s at most
    assert response.status == SolveIK.Response.NO_SOLUTION
    assert response.message == "no solution within 5 s"


def test_ik_wrong_frame(server, client):
    response = solve(client, ik_request(frame="world"))
    assert response.status == SolveIK.Response.INVALID_REQUEST
    assert response.message == "target_pose must be in panda_link0, got world"


def test_reordered_joint_names(server, client):
    names = ARM_JOINTS[::-1]
    request = ik_request()
    request.joint_names = names
    for response in (solve(client, request), fk(client, READY, names),
                     dynamics(client, joint_names=names)):
        assert response.status == 2
        assert str(ARM_JOINTS) in response.message and str(names) in response.message


@pytest.mark.parametrize("change", [
    {"position": (math.nan, 0.0, 0.5)},
    {"position": (math.inf, 0.0, 0.5)},
    {"quaternion": (math.nan, 0.0, 0.0, 1.0)},
    {"quaternion": (0.0, 0.0, 0.0, 0.0)},
])
def test_bad_pose_is_rejected_and_the_node_keeps_working(server, client, change):
    response = solve(client, ik_request(**change))
    assert response.status == SolveIK.Response.INVALID_REQUEST
    assert response.message
    assert solve(client, ik_request()).status == SolveIK.Response.SUCCESS


@pytest.mark.parametrize("field, value", [
    ("seed", [0.0] * 6),
    ("seed", [math.nan] * 7),
    ("timeout", math.nan),
    ("timeout", math.inf),
])
def test_bad_ik_field_is_rejected(server, client, field, value):
    request = ik_request()
    setattr(request, field, value)
    assert solve(client, request).status == SolveIK.Response.INVALID_REQUEST


def test_non_unit_quaternion_is_normalized(server, client):
    response = solve(client, ik_request(quaternion=[5.0 * v for v in QUATERNION]))
    assert response.status == SolveIK.Response.SUCCESS, response.message
    assert_reaches_ready_pose(client, response.solution)


def test_empty_seed_and_seed_outside_limits(server, client):
    for seed in ([], [10.0] * 7):
        request = ik_request()
        request.seed = seed
        request.timeout = 2.0  # a far seed needs random restarts; speed is not tested here
        response = solve(client, request)
        assert response.status == SolveIK.Response.SUCCESS, response.message


def test_expired_stamp(server, client):
    request = ik_request()
    request.target_pose.header.stamp = client.get_clock().now().to_msg()
    request.target_pose.header.stamp.sec -= 10
    response = solve(client, request)
    assert response.status == SolveIK.Response.EXPIRED
    assert response.message and len(response.solution) == 0


def test_fresh_stamp_and_single_attempt_are_not_expired(server, client):
    for timeout in (0.2, 0.0):
        request = ik_request()
        request.timeout = timeout
        request.target_pose.header.stamp = client.get_clock().now().to_msg()
        assert solve(client, request).status == SolveIK.Response.SUCCESS


def test_request_that_waited_in_the_queue_expires(server, client):
    service = client.create_client(SolveIK, "/manipulapy_node/solve_ik")
    try:
        assert service.wait_for_service(timeout_sec=60.0)
        busy = ik_request(position=(2.0, 0.0, 0.5))
        busy.timeout = 0.5
        queued = ik_request()
        queued.timeout = 0.1
        first = service.call_async(busy)
        queued.target_pose.header.stamp = client.get_clock().now().to_msg()
        second = service.call_async(queued)
        assert spin_until(client, lambda: first.done() and second.done())
        assert first.result().status == SolveIK.Response.NO_SOLUTION
        assert second.result().status == SolveIK.Response.EXPIRED
    finally:
        client.destroy_client(service)


def test_fk_example(server, client):
    response = fk(client, [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])
    assert response.status == ComputeFK.Response.SUCCESS, response.message
    assert response.pose.header.frame_id == "panda_link0"
    position, rotation = pose_error(response.pose.pose)
    assert position <= 1e-4 and rotation <= 1e-3
    assert_ready_manipulability(response.manipulability)


def test_fk_bad_positions(server, client):
    for positions in ([0.0] * 6, [math.nan] * 7):
        assert fk(client, positions).status == ComputeFK.Response.INVALID_REQUEST
    assert fk(client, READY).status == ComputeFK.Response.SUCCESS


def test_dynamics_example(server, client):
    response = dynamics(client)
    assert response.status == ComputeDynamics.Response.SUCCESS, response.message
    np.testing.assert_allclose(response.tau, HOLDING_TORQUE, rtol=0, atol=1e-3)
    weightless = dynamics(client, gravity=[0.0, 0.0, 0.0])
    np.testing.assert_allclose(weightless.tau, np.zeros(7), atol=1e-9)


def test_dynamics_bad_input(server, client):
    for fields in ({"q": [0.0] * 6}, {"dq": [math.nan] * 7}, {"ddq": []}, {"gravity": [1.0]}):
        assert dynamics(client, **fields).status == ComputeDynamics.Response.INVALID_REQUEST
    assert dynamics(client).status == ComputeDynamics.Response.SUCCESS


def test_dynamics_without_inertias(tmp_path, client, plain_panda_xml):
    process = start_node(tmp_path, plain_panda_xml, namespace="/plain")
    try:
        response = dynamics(client, namespace="/plain")
        assert response.status == ComputeDynamics.Response.UNAVAILABLE
        assert all(name in response.message for name in ARM_JOINTS)
        assert solve(client, ik_request(), "/plain").status == SolveIK.Response.SUCCESS
    finally:
        stop(process)


def test_joint_states(server, client):
    received = []
    subscription = client.create_subscription(
        Manipulability, "/manipulapy_node/manipulability", received.append, 10
    )
    publisher = client.create_publisher(JointState, "/joint_states", 10)
    # Shuffled, with the fingers that MoveIt's joint_state_broadcaster also reports.
    order = [3, 0, 6, 1, 5, 2, 4]
    message = JointState()
    message.name = ["panda_finger_joint1"] + [ARM_JOINTS[i] for i in order]
    message.name.append("panda_finger_joint2")
    message.position = [0.04] + [READY[i] for i in order] + [0.04]
    message.header.stamp.sec = 123
    try:
        assert spin_until(client, lambda: subscription.get_publisher_count() == 1, 60.0)
        assert spin_until(client, lambda: publisher.get_subscription_count() == 1)

        incomplete = JointState(name=ARM_JOINTS[:6], position=READY[:6])
        short = JointState(name=ARM_JOINTS, position=READY[:6])
        not_finite = JointState(name=ARM_JOINTS, position=[math.nan] * 7)
        for bad in (incomplete, short, not_finite):
            publisher.publish(bad)
            spin_until(client, lambda: False, 0.2)
        assert received == []

        publisher.publish(message)
        assert spin_until(client, lambda: received)
        assert received[0].header.stamp.sec == 123
        assert_ready_manipulability(received[0])

        spin_until(client, lambda: False, 0.2)
        received.clear()
        end = time.monotonic() + 1.0
        while time.monotonic() < end:  # 100 Hz in, at most 10 Hz out
            publisher.publish(message)
            spin_until(client, lambda: False, 0.01)
        assert 5 <= len(received) <= 11, len(received)
    finally:
        client.destroy_publisher(publisher)
        client.destroy_subscription(subscription)
