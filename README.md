# manipulapy_ros

ROS2 (Jazzy) integration for [ManipulaPy](https://github.com/boelnasr/ManipulaPy) —
a MoveIt2-style wrapper exposing ManipulaPy's kinematics, dynamics, and
singularity/manipulability analysis as reusable ROS2 components, with ManipulaPy
slotting in as MoveIt2's IK/kinematics provider.

> **Status:** IK, FK, dynamics and manipulability work with MoveIt 2 on **mock hardware**.
> MoveIt plans the motions; planning with ManipulaPy itself is not included yet.
> Design: [`docs/design.md`](docs/design.md). Changes: [`CHANGELOG.md`](CHANGELOG.md).

![Dragging the goal in RViz, then Plan & Execute moves the simulated Panda there](docs/images/rviz_demo.gif)

## First steps

You only need Docker and Git. The first image build downloads several GB.

**1. Get the code and build it**

```bash
git clone https://github.com/boelnasr/manipulapy_ros.git
cd manipulapy_ros
docker build -t manipulapy_ros:jazzy - < Dockerfile
docker run --rm -it --name manipulapy -v "$PWD:/ws/src/manipulapy_ros:ro" -w /ws manipulapy_ros:jazzy bash

# inside the container
colcon build
source install/setup.bash
```

**2. Start the simulated Panda** and wait for `You can start planning now!`

```bash
ros2 launch manipulapy_bringup demo.launch.py rviz:=false
```

**3. Move the hand up by 10 cm**, from a second terminal:

```bash
docker exec -it manipulapy bash

# inside the container
source install/setup.bash
ros2 run manipulapy_bringup example.py --dz 0.1 --execute
```

The script prints the start pose, the IK solution, manipulability, holding torques and the
pose it reached. To drag the goal in RViz as shown above, see [Demo](#demo).

## Packages

| Package | Purpose |
|---|---|
| `manipulapy_msgs` | Services and messages |
| `manipulapy_ros` | `manipulapy_node`: all ManipulaPy math, offered as ROS services and topics |
| `manipulapy_kinematics_plugin` | Thin MoveIt `kinematics::KinematicsBase` plugin that calls the node |
| `manipulapy_bringup` | Panda demo launch file and `kinematics.yaml` |

## Requirements

- ROS 2 **Jazzy** (Ubuntu 24.04) with MoveIt 2 and `ros2_control`
- **`ManipulaPy>=1.5.0`** in its own Python environment, because it needs NumPy 2 and
  Jazzy ships 1.26. Tested with 1.5.1

The [`Dockerfile`](Dockerfile) sets all of this up, on any host with Docker.

## Build and test

```bash
docker build -t manipulapy_ros:jazzy - < Dockerfile
docker run --rm -it -v "$PWD:/ws/src/manipulapy_ros:ro" -w /ws manipulapy_ros:jazzy bash

# inside the container
colcon build
source install/setup.bash
/opt/manipulapy_venv/bin/python -m colcon test   # the tests need ManipulaPy, so use the venv
colcon test-result --verbose
```

## Demo

```bash
ros2 launch manipulapy_bringup demo.launch.py              # add rviz:=false without a display
```

Drag the marker to set a goal (orange). ManipulaPy solves the IK for every step of the drag:

![RViz with the Panda's goal pose dragged away from its current pose](docs/images/rviz_goal.png)

**Plan** previews the motion, and **Plan & Execute** moves the simulated arm:

| Plan | Plan & Execute |
|---|---|
| ![Planned motion shown as a transparent arm](docs/images/rviz_plan.png) | ![The simulated arm at the goal pose](docs/images/rviz_executed.png) |

IK requests can time out for the first few seconds after launch, until MoveIt and the node
are connected.

RViz needs a display inside the container. On Windows with WSL, add these options to
`docker run`: `-e DISPLAY=:0 -v /mnt/wslg/.X11-unix:/tmp/.X11-unix`. Without Docker, create the environment with
`python3 -m venv --system-site-packages <dir>`, install ManipulaPy into it, and pass
`python:=<dir>/bin/python` to the launch file.

## Examples

[`example.py`](manipulapy_bringup/scripts/example.py) uses everything together from Python. It
reads the current pose, solves the IK for a small offset, checks manipulability and holding
torques, and lets MoveIt plan the motion. Start the demo, open a second terminal in the same
container (`docker exec -it <container> bash`, then `source install/setup.bash`), and run:

```bash
ros2 run manipulapy_bringup example.py --dz 0.1            # offset in m; only plans
ros2 run manipulapy_bringup example.py --dz 0.1 --execute  # plans again and moves the arm
```

**`--execute` moves whatever arm MoveIt is connected to.** In the demo that is always the
simulated one. Ctrl-C stops a running motion.

You can also call the services one by one. Solve IK for the Panda's `ready` pose:

```bash
ros2 service call /manipulapy_node/solve_ik manipulapy_msgs/srv/SolveIK "{
  target_pose: {header: {frame_id: panda_link0}, pose: {
    position: {x: 0.3070, y: 0.0, z: 0.5903},
    orientation: {x: 0.9240, y: -0.3825, z: 0.0, w: 0.0}}},
  joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7],
  seed: [0.1, -0.7, 0.1, -2.2, 0.1, 1.5, 0.7], timeout: 0.2}"
# solution: [-0.0243, -0.7852, 0.0157, -2.3559, 0.0111, 1.5708, 0.7718]
# manipulability: w=0.0802, sigma_min=0.2106, condition_number=9.40, near_singular=False
```

Forward kinematics, and the torques (Nm) that hold the arm still in that pose:

```bash
ros2 service call /manipulapy_node/compute_fk manipulapy_msgs/srv/ComputeFK "{
  joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7],
  positions: [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]}"

ros2 service call /manipulapy_node/compute_dynamics manipulapy_msgs/srv/ComputeDynamics "{
  joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7],
  q: [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
  dq: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], ddq: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
# tau: [0.0, -4.407, -0.644, 22.647, 0.634, 2.395, 0.0]
```

Watch how close the arm is to a singularity, live and for each IK solution:

```bash
ros2 topic echo /manipulapy_node/manipulability
ros2 topic echo /manipulapy_node/ik_manipulability
```

To use the solver in your own MoveIt configuration, copy
[`kinematics.yaml`](manipulapy_bringup/config/kinematics.yaml) and start `manipulapy_node`
with the same `robot_description` as MoveIt.

**Torques come from the inertias in MoveIt's Panda model**, which differ from Franka's
published values. Don't use them for torque control of a real arm.

## License

AGPL-3.0-or-later, the same as ManipulaPy. See [LICENSE](LICENSE).
