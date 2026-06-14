# manipulapy_ros

ROS2 (Humble) integration for [ManipulaPy](https://github.com/aboelnasr1997/ManipulaPy) —
a MoveIt2-style wrapper exposing ManipulaPy's kinematics, dynamics, and
singularity/manipulability analysis as reusable ROS2 components, with ManipulaPy
slotting in as MoveIt2's IK/kinematics provider.

> **Status:** scaffolding. Design in [`docs/design.md`](docs/design.md). Package
> internals (kinematics plugin body, message schemas, node logic) are stubs pending
> the design freeze and the Python↔C++ boundary spike.

## Packages

| Package | Purpose |
|---|---|
| `manipulapy_msgs` | Service/message/action contract (`SolveIK`, `ComputeDynamics`, `Manipulability`, `PlanTrajectory`) |
| `manipulapy_kinematics_plugin` | MoveIt `kinematics::KinematicsBase` plugin (C++) — boundary mechanism set by the spike |
| `manipulapy_ros` | rclpy nodes wrapping ManipulaPy (IK, FK, dynamics, manipulability) — all library math lives here |
| `manipulapy_moveit_config` | SRDF, `kinematics.yaml`, controllers, `ros2_control` for the Franka Panda |
| `manipulapy_bringup` | Launch files, RViz, demo |

## Requirements

- ROS2 **Humble** + MoveIt2 (Humble) + `ros2_control`
- Python dep: stable **`ManipulaPy>=1.3.2`** (public API only)

## Build

```bash
# clone into a colcon workspace src/
colcon build
source install/setup.bash
```
