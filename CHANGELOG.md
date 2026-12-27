# Changelog

All four packages share one version number.

## 0.1.0 (unreleased)

First release, for ROS 2 Jazzy and the Franka Panda. Tested with ManipulaPy 1.5.1 on
simulated hardware only.

### Added

- `manipulapy_node`: inverse and forward kinematics, inverse dynamics and manipulability
  as ROS services and topics.
- MoveIt 2 kinematics plugin that uses the node as IK solver and checks every solution
  against MoveIt's own model.
- Demo launch file on simulated hardware, and `example.py`, which moves the hand by an offset.
- Dockerfile with ROS 2 Jazzy, MoveIt 2 and ManipulaPy.

### Known limits

- Only the Panda arm is supported and tested. Nothing has been tested on a real robot.
- Torques use the inertias in MoveIt's Panda model, not Franka's. Don't use them for torque
  control.
- `manipulapy_node` handles one request at a time and is not restarted if it stops.
- MoveIt plans the motions. A planning action based on ManipulaPy is not included.
