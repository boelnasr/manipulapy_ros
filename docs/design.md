# manipulapy_ros — Design Spec (WIP)

> Status: **approved 2026-12-22** — Sections 1–5. Revised 2026-12-27: the
> trajectory action moved out of the first release and still needs its own spec.
> Separate repository from `ManipulaPy`. Depends on a stable published `ManipulaPy>=1.5.0`.

## Purpose

A full **MoveIt2-style ROS2 integration** for ManipulaPy: expose the library's
kinematics, dynamics, singularity/manipulability, and trajectory planning as
reusable ROS2 components, with ManipulaPy slotting in as MoveIt2's
IK/kinematics provider. In the first release MoveIt plans the motions; a
trajectory-planning action and hardware execution are later, separate milestones.

## Why a separate repo (decoupled from ManipulaPy v1.4)

The wrapper consumes ManipulaPy's **public API**, not its internals. ManipulaPy's
v1.4 backend refactor (NumPy/CuPy/PyTorch/JAX dispatch) is an *internal* change —
`forward_kinematics()`, `jacobian()`, the IK solvers, and `ManipulatorDynamics`
keep their signatures. So:

- The wrapper pins a **stable** `ManipulaPy>=1.5.0` and builds against the frozen
  public surface. The colcon build stays green regardless of backend churn.
- Coupling them in one release would mean every backend edit risks breaking the
  ROS build — constant re-checking, slower test/release loops. Decoupling removes
  that fear: independent specs, independent release cadence, neither blocks the other.

## Locked decisions (from brainstorming)

| Decision | Choice |
|---|---|
| v1.4 headline (ManipulaPy, separate track) | Unified backend system |
| Backend scope | All four: NumPy + CuPy + PyTorch + JAX (phased internally) |
| Torch/JAX contract | Portability **+ tested gradients** (differentiable FK/dynamics) |
| ROS wrapper role | Full MoveIt2-style integration |
| Python↔C++ boundary | **ROS service**, one node and one thin plugin (decided 2026-12-22; replaces "decide after a spike") |
| Repo strategy | **Separate repo** for the wrapper |
| Target distro | **Jazzy** only (decided 2026-12-22; replaces Humble) |
| Spec-first | The wrapper (this doc) |
| First usable ROS release | Panda IK plugin, IK/FK, dynamics and manipulability (revised 2026-12-27); trajectory-planning action and hardware execution later |
| Trajectory action ownership | ManipulaPy performs both path search and timing; MoveIt validates candidate states and the returned trajectory, but does not plan the path |

## Target platform

- ROS2 **Jazzy** (Ubuntu 24.04) + MoveIt2 (Jazzy) + `ros2_control`.
- Primary robot **Franka Panda** (shared URDF/meshes with ManipulaPy notebooks/Examples).
- Runtime dep: stable **`ManipulaPy>=1.5.0`** (public API only). It needs Python >=3.11
  (Jazzy ships 3.12) and `numpy>=2.0`, which is newer than Jazzy's apt NumPy 1.26.

## Section 1 — Package topology (APPROVED, revised 2026-12-22)

| Package | Lang | Purpose |
|---|---|---|
| `manipulapy_msgs` | msg/srv | The typed contract |
| `manipulapy_ros` | Python (rclpy) | One node, `manipulapy_node`. All library math lives here |
| `manipulapy_kinematics_plugin` | C++ | Thin MoveIt `kinematics::KinematicsBase` plugin that calls the node |
| `manipulapy_bringup` | launch/config | Demo launch file and `kinematics.yaml` |

`manipulapy_moveit_config` was dropped: the SRDF, controllers, limits and RViz config
come from the stock `moveit_resources_panda_moveit_config`.

Architectural principle: **all ManipulaPy math lives in the Python node.** The C++
plugin only satisfies MoveIt's contract, forwards requests, and checks answers with
MoveIt's own `RobotState`.

## Section 2 — Kinematics plugin and boundary (APPROVED)

The plugin calls the node's `SolveIK` service. A separate process keeps ManipulaPy's
NumPy 2 and any Python crash out of `move_group`. Waits are bounded, and each solution
is checked against MoveIt's FK and joint bounds. Embedding Python was rejected because
the node is needed anyway; revisit it only if the near-seed p95 exceeds 30 ms.

## Section 3 — Node, services and topics (APPROVED)

- Services: `SolveIK`, `ComputeFK`, `ComputeDynamics` (inverse dynamics).
- Topics: `~/manipulability` for the live arm state, `~/ik_manipulability` per IK solve.
- One robot model: the node loads the same `robot_description` as MoveIt.

`PlanTrajectory.action` was a stub and is not part of 0.1.0. When it is designed, it must
use ManipulaPy for both path search and timing, return a plan only, and use MoveIt's
planning scene for validation. ManipulaPy 1.5.1 has a public planner for this
(`ManipulaPy.motion_planner.plan_motion`), so only the spec is missing.

## Section 4 — Bringup (APPROVED)

One demo launch file with mock hardware hard-coded. The node runs in a venv because
Jazzy's apt NumPy (1.26) is older than ManipulaPy needs. One `Dockerfile` serves
development and CI.

## Section 5 — Testing and CI (APPROVED)

pytest for the model and node, gtest for the plugin against a fake service, and a
headless MoveIt planning test. FK and torques are checked against stored reference
values. CI runs all of these in the container; dragging the RViz marker is checked by hand.
