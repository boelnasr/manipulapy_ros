# manipulapy_ros — Design Spec (WIP)

> Status: **in progress** — being filled section-by-section during brainstorming.
> Separate repository from `ManipulaPy`. Depends on a stable published `ManipulaPy>=1.3.2`.

## Purpose

A full **MoveIt2-style ROS2 integration** for ManipulaPy: expose the library's
kinematics, dynamics, singularity/manipulability, and (later) planning as reusable
ROS2 components, with ManipulaPy slotting in as MoveIt2's IK/kinematics provider.

## Why a separate repo (decoupled from ManipulaPy v1.4)

The wrapper consumes ManipulaPy's **public API**, not its internals. ManipulaPy's
v1.4 backend refactor (NumPy/CuPy/PyTorch/JAX dispatch) is an *internal* change —
`forward_kinematics()`, `jacobian()`, the IK solvers, and `ManipulatorDynamics`
keep their signatures. So:

- The wrapper pins a **stable** `ManipulaPy>=1.3.2` and builds against the frozen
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
| Python↔C++ boundary | **Decide after a spike** (prototype before committing) |
| Repo strategy | **Separate repo** for the wrapper |
| Spec-first | The wrapper (this doc) |

## Target platform

- ROS2 **Humble** + MoveIt2 (Humble) + `ros2_control`.
- Primary robot **Franka Panda** (shared URDF/meshes with ManipulaPy notebooks/Examples).
- Runtime dep: stable **`ManipulaPy>=1.3.2`** (public API only).

## Section 1 — Package topology (APPROVED)

Colcon metapackage, split so each package builds/tests independently and the C++
boundary risk is isolated to a single package:

| Package | Lang | Purpose |
|---|---|---|
| `manipulapy_msgs` | msg/srv/action | `SolveIK.srv`, `ComputeDynamics.srv`, `Manipulability.msg`, `PlanTrajectory.action` — the typed contract |
| `manipulapy_kinematics_plugin` | C++ | MoveIt `kinematics::KinematicsBase` plugin. The **only** package the spike touches — embedding vs service-shim decided here |
| `manipulapy_ros` | Python (rclpy) | Core nodes wrapping ManipulaPy: IK service, FK, dynamics service, singularity/manipulability monitor. All library math lives here |
| `manipulapy_moveit_config` | config | SRDF, `kinematics.yaml` (selects our plugin), `controllers.yaml`, `ros2_control` for Panda |
| `manipulapy_bringup` | launch/config | Launch files, RViz config, demo node |

Architectural principle: **all ManipulaPy math lives in the Python nodes.** The C++
plugin is as thin as possible — only enough to satisfy MoveIt's C++ contract and
forward to Python. The language boundary stays in one small, replaceable place.

## Section 2 — Kinematics plugin & the boundary spike (TBD)

## Section 3 — Node / service / action surface (TBD)

## Section 4 — MoveIt config, controllers, bringup (TBD)

## Section 5 — Testing & CI (TBD)
