# ManipulaPy ROS 2 integration: roadmap

Design: `docs/design.md`. Target: Jazzy, `ManipulaPy>=1.5.0`, Franka Panda.

## Done (2026-12-22)

- [x] Four packages: messages, one Python node, thin MoveIt plugin, bringup.
- [x] IK, FK, inverse dynamics and manipulability on the seven-joint arm model, checked
  against Pinocchio reference values.
- [x] MoveIt plans and executes on mock hardware with ManipulaPy as IK solver, including
  dragging the goal marker in RViz.
- [x] `example.py`: moves the hand by an offset, plans only unless told to execute.
- [x] `Dockerfile` and CI workflow (the workflow has not run on GitHub yet).

## Before the first release

- [ ] **Trajectory action.** Blocked on ManipulaPy: 1.5.0's `plan_trajectory()` interpolates
  and does not search. It needs a released public planner that accepts a joint-state
  validity check, proven by a test with a known obstacle and a required detour.
- [ ] Then write and approve a spec for `PlanTrajectory.action`. Fixed already: ManipulaPy
  does path search and timing, MoveIt only validates, the action returns a plan and never
  commands hardware. The spec must cover:
  - goal type, start state, cancellation, deadline and result codes;
  - validation of edges as well as waypoints, and of the final timed trajectory;
  - failing closed when the planning scene or validity service is missing or stale;
  - asynchronous validity calls that cannot deadlock the node;
  - positions, velocities and accelerations staying consistent after limit handling.
- [x] Add a `LICENSE` file (AGPL-3.0-or-later, same as ManipulaPy).
- [ ] First CI run on GitHub.

## Later

- [ ] Hardware execution, as its own design: controller ownership, monitoring, aborts and
  robot-specific safety limits.
- [ ] Jazzy is supported until May 2029; consider Lyrical, which already ships NumPy 2.
