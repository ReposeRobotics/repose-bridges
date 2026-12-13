# Changelog

## Unreleased

- The robot-app README explains the CRA templates that `repose new` and
  `repose audit init` add, and `.gitignore` excludes generated audit output.

- robot-app `cargo run -- --viewer` works on macOS (the runner starts the
  sidecar under `mjpython`) and keeps the MuJoCo window open after the program
  finishes until Enter is pressed.

- The robot-app template defaults to the simulated SO-ARM100 (`so_arm`).
  Its `cargo run` now installs MuJoCo into `.venv` on first use, starts the
  sidecar, and stops it on exit through a Cargo runner (`sim/run.py`), so the
  first demo needs one terminal and no hardware.

- Update all bridge, example and robot-app template dependencies to Repose
  `9f5d383` so generated projects use the same robot contract as their bridge.

- Add a Copper-log-to-Rerun converter to the robot-app template:
  `cargo run --features rrd --bin to_rrd` turns `robot.copper` into
  `robot.rrd` (joint positions and velocities, the arm in 3D from the
  configured chain, tool path, session commands). Works for every template
  robot; the joint count comes from the graph's message types. Generated
  projects now set `default-run`, so plain `cargo run` still starts the robot
  program.

- Pin all Repose crates to commit `54e23b9` (was `e554cca`) in every bridge,
  example app and the robot-app template, so all template robots share one
  Repose revision. Projects that depend on these bridges must use the same
  Repose commit for compatible shared types.

- **Breaking:** The robot-app template runner is generic over the joint count:
  `runner::RobotProgram<N>`, `Step<N>` (joint targets are `[f64; N]`), and
  `program::steps::<N>()`. The igus ReBeL and UR5e profiles now write
  `type: "runner::RobotProgram<6>"`; their behavior is unchanged. Projects
  generated from earlier templates keep working as they are; when copying the
  new runner or `program.rs` into one, write `runner::RobotProgram<6>` in
  `copperconfig.ron` and make `steps()` generic (`[5.0; N]` instead of six
  literals). This lets profiles with other joint counts (for example a 5-DOF
  SO-101) reuse the same runner and program.

- Add an SO-ARM100 choice (`so_arm`) to the robot-app `cargo generate`
  template: a simulated 5-DOF arm driven by a bundled MuJoCo sidecar
  (`sim/sidecar.py`, `sim/so_arm100.urdf`) through `sim::SimRobot<5>`, which
  wraps `repose_mujoco_sim::CuMujocoSimBridge<5>` with the standard robot
  channels.
  Verified end to end in simulation only.

- Add `repose-panthera-ht` under `panthera/`: Copper bridge for the HighTorque
  Panthera HT over the open v6 comm-board serial protocol
  (`HighTorque-Robotics/hightorque_robot`), reimplemented in pure Rust.
  Default builds only receive (`joint_state`, `panthera_status`,
  `session_state`); the `control` feature adds the standard `session` and
  `joint_command` channels, sending position commands as MIT
  `pos_vel_tqe_kp_kd` frames. Includes a monitor and a move example and a
  crate README documenting the wire format. Not yet verified on hardware.

- **Breaking:** `TCPRelative` now executes a straight Cartesian TCP path instead
  of solving only the endpoint and interpolating joints. Add `TCPAbsolut` for
  absolute base-frame poses (metres, roll/pitch/yaw in degrees). Both use the
  merged Repose Cartesian planning task, check the full path during preflight,
  and reject failed or mismatched scene results before following. Optional
  runner `scene` and `exclusions` apply to joint and Cartesian planning.
  Pin all Repose crates to commit `e554cca` for compatible shared types.
  Verified with offline tests only; no new hardware motion was performed.


- **Breaking:** Rename robot-program steps: `Joints` → `JAbsolut`, `Offset` →
  `JRelative`, `Plan` → `JPlanned`, and `Tool` → `TCPRelative`. Update programs
  to the new variants; their units and motion behavior are unchanged.
  `TCPRelative` solves a relative tool target with endpoint IK and follows a
  joint-space trajectory; it does not promise a straight TCP path.


- Add `repose-abb` under `abb/`: ABB OmniCore bridge over Externally Guided
  Motion (EGM). Default builds only receive EGM feedback (joint state, motor,
  MCI and RAPID state); the `control` feature adds the standard session and
  `joint_command` channels, answering feedback with joint corrections inside
  an explicitly enabled session. Includes a bounded protobuf codec, monitor and
  move examples, and a sample RAPID module. Not yet verified on RobotStudio or
  hardware.

- Template: `cargo generate` now asks for the robot (`igus_rebel` or `ur5e`)
  and only that robot's address. The project depends only on that robot's
  bridge crate, and its profile becomes `copperconfig.ron` directly; `robot.ron`
  and the profile-selecting build script are gone. Switching robots now means
  generating a new project.

- Per-joint PID gains for streamed velocity commands on `repose-igus-cri` and
  `repose-ur`: `joint_gains` in RON takes six `{kp, ki, kd, integral_limit}`
  entries (shared `repose-joint-pid` crate). **Breaking:** replaces the scalar
  `position_gain`; the default (`kp: 2.0`, no I/D) behaves as before. I/D
  terms are not yet verified on hardware. The template's robot profiles list
  `joint_gains` with the defaults, ready to tune.

- Template: select igus ReBeL or UR5e/URSim in `robot.ron`, then `cargo run`
  the same program with the Repose v0.7.1 planner API. The build selects the
  matching bridge/model RON profile. Include separate address prompts and
  relative moves in the default program for either robot.

- Template: use `repose::planners` (`CuPlannerChoice` / `CuAnyPlanner`) from
  Repose v0.7.1 instead of the template's own `planner.rs`, and pin all Repose
  dependencies (template, `repose-igus-cri`, `rebel_app`) to the `v0.7.1` tag.
  The `planner` key in copperconfig.ron is unchanged.
- Add `repose-ur` under `universal_robots/`: RTDE v2 joint feedback for URSim
  and Universal Robots, plus opt-in controller-planned URScript `movej`
  commands. Includes bounded worker transport, stale feedback and command
  gates, monitor/move examples, and a pinned URSim Docker Compose setup.
  Verified RTDE feedback and ±0.05 rad wrist moves on URSim 5.25.1 (UR5e).
  Add the standard Repose session channels and streamed velocity control with
  position feedback, command expiry, and a resident robot-side RTDE watchdog.
  `ur-app` uses the exact same Step API, runner and planners as the igus template;
  only robot configuration and program targets differ. Physical hardware remains
  unverified.

- Add streaming velocity control: `joint_command` in `velocity` mode streams
  CRI jog every 50 ms (feed-forward plus position feedback, speed cap, limit
  lookahead, 100 ms command timeout). Jog units measured on hardware: percent
  of 60 °/s, linear, on all axes. The heartbeat now runs at 50 ms, as in the
  vendor driver. Adds a `jog` example and a `cargo jog` alias.

- Add point-to-point motion: Tx `joint_command` (`CuJointCommandPayload<6>`,
  position mode) sends controller-planned `Move Joint`, behind a third opt-in
  `allow_motion`. The bridge applies local gates (in control, motion allowed,
  joint limits, `max_step`), keeps one move in flight, treats a repeated
  target as a no-op, and reports reached/rejected/aborted on the vendor Rx
  `cri_motion` channel. Adds a `move` example; first motion verified on
  hardware (A6 ±5° at 5 %).

- **Breaking:** the bridge implements the vendor-neutral Repose robot contract
  (`repose-robot-interface`). `joint_state` now carries
  `repose_kinematics::CuJointStatePayload<6>` (was `CuRebelState`), with
  `CuRobotStatus` derived from CRI error codes and KINSTATE. The `status` and
  `health` channels merge into the vendor `cri_status` channel (`CuCriStatus`,
  was `CuRebelStatus` + `CuCriHealth`). The session channels are now Tx
  `session` (`CuSessionCommand`) and Rx `session_state` (`CuSessionState`).
- Add opt-in session control (`control` feature plus `allow_control`):
  acquire/release control (`SetActive`), clear faults, enable/disable drives,
  with one command in flight, local refusal while passive, sequence-matched
  CMDACK/CMDERROR, and disable + release on stop. Verified on RobotControl
  V980-14. No motion commands. Adds a `session` example.
- Split the crate into `params`, `protocol`, `mapping`, `transport` and
  `bridge` modules.
- CRI client counter now runs 1–9999 as in the vendor driver (was 0–9999).

- Add `rebel-app`, a minimal Copper program driving the ReBeL through the
  bridge, and `cargo move` / `cargo session` aliases.
- Remove the FK verification and comparison examples (`verify_ros_fk`,
  `compare_kinematics`, `forward_kinematics`, `monitor`, ROS capture script).

- Add the independent manufacturer-organized Repose Bridges workspace.
- Add a receive-only igus ReBeL CRI Copper bridge, measured six-axis joint
  positions, mandatory zero-jog heartbeat, and bounded TCP worker.
