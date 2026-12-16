# Changelog

All notable changes to lerobot-abb. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project uses
[semantic versioning](https://semver.org/). Before 1.0, a minor version (0.x) may
change settings or behaviour.

## [Unreleased]

### Added

- `gofa_vr` teleoperator (preview): a Meta Quest's right controller steers the tool,
  in position and rotation, while the grip is held. WebXR in the Quest browser through
  the `teleop` package, so nothing is installed on the headset. Speed and rotation
  limits, hold on lost messages and tracking jumps, trigger for the gripper, A for home.
  Install with `pip install "lerobot-robot-abb[vr]"`.
- `examples/teleop_vr.py`, with `--no-robot` to try the headset without a controller.
- `gofa_vr.get_teleop_events()`: the grip is an intervention and B a successful end of
  the episode, the events LeRobot's human-in-the-loop training (HIL-SERL) reads.
- `python -m lerobot_robot_abb.urdf`: a URDF of GoFa 12 made from the same chain as our
  kinematics, checked against it and against LeRobot's placo-based kinematics.
- `EgmClient.measured_force` and `utilization_rate`, when the controller sends them,
  also shown by `examples/egm_status.py`. To find out what a GoFa reports before using
  them as observations.
- `--wrist SERIAL` in the teleop examples for a second RealSense on the flange.
- `examples/eval_trials.py` and `lerobot_robot_abb.trials`: record policy trials per
  marked position and print a comparison table.
- Residual RL for stacking (preview, not run on the robot yet):
  `lerobot_robot_abb.stacking` (when an attempt succeeds, and its reward),
  `lerobot_robot_abb.residual` (tool shifts on top of an imitation policy's actions,
  and a small SAC learner) and `lerobot_robot_abb.stacking_env` (one attempt, step by
  step, with VR takeovers recorded as corrections).
- `gofa_vr`: the right thumbstick moves the tool forward, back and sideways as the
  operator faces the table, and B and A held move it up and down (`jog_speed_mm_s`):
  all linear motion on the right hand. A click on the right stick steps the scale 1,
  0.5, 0.25. Home moves to a click on the left stick, and the success event (was B)
  to the left grip.
- `gofa_vr`: X on the left controller switches between linear and joint mode; in
  joint mode Y picks the joint and the left thumbstick turns it (`joint_speed_deg_s`).
  A status panel above the left controller shows the mode, motion, gripper and why
  the robot holds, served by the PC at `/status`. The left trigger opens and closes a
  help page there with every control.
- `gofa_vr`: the left thumbstick turns the gripper about its own axis (joint 6), also
  with `follow_rotation` off (`stick_turn_deg_s`, `--turn-speed`). The right thumbstick's
  scale now works on a Quest, whose stick is on axes 2 and 3.
- `gofa_vr`: hold the trigger to move and press the grip to open or close the gripper
  (`move_button`, `--move-button grip` for the old way). The headset page finds the
  controllers on every frame, so it no longer falls back to the headset's pose and an
  on-screen button when the controllers were on before START. The teleop package's log
  lines print once.
- `lerobot_robot_abb.tower` and `examples/tower_height.py`: measure the height of a
  tower of blocks with a RealSense depth camera, from above or from the side, after
  fitting the table plane once on the empty table. The success check and reward for
  stacking.
- `examples/rollout_latency.py` and `lerobot_robot_abb.latency`: runs `lerobot-rollout`
  and measures how old the camera frame is when each action is sent, with both
  `--inference.type=rtc` and `sync`.
- `observation_delay_ms` setting: hands the policy older observations, to measure what
  latency costs. `GoFa.frame_time` gives the time of the oldest camera frame.
- README: two-camera recording, the URDF, and SmolVLA on a physical robot (power mode,
  RTC settings).

### Changed

- The Cartesian step (inverse kinematics and the checks for reach, singularities,
  joint limits and the workspace box) moved to `lerobot_robot_abb.cartesian`, shared by
  both teleoperators. The keyboard teleoperator behaves as before.

### Fixed

- `connect()` starts the cameras before EGM. A RealSense start can stall Python for
  over a second, and the controller then ended the fresh EGM session (CommTimeout 1 s),
  which needed a RAPID restart. Cameras are released again if EGM does not start.

## [0.1.1] - 2026-12-11

First version on PyPI. An ACT policy trained on 30 episodes picks a cube and drops it
in a box on a physical GoFa 12.

### Added

- `start_deg` on the robot: `connect()` opens the gripper and drives to this joint pose
  before recording or a policy starts, so every run begins from the same place.
  `GoFa.move_to()` does the drive (all joints arrive together, safety layers apply).
- `view_yaw_deg` on the keyboard teleoperator: turns W/S and A/D about z so the keys
  follow how the operator sees the table.
- `home_on_start` on the keyboard teleoperator: drive home as if H was pressed.
- `examples/camera_view.py`: live RealSense view in Rerun for aiming a camera, with a
  grid in thirds; saves the last frame on exit.
- Teleop example: `--zimmer` preset for the Zimmer MATCH gripper, `--gripper-open`,
  `--gripper-init`, `--view-yaw`, and the tool position first in the status line.

## [0.1.0] - 2026-12-07

First release. Tested against a virtual GoFa 12 in RobotStudio (RobotWare 7.18) and a
physical GoFa 12 on OmniCore.

### Robot (`gofa`)

- LeRobot robot plugin for ABB GoFa 12 over Externally Guided Motion (EGM, joint mode,
  250 Hz) and Robot Web Services 2.0.
- EGM client in its own thread with a watchdog that holds the robot when targets stop.
- Safety layers in `send_action`: non-finite values hold the robot, joint limits read
  from the controller with a margin, a maximum step per joint, an acceleration limit,
  and an optional workspace box for the tool point.
- Self-healing: restarts the RAPID program over RWS when EGM stops, at most
  `max_recoveries` times, and never switches the motors on during a run.
- Optional Motors On at connect (`motors_on=true`), only from Motors Off.
- Gripper over controller I/O signals: open and close outputs, closed feedback from one
  or several inputs (`'!name'` for an inverted input), and outputs set at connect, for
  example Zimmer MATCH with motor on and a workpiece recipe.
- I/O signals on a device are found by their bare name.
- Short RWS drops do not stop a recording: a failed gripper write is retried every
  second, missing gripper feedback reuses the last value for up to 10 s, and signal
  requests give up after 1 s instead of 5 s.
- Forward and inverse kinematics for GoFa 12, checked against the controller.

### Teleoperator (`gofa_keyboard`)

- Keyboard teleoperation in Cartesian mode (straight-line tool motion, orientation kept)
  and joint mode, Shift for slow motion, H to drive home, Space for the gripper.
- Refuses steps out of reach, past a joint limit, near a singularity or out of the
  workspace box.

### Camera (`screen`)

- Screen camera for recording against RobotStudio, with a tool to pick the region.

### Tools

- `examples/`: RWS and EGM diagnostics, jitter measurement, joint wiggle test,
  kinematics check, keyboard teleoperation with live status, go home, episode overview,
  dataset statistics floor, policy timing.
- RAPID module `rapid/LeRobotEGM.mod`.

[Unreleased]: https://github.com/albsve2/lerobot-abb/compare/v0.1.1...HEAD
[0.1.1]: https://github.com/albsve2/lerobot-abb/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/albsve2/lerobot-abb/releases/tag/v0.1.0
