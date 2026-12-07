# Changelog

All notable changes to lerobot-abb. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project uses
[semantic versioning](https://semver.org/). Before 1.0, a minor version (0.x) may
change settings or behaviour.

## [Unreleased]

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

[Unreleased]: https://github.com/albsve2/lerobot-abb/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/albsve2/lerobot-abb/releases/tag/v0.1.0
