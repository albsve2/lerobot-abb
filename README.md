# lerobot-abb

![LeRobot for ABB GoFa](docs/media/banner.png)

[![Tests](https://github.com/albsve2/lerobot-abb/actions/workflows/tests.yml/badge.svg)](https://github.com/albsve2/lerobot-abb/actions/workflows/tests.yml)
[![PyPI](https://img.shields.io/pypi/v/lerobot-robot-abb.svg)](https://pypi.org/project/lerobot-robot-abb/)
![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)
![Python](https://img.shields.io/badge/Python-3.12%2B-blue.svg)
![LeRobot](https://img.shields.io/badge/LeRobot-0.7-yellow.svg)

**lerobot-abb** makes ABB collaborative robots first-class robots in
[Hugging Face LeRobot](https://github.com/huggingface/lerobot). Record datasets, train
policies such as ACT, and run them on the robot with LeRobot's own tools
(`lerobot-record`, `lerobot-train`, `lerobot-rollout`), without ROS.

It talks to the controller over **Externally Guided Motion (EGM)** at 250 Hz for motion,
and over **Robot Web Services (RWS)** for everything else: restarting RAPID, reading
joint limits and switching I/O signals such as a gripper. First target: **GoFa
(CRB 15000) on OmniCore**.

<p align="center">
  <img src="docs/media/gofa_act_pick.gif" width="480"
       alt="GoFa 12 picks up a green cube and drops it in a box, driven by an ACT policy">
  <br>
  <em>A physical GoFa 12 running an ACT policy trained on 30 teleoperated episodes, with one
  fixed RealSense camera. Shown at 2x speed.</em>
</p>

```bash
lerobot-record \
  --robot.type=gofa --robot.rws_url=https://192.168.125.1 \
  --robot.cameras="{ front: {type: intelrealsense, serial_number_or_name: '...', width: 640, height: 480, fps: 30} }" \
  --teleop.type=gofa_keyboard --teleop.rws_url=https://192.168.125.1 \
  --dataset.repo_id=you/gofa_task --dataset.single_task="Pick the cube" \
  --dataset.num_episodes=50
```

> **Status: early (0.1).** Teleoperation, recording, training and policy rollout work end
> to end on a physical GoFa 12 (OmniCore, RobotWare 7.18) and on a virtual one in
> RobotStudio. An ACT policy trained on 30 episodes with one fixed camera picks up a cube
> and drops it in a box; grasps are not yet reliable, which a wrist camera should
> improve. Settings may still change before 1.0.

## Contents

- [Safety](#safety)
- [How it works](#how-it-works)
- [Features](#features)
- [Requirements](#requirements)
- [Installation](#installation)
- [Controller setup](#controller-setup)
- [Quick start](#quick-start)
- [Record a dataset](#record-a-dataset)
- [Train a policy](#train-a-policy)
- [Run a policy](#run-a-policy)
- [URDF](#urdf)
- [Simulation with RobotStudio](#simulation-with-robotstudio)
- [Configuration](#configuration)
- [Development](#development)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)
- [Citation](#citation)
- [Acknowledgements](#acknowledgements)

## Safety

This package lets a neural network move an industrial robot. Read this first.

- **Try everything in RobotStudio first**, then on the real robot at low speed, in a
  cleared cell, with someone holding the emergency stop.
- The package limits every action: targets are kept inside the controller's joint
  limits with a margin, each joint may move at most `max_joint_step_deg` (2°) per
  action, speed changes gradually (`max_joint_accel_deg_s2`), non-finite values hold
  the joint, and the robot holds still if Python stops sending (`watchdog_timeout_s`,
  0.2 s). The RAPID module adds `\MaxSpeedDeviation`. **These limits do not replace a
  risk assessment.** GoFa's collaborative safety functions and your cell's safety system
  remain the real protection.
- No automatic action moves the robot: connecting, restarting RAPID or reconnecting
  leaves it where it stands, and the gripper keeps its state.
- Measure your tool and run ABB's `LoadIdentify` before running on hardware. Wrong load
  data weakens GoFa's collision detection.

The software is provided "as is", without warranty of any kind (see [LICENSE](LICENSE)).
You are responsible for the safe operation of your robot.

## How it works

LeRobot only sees dictionaries of numbers and images. This package translates them to
and from the controller.

```
 LeRobot (record / train / rollout)
        │  {"j1.pos": 12.3, ..., "gripper.pos": 1.0, "front": image}
        ▼
 GoFa robot class ──── safety layer: joint limits, max step, stale-feedback check
        │
        ├── EgmClient thread ◄──── UDP, 250 Hz ────► RAPID: EGMRunJoint (LeRobotEGM.mod)
        │      answers every packet with the latest safe target, holds if none
        │
        └── RWS client ◄──────── HTTPS ───────────► controller web services
               restart RAPID, read joint limits, read/write I/O signals
```

The EGM thread is independent of LeRobot's 30 Hz loop, so a slow policy step can never
starve the controller. If EGM stops anyway, at connect or during a run, the robot class
restarts the RAPID program through RWS and continues from where the robot stands. Motors
are never switched on during a run: if they went off, a person should look first.

## Features

- Joint position control over EGM at 250 Hz, with a watchdog
- Safety layer: joint limits read from the controller, per-action step limit
- Self-healing: restarts a stopped EGM session via RWS, at connect and during a run,
  while the robot holds still
- Binary gripper on controller I/O (for example Zimmer via an IO-Link to digital I/O
  module), `gripper.pos` in actions and observations
- Keyboard teleoperator (`gofa_keyboard`): Cartesian jogging (straight-line tool motion,
  inverse kinematics for GoFa 12) or joint by joint, with a home key for resets
- Screen camera (`screen`) that records part of the screen, for training against
  RobotStudio before you have robot time
- Works with any LeRobot camera (RealSense, OpenCV, ...) and policy (ACT, diffusion, ...)
- Discovered by LeRobot automatically: no changes to LeRobot itself

## Requirements

| | |
| --- | --- |
| Robot | ABB GoFa CRB 15000 (tested: GoFa 12) |
| Controller | OmniCore, RobotWare 7 (tested: 7.18) |
| Controller options | **3124-1 Externally Guided Motion**. RWS is included in RobotWare 7 |
| PC | Windows or Linux, wired Ethernet to the controller (or RobotStudio on the same PC) |
| Python | 3.12 or newer (LeRobot 0.7 requires it) |
| LeRobot | 0.7 or newer |
| Training | An NVIDIA GPU is strongly recommended |

## Installation

From PyPI:

```bash
pip install lerobot-robot-abb                     # add [realsense,viz,sim] as needed
```

The controller also needs the RAPID module
[`rapid/LeRobotEGM.mod`](rapid/LeRobotEGM.mod) from this repository, see
[Controller setup](#controller-setup).

From source, for development:

```bash
git clone https://github.com/albsve2/lerobot-abb.git
cd lerobot-abb
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -e ".[dev]"
```

Generate the Python code for ABB's EGM protocol (needed once in a source checkout, and
after updating `egm.proto`; the PyPI package already contains it):

```bash
python -m grpc_tools.protoc -I src/lerobot_robot_abb/egm \
  --python_out=src/lerobot_robot_abb/egm src/lerobot_robot_abb/egm/egm.proto
```

Optional extras:

| Extra | Installs | For |
| --- | --- | --- |
| `realsense` | `lerobot[intelrealsense]` | Intel RealSense cameras |
| `viz` | `lerobot[viz]` | Live view in Rerun (`--display_data=true`) |
| `sim` | `mss` | Screen camera for RobotStudio |
| `dev` | pytest, ruff, grpcio-tools | Tests and the protocol build above |

```bash
pip install -e ".[dev,realsense,viz,sim]"
pip install "lerobot[training]"     # for lerobot-train
```

**GPU for training.** On Windows, pip installs a CPU-only PyTorch by default. Install a
CUDA build that matches your GPU and LeRobot's limits, for example:

```bash
pip install --force-reinstall --no-deps torch==2.14.1 torchvision==0.29.1 \
  --index-url https://download.pytorch.org/whl/cu130
python -c "import torch; print(torch.__version__, torch.cuda.is_available())"
```

RTX 50-series GPUs need CUDA 12.8 or newer, and CUDA 13 needs NVIDIA driver 580 or newer.

## Controller setup

Done once per controller, in RobotStudio (with write access) or on the FlexPendant.

1. **Check the EGM option.** *Controller → Properties → Installed options* should list
   *3124-1 Externally Guided Motion*. A virtual controller needs it too: add it with
   *Modify Installation*.
2. **Add a UDP device for the PC.** *Configuration → Communication → UDP Unicast
   Device → New*:

   | Field | Value |
   | --- | --- |
   | Name | `LeRobotPC` |
   | Remote Address | the PC's IP (virtual controller: `127.0.0.1`) |
   | Remote Port Number | `6510` |

   Restart the controller. A "Reset System" restores the old configuration, so save
   the Communication parameters (*Save Parameters*) and keep the file.
3. **Load the RAPID module.** Load [`rapid/LeRobotEGM.mod`](rapid/LeRobotEGM.mod) into
   `T_ROB1` with *Load Module* (not *Load Program*). It uses the `default` External
   Motion Interface Data that every controller has.
4. **Set the tool.** Edit `tZimmer` in the module (or replace it with your tool):
   TCP and load data must be right for collision detection.
5. **Set the program pointer to main** and start RAPID. The robot does not move: `main`
   only waits for the PC. `go_hem` (home) runs only when you call it explicitly.
6. **RWS user.** The default is user `Default User` with password `robotics`. If your
   controller uses another account, pass `--robot.rws_user` and `--robot.rws_password`.
7. **Firewall.** Allow incoming UDP on port 6510 on the PC.

**Gripper (optional).** Create the gripper's signals in *Configuration → I/O System →
Signal*, and set **Access Level to `All`** on the outputs, otherwise RWS may read but not
write them. To test without hardware, create virtual signals (no device) and a cross
connection from the output to the input:

```bash
python examples/rws_probe.py --signal doGripperClose --set 1 --also diGripperClosed
```

*Example: Zimmer MATCH gripper on a real GoFa.* Zimmer's FlexPendant app shows the
signal mapping under *view config*. On our controller the gripper only obeys Grip and
Release once the motor is on and a valid workpiece (recipe) is selected, here
workpiece 2, and only "is opened" changes between open and closed:

```bash
  --robot.gripper_close_signal=ZG_DO1 --robot.gripper_open_signal=ZG_DO0 \
  --robot.gripper_closed_signal="'!ZG_DI0'" \
  --robot.gripper_init_signals="ZG_DO3=1,ZG_DO5=0,ZG_DO6=1,ZG_DO7=0" \
  --teleop.gripper_signal=ZG_DO1
```

`!` means "closed when this input is 0". Keep the inner single quotes: LeRobot reads
values as YAML, where a bare `!` starts a tag. Signals on an I/O device are found by
their bare name.

## Quick start

With the controller running `LeRobotEGM.mod` (RobotStudio: `--rws https://127.0.0.1:80`):

```bash
# 1. Does EGM reach the PC? Prints motor state, EGM state and joint 6.
python examples/egm_status.py --seconds 10

# 2. Timing: packet interval and jitter.
python examples/measure_jitter.py --seconds 60

# 3. Small motion: joint 6 ±10° for 30 s.
python examples/wiggle_joint.py --joint 6 --amplitude 10 --seconds 30 --rws https://127.0.0.1:80

# 4. Drive the robot from the keyboard.
python examples/teleop_keyboard.py --rws https://127.0.0.1:80
```

Add `--gripper doGripperClose --gripper-feedback diGripperClosed` for a gripper,
`--realsense SERIAL` or `--screen LEFT,TOP,WIDTH,HEIGHT` for a camera, and `--display` for
a live view in Rerun.

Keyboard teleoperation (`gofa_keyboard`):

| Key | Action |
| --- | --- |
| `W` / `S` | tool forward / back along the base x axis (200 mm/s) |
| `A` / `D` | tool left / right along the base y axis |
| `↑` / `↓` | tool up / down; in joint mode, move the selected joint (15 °/s) |
| `1` to `6` | switch to joint mode and select a joint |
| `C` | back to Cartesian mode |
| `Shift` | slow (20 %) |
| `Space` | open / close the gripper (with `gripper_signal`) |
| `h` | drive all joints back home; any motion key cancels |

Cartesian mode keeps the tool's orientation and sends joint angles, computed with the
GoFa 12 kinematics in `lerobot_robot_abb.kinematics`, so datasets look the same in both
modes. A step that is out of reach, past a joint limit or too close to a singularity is
refused and the arm stays where it is. Check the kinematics against your controller once
with `python examples/check_kinematics.py`. Other GoFa sizes need their own geometry.

The layout avoids the keys `lerobot-record` listens to (`←`, `→`, `Esc`, `n`, `r`, `q`).
Keys are read globally, so do not type in other windows while recording.

VR teleoperation with a Meta Quest (`gofa_vr`), tested on a physical GoFa 12. Install
`pip install "lerobot-robot-abb[vr]"`, start
`python examples/teleop_vr.py --rws https://127.0.0.1:80`, then open
`https://<PC's IP>:4443` in the Quest browser and accept the certificate warning. The
page is served from the PC with WebXR (the [teleop](https://github.com/SpesRobotics/teleop)
package), so nothing is installed on the headset. The PC and the headset must reach each
other: the same network, and port 4443 open in the firewall. Campus networks often block
devices from reaching each other; a phone hotspot for both works. `--no-robot` runs
without a controller and only prints where the tool would go. Stand where you will work
and face the robot when you press START; `--view-yaw` turns the directions if forward
for you is not +x for the robot.

| Controller | Action |
| --- | --- |
| Right trigger (hold) | the tool follows the hand, position and rotation; release to stop, press again to carry on from where the hand is |
| Right thumbstick | move the tool forward / back and left / right as you face the table, up to `jog_speed_mm_s` |
| `B` / `A` (hold) | move the tool up / down |
| Right thumbstick click | scale 1, 0.5, 0.25 for hand and stick motion, for fine motion |
| Right grip (side button) | open / close the gripper (with `gripper_signal`) |
| Left thumbstick left / right | turn the gripper about its own axis (joint 6), up to `stick_turn_deg_s`; in joint mode, turn the chosen joint |
| `X` | switch between linear mode (the tool follows the hand) and joint mode |
| `Y` | joint mode: pick the next joint, j1 to j6 |
| Left thumbstick click | drive all joints back home; moving cancels |
| Left grip (side button) | episode succeeded: an event for LeRobot's human-in-the-loop training (HIL-SERL) |
| Left trigger | open / close a help page in the headset listing every control |

The tool never moves faster than `max_speed_mm_s` or turns faster than `max_rot_deg_s`.
It holds when messages stop for 0.2 s or tracking jumps, and then waits for the trigger
to be released and pressed again. `move_button: grip` (`--move-button grip`) swaps the
two buttons. The page on the headset is the teleop package's, adjusted so that it finds
the controllers even when they were on before START, instead of falling back to the
headset's own pose and an on-screen "Hold to Move" button. A panel above the left
controller shows the mode, whether the robot moves, the gripper and why it holds. Steps are checked like the keyboard's: reach, joint
limits, singularities and the workspace box.

## Record a dataset

```bash
lerobot-record \
  --robot.type=gofa --robot.rws_url=https://127.0.0.1:80 \
  --robot.gripper_close_signal=doGripperClose --robot.gripper_closed_signal=diGripperClosed \
  --robot.cameras="{ front: {type: intelrealsense, serial_number_or_name: '233622077350', width: 640, height: 480, fps: 30} }" \
  --teleop.type=gofa_keyboard --teleop.gripper_signal=doGripperClose \
  --dataset.repo_id=you/gofa_pick --dataset.single_task="Pick the cube" \
  --dataset.num_episodes=50 --dataset.episode_time_s=20 --dataset.reset_time_s=20 \
  --dataset.push_to_hub=false
```

With a second camera on the flange, add it next to the fixed one, for example
`wrist: {type: intelrealsense, serial_number_or_name: '263522072377', width: 640, height: 480, fps: 30}`.
A wrist camera needs a USB 3 cable (5 Gbps); a USB 2 cable makes the RealSense fail to
start. With the VR controller, use `--teleop.type=gofa_vr` and the same `tool_mm`,
workspace and gripper settings as the robot.

Leave out the gripper flags if you have no gripper. During the reset time, press `h` to
drive home, reset the scene and press `→` to start the next episode. LeRobot 0.7 adds a
timestamp to the dataset name, for example `gofa_pick_20261201_164051`; local datasets
are stored in `~/.cache/huggingface/lerobot/`.

Each frame stores `observation.state` and `action` as `[j1 … j6]` in degrees, plus
`gripper.pos` (0 open, 1 closed) when a gripper is configured, and one video per camera.

## Train a policy

Standard LeRobot training. ACT is a good first policy:

```bash
lerobot-train \
  --dataset.repo_id=you/gofa_pick_20261201_164051 \
  --policy.type=act --policy.device=cuda --policy.use_amp=true \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/act_gofa_pick --steps=30000 --batch_size=8
```

On an RTX 5080 Laptop GPU, ACT trains at about 15 steps/s with `use_amp`.
On Windows, turn on **Developer Mode** (*Settings → System → For developers*), otherwise
LeRobot cannot create the `last` checkpoint link and stops at the first save.

## Run a policy

```bash
lerobot-rollout --strategy.type=base \
  --policy.path=outputs/train/act_gofa_pick/checkpoints/030000/pretrained_model \
  --robot.type=gofa --robot.rws_url=https://127.0.0.1:80 \
  --robot.gripper_close_signal=doGripperClose --robot.gripper_closed_signal=diGripperClosed \
  --robot.cameras="{ front: {type: intelrealsense, serial_number_or_name: '233622077350', width: 640, height: 480, fps: 30} }" \
  --task="Pick the cube" --duration=30
```

The robot, cameras and gripper must be configured exactly as when the dataset was
recorded. All safety limits apply to policy actions too. `Ctrl+C` stops.

SmolVLA works the same way with `--policy.path` pointing at its checkpoint and
`--rename_map="{observation.images.front: observation.images.camera1}"` (add
`observation.images.wrist: observation.images.camera2` for a wrist camera). Lessons from
a physical GoFa:

- Run on mains power and in the laptop's performance mode: on battery a SmolVLA step took
  about 1 s instead of 0.25 s.
- With `--inference.type=rtc` (smooth motion, the next chunk is computed while the robot
  moves), also pass `--inference.max_observation_age_s=10` and
  `--inference.action_starvation_grace_s=5`: the first, cold inference takes several
  seconds, and the defaults end the run before it is warm. `--inference.type=sync` needs
  neither, but pauses at every new chunk.
- With few episodes, an earlier checkpoint can do better than the last one.

### Measuring a tower of blocks

`examples/tower_height.py` measures how high a tower of blocks stands, with a RealSense
depth camera looking from above or from the side. Calibrate once on the empty table,
then watch the tower:

```bash
python examples/tower_height.py snapshot <serial>          # image with a pixel grid
python examples/tower_height.py calibrate <serial> --table x,y,w,h
python examples/tower_height.py watch <serial> --tower x,y,w,h --block 30
```

`--table` is a region of the colour image with only table in it, and `--tower` a region
around where the tower stands. The same measurement, in `lerobot_robot_abb.tower`, is
meant as the success check and reward for learning to stack.

### Frame-to-action latency

A policy acts on a camera frame that is already old when its actions reach the robot,
and with chunks some actions are much older. Run the policy through
`examples/rollout_latency.py` with the same arguments as `lerobot-rollout` to measure it:

```bash
python examples/rollout_latency.py --strategy.type=base --policy.path=... --robot.type=gofa ... \
  --inference.type=rtc
```

Every 5 s it logs the median, p90 and max age from camera frame to sent action, and at
the end it writes every action's age to `outputs/latency/`. To see what latency costs,
add `--robot.observation_delay_ms=200`, which hands the policy observations 200 ms older
than they are, and compare success with `examples/eval_trials.py`.

## URDF

`python -m lerobot_robot_abb.urdf --tool 0,0,200 -o gofa12.urdf` writes a URDF of GoFa 12
made from the same chain as `lerobot_robot_abb.kinematics`, with joints `joint_1` to
`joint_6` and the frames `tool0` and `tcp`. Tools that need a URDF, such as LeRobot's
placo-based kinematics for HIL-SERL or MuJoCo, then describe the same robot; the tests
check both against our forward kinematics. It has no meshes.

## Simulation with RobotStudio

A virtual controller runs the same RobotWare as the real one, so everything above works
against RobotStudio with `rws_url=https://127.0.0.1:80` (RWS 2.0 answers HTTPS on port 80
there) and the UDP device pointing at `127.0.0.1`.

To train in simulation, use the **screen camera**: it records part of the screen, such
as RobotStudio's 3D view.

```bash
python -m lerobot_camera_screen.pick       # drag a box over the 3D view, prints the region
python examples/teleop_keyboard.py --screen 243,283,1185,889
```

```bash
--robot.cameras="{ front: {type: screen, region: [243, 283, 1185, 889], width: 640, height: 480, fps: 30} }"
```

Keep the 3D view fixed and uncovered while recording: other windows over the region are
recorded too. A policy trained on RobotStudio images will not work on a real camera; the
simulation is for testing the pipeline and the safety layer.

## Configuration

`--robot.type=gofa`

| Option | Default | Meaning |
| --- | --- | --- |
| `egm_port` | `6510` | UDP port the PC listens on |
| `rws_url` | `None` | e.g. `https://192.168.125.1`. Needed for restart, joint limits and gripper |
| `rws_user`, `rws_password` | `Default User`, `robotics` | RWS account |
| `max_joint_step_deg` | `2.0` | largest change per action and joint |
| `max_joint_accel_deg_s2` | `200` | speed changes gradually and joints brake before their goal; `0` turns it off |
| `joint_limits_deg` | `None` | `[(lo, hi), ...]` in degrees; read from the controller if `rws_url` is set |
| `joint_limit_margin_deg` | `2.0` | targets stay this far inside the limits |
| `workspace_min_mm`, `workspace_max_mm` | `None` | box for the tool point, base frame, mm `[x, y, z]`; steps that leave it are refused, steps back in always allowed |
| `tool_mm` | `[0, 0, 0]` | tool point for the workspace box, in tool0's frame, mm |
| `watchdog_timeout_s` | `0.2` | hold position if no new target arrives |
| `connect_timeout_s` | `30` | how long `connect()` waits for EGM |
| `restart_after_s` | `3.0` | EGM stuck this long: restart RAPID via RWS |
| `feedback_timeout_s` | `0.1` | older feedback is treated as lost |
| `max_recoveries` | `3` | if EGM stops during a run, restart RAPID and carry on, at most this often |
| `motors_on` | `false` | let `connect()` switch the motors on (never from a safety stop, never mid-run) |
| `start_deg` | `None` | joint pose to drive to at the end of `connect()`, gripper open, so recording and policies start from the same place |
| `start_speed_deg_s` | `20` | speed of the joint with the farthest to go on that drive |
| `log_targets` | `false` | log every action: what was asked for and what was sent |
| `gripper_close_signal` | `None` | output, 1 closes. `None`: no gripper |
| `gripper_open_signal` | `None` | output kept opposite to close, if wired |
| `gripper_closed_signal` | `None` | input, 1 when closed; `"a,b"` any of them, `'!a'` closed when 0; otherwise the command is reported |
| `gripper_init_signals` | `None` | outputs set once at connect, e.g. `ZG_DO3=1,ZG_DO6=1` |
| `cameras` | `{}` | any LeRobot cameras |
| `observation_delay_ms` | `0` | for experiments: hand the policy observations this much older than they are |

`--teleop.type=gofa_keyboard`

| Option | Default | Meaning |
| --- | --- | --- |
| `rws_url` | `https://127.0.0.1:80` | the teleoperator reads joints and limits over RWS |
| `mode` | `cartesian` | start mode: `cartesian` or `joint` |
| `linear_speed_mm_s` | `200` | tool speed while a key is held, Cartesian mode |
| `view_yaw_deg` | `0` | turns W/S and A/D about z to match the operator's view; `180` makes W `-x` and A `-y` |
| `tool_mm` | `[0, 0, 0]` | steered point in tool0's frame, mm; a 120 mm pointer is `[0, 0, 120]` |
| `workspace_min_mm`, `workspace_max_mm` | `None` | the robot's workspace box; set both to the same values so the target stops at the limit too |
| `speed_deg_s` | `15` | joint speed while a key is held |
| `slow_factor` | `0.2` | speed factor with Shift |
| `home_deg` | `None` | home pose for `h`; `None`: pose at start |
| `home_on_start` | `false` | drive to `home_deg` as soon as teleoperation starts (prefer the robot's `start_deg` under `lerobot-record`) |
| `home_speed_deg_s` | `30` | speed of the joint farthest from home |
| `gripper_signal` | `None` | gripper output, adds `gripper.pos` and the Space key |

`--teleop.type=gofa_vr`

| Option | Default | Meaning |
| --- | --- | --- |
| `rws_url` | `https://127.0.0.1:80` | the teleoperator reads joints and limits over RWS |
| `host`, `port` | `0.0.0.0`, `4443` | where the page for the headset is served |
| `view_yaw_deg` | `0` | turns the hand's directions about z; `180` makes forward `-x` |
| `follow_rotation` | `true` | follow the hand's rotation; `false` keeps the tool's orientation |
| `max_speed_mm_s` | `150` | highest tool speed |
| `max_rot_deg_s` | `45` | highest tool rotation speed |
| `stale_timeout_s` | `0.2` | older messages count as lost: hold until the move button is pressed again |
| `stick_turn_deg_s` | `45` | left thumbstick: highest turn of the gripper about its axis; `0` turns it off |
| `jog_speed_mm_s` | `80` | linear mode: highest tool speed with the thumbsticks |
| `joint_speed_deg_s` | `20` | joint mode: highest joint speed with the left thumbstick |
| `move_button` | `trigger` | button held to move, `trigger` or `grip`; the other one toggles the gripper |
| `jump_mm`, `jump_deg` | `50`, `35` | larger moves between two messages count as a tracking jump |
| `tool_mm` | `[0, 0, 0]` | steered point in tool0's frame, mm |
| `workspace_min_mm`, `workspace_max_mm` | `None` | the robot's workspace box |
| `home_deg` | `None` | home pose for `A`; `None`: pose at start |
| `home_speed_deg_s`, `home_on_start` | `30`, `false` | as for `gofa_keyboard` |
| `gripper_signal` | `None` | gripper output, adds `gripper.pos` and the gripper button |

Camera `type: screen`

| Option | Default | Meaning |
| --- | --- | --- |
| `region` | `None` | `[left, top, width, height]` in screen pixels; `None`: whole monitor |
| `monitor` | `1` | monitor number when `region` is `None` |
| `width`, `height`, `fps` | `640`, `480`, `30` | stored image size and rate |

## Development

```
src/lerobot_robot_abb/                 GoFa robot class, EGM client, RWS client, gripper
src/lerobot_teleoperator_gofa_keyboard/ keyboard teleoperator
src/lerobot_camera_screen/             screen camera and region picker
rapid/LeRobotEGM.mod                   RAPID module for the controller
examples/                              diagnostics and small demos
tests/                                 unit tests, no robot needed
```

```bash
ruff check .
pytest
```

The tests use a fake EGM controller over UDP and recorded RWS answers, so they run
anywhere. GitHub Actions runs them on Python 3.12 and 3.13 for every push.

Changes are listed in [CHANGELOG.md](CHANGELOG.md). How to tag a version and publish it
is in [docs/RELEASING.md](docs/RELEASING.md).

## Roadmap

- [x] Joint control over EGM, safety layer, self-healing via RWS
- [x] Keyboard teleoperation, recording and training with LeRobot
- [x] Policy rollout verified end to end (ACT reaches a cube in RobotStudio)
- [x] Gripper over controller I/O, RealSense and screen cameras
- [x] Cartesian teleoperation (move the tool, inverse kinematics), workspace box
- [x] Pick and place with an ACT policy on a physical GoFa
- [x] Release on PyPI
- [x] VR teleoperation with a Meta Quest, wrist camera
- [x] Measure a tower of blocks with a depth camera
- [ ] Stacking blocks with an imitation policy, then residual RL on the robot
- [ ] Autonomous reset, for practice without a person

## Contributing

Contributions are welcome. Please open an issue to discuss larger changes first. For
pull requests: keep `ruff check .` and `pytest` green, add a test for new behaviour, and
say which robot and RobotWare version you tested on. Reports from other ABB robots are
especially useful.

## License

Apache License 2.0, see [LICENSE](LICENSE) and [NOTICE](NOTICE).

`src/lerobot_robot_abb/egm/egm.proto` is ABB's EGM protocol definition, copied unchanged
from [abb_libegm](https://github.com/ros-industrial/abb_libegm) under the BSD 3-Clause
license, see [LICENSES/BSD-3-Clause-abb_libegm.txt](LICENSES/BSD-3-Clause-abb_libegm.txt).

## Citation

If you use lerobot-abb in research, please cite it, see [CITATION.cff](CITATION.cff):

```bibtex
@software{svensson_lerobot_abb,
  author = {Svensson, Albin},
  title  = {lerobot-abb: ABB robots in Hugging Face LeRobot},
  url    = {https://github.com/albsve2/lerobot-abb},
  year   = {2026}
}
```

## Acknowledgements

Developed at Uppsala University.
Built on [Hugging Face LeRobot](https://github.com/huggingface/lerobot) and ABB's EGM
protocol from [abb_libegm](https://github.com/ros-industrial/abb_libegm). The GoFa 12
geometry comes from ROS-Industrial's
[abb_crb15000_support](https://github.com/ros-industrial/abb/tree/noetic-devel/abb_crb15000_support).

ABB, GoFa, OmniCore, RobotWare and RobotStudio are trademarks of ABB. This project is not
affiliated with or endorsed by ABB or Hugging Face.
