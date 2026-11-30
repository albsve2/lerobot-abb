# lerobot-robot-abb

LeRobot plugin for ABB robots over Externally Guided Motion (EGM). First target: GoFa on OmniCore.

Status: early development, joint mode only.

## Requirements

- ABB GoFa (CRB 15000) on OmniCore with the EGM option
- A PC on the same network as the controller
- Python 3.10+

## Install

```bash
git clone https://github.com/<you>/lerobot-abb.git
cd lerobot-abb
pip install -e ".[dev]"
```

Build the Python code from `egm.proto` (ABB's EGM protocol, taken from
[abb_libegm](https://github.com/ros-industrial/abb_libegm), BSD 3-Clause):

```bash
python -m grpc_tools.protoc -I src/lerobot_robot_abb/egm \
  --python_out=src/lerobot_robot_abb/egm src/lerobot_robot_abb/egm/egm.proto
```

## Use

LeRobot finds the plugin automatically because the package name starts with `lerobot_robot_`:

```bash
lerobot-record --robot.type=gofa --robot.egm_port=6510 ...
```

## License

Apache 2.0
