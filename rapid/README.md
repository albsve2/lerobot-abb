# RAPID

`LeRobotEGM.mod` is the RAPID module that runs on the controller. Load it into `T_ROB1`
as a module (not as a program). Its `main` never moves the robot: it starts an EGM joint
session, waits for the PC, and starts a new session whenever the old one stops. Run
`go_hem` on purpose to drive to its home pose.

The module needs a UDP device named `LeRobotPC` (type UDPUC) that points at the PC, port
6510, and uses the `default` External Motion Interface Data. The full controller setup
is in the main [README](../README.md#controller-setup).

`tZimmer` is the tool data for the Zimmer MATCH gripper used during development. Its
mass and TCP are estimates: replace them with your own tool, measured, and run
LoadIdentify with the tool mounted.
