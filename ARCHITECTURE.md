# Architecture and lab review

## What the lab work contributes

The controllers are mostly small Python classes derived from Webots `Robot`. Typical methods acquire devices by name, enable them at the basic timestep, read sensors, and issue direct motor commands. The team already uses short movement functions, range conversion, branch-based steering, and sensor printouts. Keep those conventions. The source review covered 21 Python files, the associated worlds and PROTOs, and the bundled C samples. The Python files all parsed. Runtime behavior has yet to be tested.

| Lab material | Transferable approach | Static findings to account for |
| --- | --- | --- |
| [First project](../first_project/controllers/my_controller_first_project/my_controller_first_project.py), [line lab](../line_follow/controllers/Line_follow_controller/Line_follow_controller.py), [square movement](../second./second/codes/square_movement.py), [temp.py](../temp.py) | Name the basic commands, measure travel from a known encoder reading, and test distance and rotation independently. `temp.py` demonstrates observing both encoders. | Some instance methods call a global `robot`. Differential-drive formulas and wheel dimensions are model-specific. `temp.py` can wait indefinitely on a stalled move. The square lab ignores the return value of its inner simulation step, and the [line world](../line_follow/worlds/Line_follow.wbt) lacks an explicit binding to its custom controller. |
| [PID lab](../PID/controllers/PID_controller/PID_controller.py), [second project](../seconde_project/controllers/my_controller_test/my_controller_test.py), [EpuckSim](../EpuckSim/controllers/EpuckController/EpuckController.py), [multi-sensor PID](../second./second/codes/PID/controllers/PID/PID.py), [wall following](../second./second/codes/wall_following.py) | Read a known surface or target, note the sensor scale, and verify steering direction at low speed. A per-step proportional or PID correction can build on this approach. | The first two linked controllers are byte-identical and currently call wall following. Several range converters extrapolate and can send speeds beyond intended bounds. The multi-sensor PID stores history globally. Reset history per robot and control mode if feedback control is needed. |
| [Track sensor check](../Webots_Line_Track_Project/controllers/sensor_check/sensor_check.py), [exam controller](../second./second/project/controllers/Eval_controller/Eval_controller.py), [exam reference](../Webots_Epuck_Exam_Kit/EpuckController_Exam_Reference_v2.py), [obstacle C sample](../Init/controllers/e-puck_avoid_obstacles/e-puck_avoid_obstacles.c) | Inventory the device names, let enabled sensors produce their first reading, and keep independent diagnostics. | The exam controller uses wheel and ground sensor attributes that its constructor never initializes. The source examples have different sensor scales and optional devices. Use the team’s own tests for readiness and calibration. |
| [Kuka_new.py](../PID_Kuka/controllers/Kuka_new/Kuka_new.py), [omni-wheel lab](../second./second/codes/omni_wheels/controllers/my_controller/my_controller.py), [local youBot model](../second./second/codes/omni_wheels/protos/Youbot.proto), [vendor C library](../second./second/codes/omni_wheels/libraries/youbot_control/src/arm.c) | Inspect wheel names and axes, and test arm joints and fingers separately from the base. Wheels need velocity commands and grasp poses need verified joint and finger positions. | In `Kuka_new.py`, `move_dst()` and `move_stearing()` pass two arguments to the four-argument `move_forward()`. `stop()` refers to undeclared two-wheel motors, and multiple methods refer to disabled sensors. The omni-wheel Python loop commands forward travel and contains no complete grasp sequence. Review the C sample and binary only as references to the vendor setup. |

The inspected project files contain no existing ROS package or Python ROS node and no controller that classifies the four project colors. The workspace includes both R2023b and R2025a world files. Pick one release for the new project and recheck model names, motor limits, and sensor names in that release.

## Select robots by role

| Candidate | Reason to evaluate | What must pass |
| --- | --- | --- |
| **KUKA youBot for either role** | Omnidirectional drive, five arm joints, a two-finger gripper, and a body slot for a camera. It builds on the team’s four-wheel experiments. | Verify wheel numbering and lateral/rotation signs. Check gripper actuation and position feedback, cube aperture and retention, floor pickup, the camera view, and both reaches at the platform. Determine whether Robot 2 can use one pose or needs to reposition on top. [R2025a model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/protos/Youbot.proto) |
| **TIAGo for either role** | The Webots model supplies an arm configuration with a gripper and a head camera. It gives the team a concrete alternative if youBot reach or sensing falls short. | Compare its footprint, visibility of floor tiles, floor pickup reach, handoff reach, and control effort under the same trial criteria. [R2025a model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/pal_robotics/tiago/protos/Tiago.proto) |
| **Stock e-puck for practice** | The team already understands its differential drive and the model includes a camera. | A relay role would require a new manipulation attachment and a new reach and retention trial. Use the familiar e-puck exercises to practice navigation and sensor checks while the team evaluates manipulators. [R2025a model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/gctronic/e-puck/protos/E-puck.proto) |

Compare candidates at the same pickup, docking, and handoff locations. Start with the youBot and use TIAGo as the fallback candidate. Prefer the same model twice if it passes both roles. Choose the pair and freeze the arena dimensions only after the reach, clearance, and grasp trials. Use the wider footprint as the planning basis for the platform minimum if the models differ, pending instructor confirmation.

## Components and responsibilities

| Component | Responsibilities | Information it exposes |
| --- | --- | --- |
| Robot device class | Acquire and check required devices, enable sensors, command the base and stop it, select arm positions, operate the gripper, and read wheel, joint, gripper, and camera feedback. Share the class between roles where the selected models allow it. | Named actions and observations such as reached dock, arm settled, gripper state, camera frame, and device fault |
| Color and task functions | Convert observations to one of the four colors or an unknown result. Pair the first four tile readings with the last four by index. Keep the ordered jobs with Robot 1. | The observed color and confidence decision, or an ordered list of cube and zone pairs |
| Robot 1 task controller | Keep the current state and job index, drive the pickup and delivery sequence, and enforce the loaded-crossing rule. | Current phase and evidence of pickup, custody, docking, and placement |
| Robot 2 task controller | Manage the near-side acquisition, transport on the platform, far-side return, and reset to a clear pose. | Current phase and evidence of possession, release, and clearance |
| ROS communication component | Publish local handoff status, read the peer’s status, reject invalid inputs, and keep the latest status available to the local state logic. | Peer status for the active run and cube |
| Startup and tick | Bind each controller to its own Webots robot, initialize ROS and devices, and run one update per simulation tick. In driver mode the Webots ROS driver owns the simulation step. | A visible ready or fault state and logs tied to a robot and simulation time |

```mermaid
flowchart LR
    W[Webots world and robot devices]
    D[Device access and movement methods]
    V[Color and task functions]
    A[Robot 1 task controller]
    B[Robot 2 task controller]
    R[ROS status topics]
    W --- D
    D --> V
    V --> A
    D --- A
    D --- B
    A <--> R
    B <--> R
```

Keep the lab’s direct method names, ordinary variables, loops, and `if/elif` branches. Put feedback correction in a small function next to movement only if a measured docking problem calls for it. A separate task framework, state-machine library, or navigation stack would add setup with no established need. The one structural change is to advance movement over successive simulator ticks. Nested loops that step Webots while awaiting a move would delay peer-status handling and could bypass the custody check. A single tick can check feedback, deadlines, and the current state before issuing the next command.

## Configuration and version checks

Keep measured quantities with the selected robot and world definition. Record the device names, speed limits, permitted pose source, waypoint and docking positions, arm poses, sensor sampling intervals, and tolerances. Use a known board observation position with an explicit read direction, and one known docking position per cube station. If pose sensors are permitted, use measured position and heading at the docking points. If the course restricts them, evaluate wheel encoders and the permitted line or distance sensors at Phase 5. Use feedback for the final docking tolerance and crossed-line evidence in either case.

The reviewed workstation runs Ubuntu 24.04, Python 3.12, and Webots R2025a. ROS was absent from the checked command and package locations. Start by verifying ROS 2 Jazzy with the 2025.0.0 Webots ROS driver and the system Python. That driver release targets R2025a. Bind two uniquely named external controllers to the world with the official driver and use original Python update code for the assignment. The first compatibility test is one sensor read and a harmless ROS status exchange through each robot binding. [Jazzy Ubuntu support](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst), [Webots ROS 2 release](https://github.com/cyberbotics/webots_ros2/releases/tag/2025.0.0), [Python driver setup](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Simulators/Webots/Setting-Up-Simulation-Webots-Basic.rst)
