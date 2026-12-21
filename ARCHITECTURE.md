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

## Phase 1 youBot feasibility

**Evaluate two stock single-arm KUKA youBots.** Use the R2025a model with `numberOfArms` set to 1. This configuration includes a rear carrying plate. Leave the plate fitted and empty for the mandatory relay. The working proposal is to keep each cube in the gripper during a robot’s loaded travel and release it only at the approved handoff or destination. This keeps one custody decision per robot and avoids extra tray loading, retrieval, and position checks. The model is selected for evaluation. Final adoption for both roles depends on the later tests. [R2025a youBot model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/protos/Youbot.proto)

### Verified model evidence

| Component | What the R2025a source shows | What still needs to be measured |
| --- | --- | --- |
| Base | Four Mecanum wheel motors, `wheel1`–`wheel4`, with position sensors `wheel1sensor`–`wheel4sensor`. The reference world configures directional wheel friction with separate interior and exterior wheel materials. | Confirm axis signs, achievable stopping and docking error, and lateral drift on both the arena floor and platform. Measure the actual outer footprint, including wheels, for the arena fit. |
| Arm | Five motorized joints, `arm1`–`arm5`, with matching position sensors `arm1sensor`–`arm5sensor`. Each joint has its own travel and torque limits. | Find feasible approach, grip, lift, carry, and withdrawal poses at the intended heights. A target can be inside the arm’s geometric envelope and still require an impossible wrist angle or an approach that hits the platform or base. |
| Gripper | Two coupled linear fingers named `finger::left` and `finger::right`, each with a position sensor and a 25 mm modeled opening-side travel limit. The vendor helper uses a 21 mm closed offset, implying a nominal 21–71 mm jaw gap. | Measure the actual contact gap at the gripping faces, allow room for misalignment, and test the selected cube size, mass, and friction. The travel limit and nominal gap provide no evidence that a specific cube will stay in the gripper while driving. |
| Rear plate | The stock single-arm model supplies a rear plate with a collision surface. It has no modeled cube restraint. | If the team later pursues the +2 bonus, test usable tray space, independent access to the first and second cube, camera and arm clearance, and retention during turns and braking. Confirm that the proposed transfer and receipt satisfy the simultaneous transport rubric. |
| Sensor mounting | The stock PROTO exposes `bodySlot` and supplies no built-in camera. The earlier team world adds a distance sensor in this slot. | Verify a Robot 1 camera mounting angle that can see the editable board and cube stations without being blocked by the arm. Check that the selected observation also supports the needed custody confirmation. |

[R2025a model source](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/protos/Youbot.proto) · [R2025a gripper reference](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/libraries/youbot_control/src/gripper.c) · [Webots motor coupling](https://github.com/cyberbotics/webots/blob/master/docs/reference/motor.md#coupled-motors) · [R2025a wheel contact example](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/worlds/youbot.wbt) · [Team distance-sensor world](../PID_Kuka/worlds/E-puck-sim.wbt)

### Reach and sensing to validate

- **Robot 1 at floor level.** Check pickup at the cube station, placement on the raised near side, reacquisition from the raised far side, and release into each floor zone. At every dock, verify the full approach and withdrawal with the jaws open and with a cube in the gripper. Low floor targets beside the chassis and raised targets close to the platform lip need special attention.
- **Robot 2 on the platform.** Try one stationary base position first. A single position is viable only if the arm can reach both agreed transfer sites with the required jaw orientation and clearance. If those ranges do not overlap, try two stopped poses and a short repositioning route entirely on the platform, with wheel and arm clearance at its edges. For direct exchange, both arms must reach the same cube pose at different base heights and have space for both grippers and withdrawal.
- **Baseline feedback.** Use wheel position for travel estimates, arm position for settled poses, and finger position as a gripping check on both robots. Begin with one downward-oblique RGB camera on Robot 1 for the tile board and cube color at known observation poses. Treat a short lift observed with the permitted sensors as the grip check. A finger position alone cannot distinguish a held cube from a jam. Robot 2 needs a way to confirm custody and release even though it can learn the expected color from ROS. Add a view of its gripper or pad if the initial evidence is insufficient. Calibrate only the extra docking or edge sensor that the measured repeatability and course sensing rules call for.
- **Keep the code familiar.** Retain direct device lookup, named movement functions, sensor printouts, and a simple `if/elif` state loop. Use measured poses at fixed docks as the starting approach. The omni-wheel lab shows named base motions, but sets the arm and fingers in velocity mode at zero and performs no grasp. `Kuka_new.py` combines four-wheel commands with incomplete differential-drive routines. Use the new model’s positions and feedback to plan a grasp, and validate it from the student’s own tests.
- **Keep room for the bonus.** Keep base and gripper methods separate from the task sequence so a future tray experiment can use the same device methods. The baseline uses one active cube and the existing status messages. Reassess storage and transfer behavior only if the team elects the +2 challenge after the single-cube relay is repeatable. Any tray-carried cube on Robot 1 counts as cargo under the empty-crossing rule.

The implemented bonus uses a removable carrier with two pockets and a magenta handle. Both single-arm youBots grip the same handle. This keeps the two cubes together through each physical handoff and keeps the stock rear plates empty. `BonusRelay` adds the first pair’s states and reuses the regular relay for pickup searches and for jobs 3 and 4. [Carrier and controller guide](PROJECT_GUIDE.md)

The [Phase 1 plan](IMPLEMENTATION_PLAN.md#1-robot-selection-and-feasibility) specifies how to decide whether both roles pass. Use TIAGo as a fallback comparison if the youBot still misses a required reach or clearance after feasible changes to the platform, dock positions, and cube dimensions. [R2025a TIAGo model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/pal_robotics/tiago/protos/Tiago.proto)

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

The verified workstation runs Ubuntu 24.04, Python 3.12, ROS 2 Jazzy, and Webots R2025a with the matching Webots ROS driver. A fresh workstation can start with the two-terminal topic exercise and the TA’s `ament_python` package before launching the project. [Phase 2 setup](ROS_SETUP.md) · [Webots ROS 2 release](https://github.com/cyberbotics/webots_ros2/releases/tag/2025.0.0)

The TA’s publisher/subscriber pair teaches one topic direction. Each robot in the relay publishes its phase on its own topic and subscribes to the other robot’s topic. Keep camera frames local and publish only coordination status. The standalone exercise processes callbacks with `rclpy.spin()`. The Webots driver already owns stepping, so each robot update gives pending ROS callbacks a bounded opportunity to run and then checks sensor evidence and the current state. Bind each uniquely named youBot to its own external controller so it uses the team’s Python update. For the first integration check, match one named device reading and harmless status to each binding. [TA guide](../ros2_publisher_subscriber_descriptive_guide.pdf) · [Python driver setup](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Simulators/Webots/Setting-Up-Simulation-Webots-Basic.rst)
