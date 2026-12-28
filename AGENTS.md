# Project handoff

## Purpose and authorization

The student team is developing an original two-robot cube relay for the Damascus University 2026–2027 practical robotics assignment using Webots, ROS, and Python. Preserve the lab style of direct device access, small Python functions, and explicit conditional states. Work on one phase at a time and review the plan and evidence with the team before advancing.

The team reports that the TA allows AI assistance as long as students fully understand what they build and how it works. The assignment calls for a fresh project and original controller work. Use the labs and TA material to explain each choice and show how to verify it. [Assignment PDF](../2026_2027_مشروع_مقرر_الروبوتية_عملي_مخبر_1.pdf)

## Source map

| Location | What to inspect |
| --- | --- |
| [Assignment PDF](../2026_2027_مشروع_مقرر_الروبوتية_عملي_مخبر_1.pdf) | Pages 1–2 define the arena and editable tiles. Pages 2–3 define positional pairing, empty crossing, and the two-robot relay. Page 4 defines grading. Page 5 defines originality, submission, and interviews. Compare extracted text with the rendered pages when an apparent requirement is unclear. |
| [first_project](../first_project/), [line_follow](../line_follow/), [temp.py](../temp.py), [EpuckSim](../EpuckSim/) | Familiar wheel and position-sensor setup, movement helpers, range mapping, and one- or two-encoder travel measurements |
| [PID](../PID/), [seconde_project](../seconde_project/), [second.](../second./second/codes/), [line-track project](../Webots_Line_Track_Project/) | Steering, multi-sensor line estimates, per-step control, range conversion, and isolated sensor logging |
| [PID_Kuka](../PID_Kuka/), [omni-wheel project](../second./second/codes/omni_wheels/) | A four-wheel model and an incomplete Python movement lab. The folder also contains Cyberbotics sample C code and binaries. Use the device evidence to understand the hardware. |
| [Evaluation project](../second./second/project/), [exam kit](../Webots_Epuck_Exam_Kit/), [Init](../Init/) | Exam and obstacle-avoidance references. Check initialization before relying on an example’s claimed device coverage. The audit documents the missing attributes and other observed errors. |
| [TA ROS 2 publisher and subscriber guide](../ros2_publisher_subscriber_descriptive_guide.pdf) | Nine pages covering topics, `rclpy` timers and callbacks, `ament_python` packaging, `colcon` and overlays, CLI inspection, and troubleshooting. Use the standalone exercise before the Webots bridge. [Phase 2 analysis and commands](ROS_SETUP.md) |

## System invariants

- Robot 1 owns the eight readings, the four indexed cube-to-zone pairs, and the current index. The assignment example maps yellow to blue, green to green, red to yellow, and blue to red.
- Robot 2 starts on the raised platform and relays the active cargo from the near side to the far side. Robot 1 has an empty gripper and an empty rear plate at each divider crossing. The baseline is one gripper-held cube per cycle. The bonus relays the first two cubes together using the stock rear plate and gripper.
- Keep the team’s simple methods, explicit device names, and `if/elif` task states. Keep feedback checks bounded and advance the controllers once per simulator tick. Only the task phase that owns an action should command the corresponding actuator.
- Use the proposed ROS status topics for coordination. Accept the expected state for the active run and cube, and check the physical evidence before advancing. Reset both robots and the scene together if custody or the peer’s progress becomes uncertain.
- The project requires Webots, ROS, and Python. The recorded baseline candidate is Webots R2025a, ROS 2 Jazzy, and the matching Webots ROS driver. Keep the student’s actual version and model decisions with the evidence from their own trials.

## Current progress

- All five pages of the assignment were reviewed, including the arena diagram and grading table. The extracted text included a white-on-white instruction on pages 3–4 that needs confirmation from the course copy.
- Twenty-one Python sources were inspected and syntax-checked without execution. The [lab review](ARCHITECTURE.md#what-the-lab-work-contributes) records specific limitations and which practices the team already understands. No ROS integration or color-reading controller was found in the inspected lab sources.
- Local inspection found Ubuntu 24.04, system Python 3.12, Webots R2025a, and an installed Jazzy directory at `/opt/ros/jazzy`.
- The arena uses two stock R2025a single-arm youBots and a centered 1.50 m square platform. The lower-left tile board remains editable in Webots. [Arena fields and tile editing](PHASE_3.md)
- The default ROS launch runs the four-cube relay. The regression stages cover the device bindings, docking, grasp and release, color sensing, and one-cube handoff. [Run and test commands](README.md)
- **Phase 9 is verified.** Three original-board runs and the two valid board variations passed. The unreadable tile produced the expected fault on both robots. The unit and Webots regression checks passed on the Phase 9 build. [Test results](CHECKPOINTS.md)
- **Color variations are verified.** A fully changed board and a different board with all four cube colors swapped both completed. Robot 1 tries the default pickup station first and checks the other unused stations with its camera if needed. Duplicate pickup tiles and a missing cube color stopped both robots. The teal arrow is a visual guide for the empty crossing. [Color test results](CHECKPOINTS.md#additional-color-trials) · [Arena guide](PHASE_3.md)
- **The stock-hardware bonus is verified in Webots.** Both carrying modes finished on the original board. The default two-on-plate mode also finished on a changed board. Both robots use the original gripper to load and unload each cube at two positions on each edge of the existing platform. [Bonus test results](CHECKPOINTS.md#two-cube-bonus-trials) · [Complete project guide](PROJECT_GUIDE.md)
- **Webots can start both controllers directly.** Its local controller uses the shared robot logic and publishes on the existing ROS topics. Start Webots from a Jazzy terminal and monitor the topics in a second terminal. The automated ROS launch uses a temporary world with external bindings. [Local controller setup](README.md#open-directly-in-webots)

## Continue from the current evidence

1. The four-cube baseline uses marked platform pads, simulated GPS and inertial readings for docking, and camera readings for cube and tile color. Course confirmation for the handoff method and sensing remains open. [Open decisions](RISKS.md)
2. After changing the scene or controllers, rerun the affected regression stages and the relay check. Record results before updating the checkboxes. [Test commands](README.md#reproduce-the-tests)
3. For a bonus demonstration, launch `stage:=bonus observe:=true`. Show both cubes aboard before each loaded trip and both cubes settled at each exchange. Confirm course approval of the pad-based two-cube exchange. [Assignment checklist](README.md#assignment-checklist)
