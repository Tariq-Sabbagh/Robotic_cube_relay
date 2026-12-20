# Handoff for project planning

## Purpose and authorization

The student team is developing an original two-robot cube relay for the Damascus University 2026–2027 practical robotics assignment using Webots, ROS, and Python. Preserve the lab style of direct device access, small Python functions, and explicit conditional states. Work on one phase at a time and review the plan and evidence with the team before advancing.

The team reports that the TA allows AI assistance as long as students fully understand what they build and how it works. The [assignment PDF](../2026_2027_مشروع_مقرر_الروبوتية_عملي_مخبر_1.pdf) calls for a fresh project and original controller work. Use the labs and TA material to explain each choice and show how to verify it. The team has requested the Phase 3 world and its review steps. Controller development belongs to the later phases.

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
- Robot 2 starts on the raised platform and relays the active cube from the near side to the far side. Robot 1 has an empty gripper and an empty rear plate at the crossing. It receives the cube back before placing it in Half 2. Only a verified final placement completes an index. The baseline is one gripper-held cube per cycle. Carrying and receiving two together is an optional +2 challenge.
- Keep the team’s simple methods, explicit device names, and `if/elif` task states. Keep feedback checks bounded and advance the controllers once per simulator tick. Only the task phase that owns an action should command the corresponding actuator.
- Use the proposed ROS status topics for coordination. Accept the expected state for the active run and cube, and check the physical evidence before advancing. Reset both robots and the scene together if custody or the peer’s progress becomes uncertain.
- The project requires Webots, ROS, and Python. The recorded baseline candidate is Webots R2025a, ROS 2 Jazzy, and the matching Webots ROS driver. Keep the student’s actual version and model decisions with the evidence from their own trials.

## Current progress

- All five pages of the assignment were reviewed, including the arena diagram and grading table. The extracted text included a white-on-white instruction on pages 3–4 that needs confirmation from the course copy.
- Twenty-one Python sources were inspected and syntax-checked without execution. The [lab review](ARCHITECTURE.md#what-the-lab-work-contributes) records specific limitations and which practices the team already understands. No ROS integration or color-reading controller was found in the inspected lab sources.
- Local inspection found Ubuntu 24.04, system Python 3.12, Webots R2025a, and an installed Jazzy directory at `/opt/ros/jazzy`.
- **Phase 1 documentation is complete.** The team chose the KUKA youBot as its primary candidate. The proposed pair is two R2025a stock single-arm models with their built-in rear plates fitted and empty. The pinned PROTO verifies the wheel, arm, and finger sensors and the presence of the plate. It has no built-in camera. Add color sensing to Robot 1 through `bodySlot` during the later build. [Model evidence and provisional sensor plan](ARCHITECTURE.md#phase-1-youbot-feasibility)
- **Phase 2 is complete as reported by the team.** [ROS_SETUP.md](ROS_SETUP.md) records the TA materials, manual install steps, and the checks the team ran. Preserve the team’s evidence of those checks if needed for later debugging.
- **Phase 3 world is ready for layout review.** [cube_relay.wbt](worlds/cube_relay.wbt) implements the user’s sketch using a 6 m × 5 m arena and a centered 1.50 m square platform. [PHASE_3.md](PHASE_3.md) explains the tile edit, preset colors, and review checklist. Both robots are parked for this phase.
- **Phase 4 and the base motion trial passed in the simulator.** Both ROS device bindings report finite readings, and the GPS and inertial unit close the loop for floor and platform docking. The next step is the physical grasp and release trial. Follow [CHECKPOINTS.md](CHECKPOINTS.md) for the latest verified behavior.
- **Phases 5 and 6 passed.** Robot 1 physically lifted the yellow cube and placed it on the near mark. The test observer checked its position. The camera read both the original and reordered boards and confirmed all four station colors. Next connect the relay states and test both sides of a handoff.
- **Phases 7 and 8 passed.** Both controllers completed the one-cube sequence. The verifier observed both ROS directions, both physical handoffs, the empty crossing, and the final blue-zone placement. Five unit tests checked the state guards. Next run the four-cube repeatability and reordered-board checks.

## Continue from the current evidence

1. Follow [PHASE_3.md](PHASE_3.md) to review the world. Check the geometry, test a tile swap, and capture the top-down layout with both docks and the crossing route.
2. Record requested world changes and use [RISKS.md](RISKS.md) for the open handoff, crossing boundary, and sensing questions. When the team reaches the manipulation trials, use the [Phase 1 checklist](IMPLEMENTATION_PLAN.md#measurements-for-the-later-feasibility-trials). Try both handoff sites from one Robot 2 pose, then evaluate repositioning if required.
3. Update the planning documents together when a decision changes. A change to the physical handoff affects geometry, the state completion conditions, and the integration tests. A change to the tile rules affects the board test cases and expected task list.
4. Link each accepted decision to the instructor’s clarification or the team’s test record. If the team later chooses the +2 challenge, first check whether both robots can retain and retrieve two ordered cubes with the proposed tray setup. The current device methods and one-cube ROS protocol need no batching configuration.
