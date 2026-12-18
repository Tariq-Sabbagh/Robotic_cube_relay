# Handoff for project planning

## Purpose and authorization

The student team is developing an original two-robot cube relay for the Damascus University 2026–2027 practical robotics assignment using Webots, ROS, and Python. Preserve the lab style of direct device access, small Python functions, and explicit conditional states. Work on one phase at a time and review the plan and evidence with the team before advancing.

The team reports that the TA allows AI assistance as long as students fully understand what they build and how it works. The [assignment PDF](../2026_2027_مشروع_مقرر_الروبوتية_عملي_مخبر_1.pdf) calls for a fresh project and original controller work. Use the labs and TA material to explain each choice and show how to verify it. Phase 2 is currently at documentation review. The team will perform ROS installation and configuration manually from the guide. Keep package installation, project implementation, and simulator work pending while the team reviews this phase.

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
- Local inspection found Ubuntu 24.04, system Python 3.12, and Webots R2025a. ROS executables and packages were absent from the checked locations. Candidate stack compatibility is based on upstream documentation and awaits a lab check.
- **Phase 1 documentation is complete.** The team chose the KUKA youBot as its primary candidate. The proposed pair is two R2025a stock single-arm models with their built-in rear plates fitted and empty. The pinned PROTO verifies the wheel, arm, and finger sensors and the presence of the plate. It has no built-in camera. Add color sensing to Robot 1 through `bodySlot` during the later build. [Model evidence and provisional sensor plan](ARCHITECTURE.md#phase-1-youbot-feasibility)
- **Phase 2 documentation is ready for review.** The TA PDF has been reviewed in full. [ROS_SETUP.md](ROS_SETUP.md) records the verified workstation facts, manual install steps, CLI topic check, Python exercise, and bridge checks. ROS is pending installation, so none of the runtime checks have results yet.
- **Physical results are pending.** Final adoption for both roles, the platform handoff rule, cube dimensions and grip evidence, joint poses and clearances, and camera coverage need evidence from the team’s tests.

## Continue from the current evidence

1. Review [ROS_SETUP.md](ROS_SETUP.md) with the team. The team will install and source Jazzy, prove a topic with two terminals, and work through the TA’s practice package. Review what the tests show before adding the driver and scheduling the two-bindings smoke test.
2. Record the Phase 2 results before proceeding to the arena. Use [RISKS.md](RISKS.md) for the open handoff, crossing boundary, and sensing questions. Use the [Phase 1 trial checklist](IMPLEMENTATION_PLAN.md#measurements-for-the-later-feasibility-trials) for role-specific measurements. Try both handoff sites from one Robot 2 pose, then evaluate repositioning if required. Record observed results before finalizing the pair or geometry.
3. Update the planning documents together when a decision changes. A change to the physical handoff affects geometry, the state completion conditions, and the integration tests. A change to the tile rules affects the board test cases and expected task list.
4. Link each accepted decision to the instructor’s clarification or the team’s test record. If the team later chooses the +2 challenge, first check whether both robots can retain and retrieve two ordered cubes with the proposed tray setup. The current device methods and one-cube ROS protocol need no batching configuration.
