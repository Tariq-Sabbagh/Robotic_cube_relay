# Handoff for project planning

## Purpose and authorization

The student team is planning an original two-robot cube relay for the Damascus University 2026–2027 practical robotics assignment. The project uses Webots, ROS, and Python. The request for this directory covers assignment analysis, review of the existing labs, and documentation of a proposed design. Creating this planning package leaves the build, configuration, simulation, and final verification to the team.

Page 5 of the [assignment PDF](../2026_2027_مشروع_مقرر_الروبوتية_عملي_مخبر_1.pdf) requires a fresh project and original controller work. It prohibits ready-made projects, ready-made controller code, and relying on AI tools to complete the project. Confirm the course’s position on AI-assisted planning before relying on this package for the assignment. Treat this file as a planning handoff. A later request for planning or review should be checked against the same course instructions and the scope the team has authorized.

## Source map

| Location | What to inspect |
| --- | --- |
| [Assignment PDF](../2026_2027_مشروع_مقرر_الروبوتية_عملي_مخبر_1.pdf) | Pages 1–2 define the arena and editable tiles. Pages 2–3 define positional pairing, empty crossing, and the two-robot relay. Page 4 defines grading. Page 5 defines originality, submission, and interviews. Compare extracted text with the rendered pages when an apparent requirement is unclear. |
| [first_project](../first_project/), [line_follow](../line_follow/), [temp.py](../temp.py), [EpuckSim](../EpuckSim/) | Familiar wheel and position-sensor setup, movement helpers, range mapping, and one- or two-encoder travel measurements |
| [PID](../PID/), [seconde_project](../seconde_project/), [second.](../second./second/codes/), [line-track project](../Webots_Line_Track_Project/) | Steering, multi-sensor line estimates, per-step control, range conversion, and isolated sensor logging |
| [PID_Kuka](../PID_Kuka/), [omni-wheel project](../second./second/codes/omni_wheels/) | A four-wheel model and an incomplete Python movement lab. The folder also contains Cyberbotics sample C code and binaries. Use the device evidence to understand the hardware. |
| [Evaluation project](../second./second/project/), [exam kit](../Webots_Epuck_Exam_Kit/), [Init](../Init/) | Exam and obstacle-avoidance references. Check initialization before relying on an example’s claimed device coverage. The audit documents the missing attributes and other observed errors. |
| [ROS 2 publisher and subscriber guide](../ros2_publisher_subscriber_descriptive_guide.pdf) | Local ROS topic learning material. The examples illustrate standalone nodes. The future Webots driver integration needs bounded status processing during its own step. |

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
- **Physical and integration results are pending.** Final adoption for both roles, the platform handoff rule, cube dimensions and grip evidence, joint poses and clearances, camera coverage, and the local ROS driver check need evidence. The expected work here ends at documentation review. The students have yet to create the project world and controllers or run the tests.

## Continue from the current evidence

1. Review the Phase 1 recommendation with the team. Use [RISKS.md](RISKS.md) to record the instructor’s resolutions on allowed planning assistance, the handoff, the crossing boundary, and sensing rules.
2. After that review, use the [Phase 1 trial checklist](IMPLEMENTATION_PLAN.md#measurements-for-the-later-feasibility-trials) to prepare the role-specific measurements. The next execution phase is the stack check, followed by the world and Phase 5 trials. Try both handoff sites from a single Robot 2 pose, then evaluate repositioning if its usable reach requires it. Record the observed results before finalizing the robot pair or geometry.
3. Update the planning documents together when a decision changes. A change to the physical handoff affects geometry, the state completion conditions, and the integration tests. A change to the tile rules affects the board test cases and expected task list.
4. Link each accepted decision to the instructor’s clarification or the team’s test record. If the team later chooses the +2 challenge, first check whether both robots can retain and retrieve two ordered cubes with the proposed tray setup. The current device methods and one-cube ROS protocol need no batching configuration.
