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

## System invariants

- Robot 1 owns the eight readings, the four indexed cube-to-zone pairs, and the current index. The assignment example maps yellow to blue, green to green, red to yellow, and blue to red.
- Robot 2 starts on the raised platform and relays the active cube from the near side to the far side. Robot 1 crosses with empty custody and receives the cube back before placing it in Half 2. Only a verified final placement completes an index. The baseline is one cube per cycle.
- Keep the team’s simple methods, explicit device names, and `if/elif` task states. Keep feedback checks bounded and advance the controllers once per simulator tick. Only the task phase that owns an action should command the corresponding actuator.
- Use the proposed ROS status topics for coordination. Accept the expected state for the active run and cube, and check the physical evidence before advancing. Reset both robots and the scene together if custody or the peer’s progress becomes uncertain.
- The project requires Webots, ROS, and Python. The recorded baseline candidate is Webots R2025a, ROS 2 Jazzy, and the matching Webots ROS driver. Keep the student’s actual version and model decisions with the evidence from their own trials.

## Current progress

- All five pages of the assignment were reviewed, including the arena diagram and grading table. The extracted text included a white-on-white instruction on pages 3–4 that needs confirmation from the course copy.
- Twenty-one Python sources were inspected and syntax-checked without execution. The [lab review](ARCHITECTURE.md#what-the-lab-work-contributes) records specific limitations and which practices the team already understands. No ROS integration or color-reading controller was found in the inspected lab sources.
- Local inspection found Ubuntu 24.04, system Python 3.12, and Webots R2025a. ROS executables and packages were absent from the checked locations. Candidate stack compatibility is based on upstream documentation and awaits a lab check.
- The team has a proposed component layout, phase roadmap, and FSMs. The recommended robot trial begins with the youBot and compares TIAGo if needed. The final pair, handoff method, arena measurements, sensing choices, and thresholds are open. No world or controller for this project has been created, and no simulation or training has been run.

## Continue from the current evidence

1. Use [RISKS.md](RISKS.md) to record the instructor’s resolutions, including allowed planning assistance, handoff method, and sensing rules.
2. Use [IMPLEMENTATION_PLAN.md](IMPLEMENTATION_PLAN.md) to sequence the team’s stack check, original world, and role-specific trials. Record observed results before settling robot choice or numerical parameters.
3. Update the planning documents together when a decision changes. A change to the physical handoff affects geometry, the state completion conditions, and the integration tests. A change to the tile rules affects the board test cases and expected task list.
4. Track progress by demonstrated milestones. A source check, a proposed transition, and a completed simulator trial are different forms of evidence. Link each accepted decision to the instructor’s clarification or the team’s test record.
