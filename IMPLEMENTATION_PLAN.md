# Student implementation roadmap

Work from independent tests to a one-cube relay and then a complete four-cube run. Keep a short record of measured limits and decisions alongside the phase that produced them. The checks below are planned student activities.

## 1. Confirm the assignment and shortlist the robots

- **Objective.** Translate the PDF into a checklist the team can demonstrate and grade. Shortlist the youBot and TIAGo for both roles.
- **Prerequisites.** Read the five-page PDF, work through its example by hand, and review the [requirements and grading evidence](README.md).
- **Deliverable.** A shortlist for each role, a requirement-to-test checklist, and a record of the instructor’s answers on handoff, crossing boundary, tile rules, and permitted sensing.
- **Verification.** Every teammate can explain why a yellow cube goes to the blue area in the PDF example and why Robot 1 must cross empty.
- **Challenge.** The same platform must meet the assignment’s minimum size and permit useful arm reaches. Finalize the hardware after the physical trials in Phase 5.

## 2. Verify the development environment

- **Objective.** Agree on one repeatable Webots, ROS, driver, and Python stack for all team members.
- **Prerequisites.** Use the instructor’s mandated stack if specified. Otherwise start with Ubuntu 24.04, system Python 3.12, Webots R2025a, ROS 2 Jazzy, and the matching Webots ROS driver version documented in [Architecture](ARCHITECTURE.md).
- **Deliverable.** A recorded version list, environment setup for the team, and a minimal team-built integration check with two uniquely named robot bindings.
- **Verification.** Observe a sensor update from each Webots robot in its own Python controller and a harmless ROS status exchange. Check that pausing and resetting the world has the expected effect and that a missing robot binding is visible.
- **Challenge.** The lab worlds span Webots releases, and the existing virtual environment is isolated from system packages. Verify imports and robot bindings from the same environment used for the demonstration.

## 3. Lay out the new virtual arena

- **Objective.** Build the arena geometry and place the pickup stations, tile board, fixed destinations, and robot starting poses.
- **Prerequisites.** Use candidate footprints, the PDF layout rules, a provisional handoff method, and the stack from Phase 2.
- **Deliverable.** An original world with a centered square platform, two equal halves, four movable colored cubes, eight independently editable tile positions, and four fixed colored zones. Include a diagram or dimension sheet with the centerline, each robot’s docking sites, and the empty crossing route. Make starting robot and cube poses reproducible after reset.
- **Verification.** Measure both platform dimensions and gaps. Change at least one tile color in the scene and confirm the change is visible in the planned camera view while destination colors stay fixed. Inspect both robots’ base and arm envelopes at the handoff points.
- **Challenge.** Platform height, cube physics, and docking clearances interact. Keep this initial layout adjustable until the reach and retention trials pass.

## 4. Define responsibilities and device interfaces

- **Objective.** Agree on how the team’s simple classes and functions share work.
- **Prerequisites.** Use the role list, world layout, and device inventory from Phases 1–3.
- **Deliverable.** The component map in [Architecture](ARCHITECTURE.md), a list of motor and sensor names for each candidate, a common convention for coordinates and units, and written completion evidence for each movement and arm action.
- **Verification.** Walk through a delivery with the component map. The device class supplies observations, Robot 1 owns the job index, Robot 2 owns platform transport, and each robot’s state determines which motion is appropriate.
- **Challenge.** Fit the old movement style into one update per simulation tick. Separate actuator commands from checks for arrival, settling, faults, and deadlines.

## 5. Test base movement, sensors, and manipulation independently

- **Objective.** Select the final robot pair and prove each operation before introducing the peer robot’s task logic.
- **Prerequisites.** Use a team-built test scene, realistic cube physics, a platform of adjustable height, a device inventory, and the candidate models. Use a stationary peer or marked positions where a second arm is needed for geometry checks.
- **Deliverable.** Recorded device names and units, repeatable docking tolerances, usable joint poses, calibrated cube and gripper dimensions, and the chosen robots for the two roles.
- **Verification.** Run forward, backward, turn, stop, and, where supported, lateral travel at low speed. Repeat docking with an empty and loaded robot. Record sensor readings over known tile colors and relevant lines or obstacles. Test arm home, approach, grasp, lift, carry, clear, and release at the floor, both platform edges, and the destinations. Test a stalled move and an unreachable grasp. Confirm Robot 2 can reach both sides safely or reposition within platform limits.
- **Challenge.** Gripper feedback that indicates the fingers stopped can also mean they hit a surface. Confirm the cube follows a small lift and remains stable during the normal carry motion. Record the observed evidence and the limits the team selects.

## 6. Read tile colors and pick the requested cubes

- **Objective.** Create the eight-color job list from camera observations and verify the requested cube before lifting it.
- **Prerequisites.** Use the selected robot, the final camera mounts, an explicit board read direction, fixed pickup stations, and the measured arm poses.
- **Deliverable.** A simple color classifier calibrated under the arena lighting, a documented tile sampling order, and a verified pickup and placement routine for the chosen geometry.
- **Verification.** Collect samples from the centers of all four tile colors, plus background and partly obscured tiles. Read the PDF example and at least one reordered board. Check the indexed destinations by hand. Change a cube’s visible color or block its view during a test and verify that pickup is withheld. Use the robot’s camera readings at run time. [Webots camera reference](https://www.cyberbotics.com/doc/reference/camera?version=released)
- **Challenge.** Camera view, shadows, and reflections can make a measurement ambiguous. Start with one camera and known observation poses. Check whether its field of view covers both board reading and cube verification before adding a view. Reread unknown colors within a measured limit, then report the affected tile or cube.

## 7. Walk through each robot’s states

- **Objective.** Make Robot 1’s delivery and Robot 2’s relay explainable as simple state transitions.
- **Prerequisites.** Base movement, sensor reads, grasps, and releases pass independently. The accepted handoff arrangement is known.
- **Deliverable.** Two small state machines following the [transition tables](STATE_MACHINE.md), with clear conditions for waiting, stopping, and making progress.
- **Verification.** Exercise each robot with controlled peer statuses before combining them. Show that Robot 1 waits near the divider until it is empty and Robot 2 has accepted the cube. Show that Robot 2 waits for the far dock before making the cube available. Verify that a failed release or a missed dock does not advance the task.
- **Challenge.** A physical action can span many ticks. Report a transition once the controller observes completion and confirms clearance.

## 8. Exercise the ROS handoff

- **Objective.** Coordinate one complete pickup, relay, retrieval, and placement using the two ROS status topics.
- **Prerequisites.** Both controllers work independently and share the same geometry, color vocabulary, and state meanings.
- **Deliverable.** A captured ROS trace showing each reported phase, with run and cube index, alongside the same physical events in Webots.
- **Verification.** Delay or repeat a status, present one with a previous run ID or wrong cube index, and omit one altogether. Verify that valid repeated statuses leave the next motion unchanged and that lost progress reaches the planned fault state. Reset both controllers and the world and start a fresh run.
- **Challenge.** A peer message can arrive before the local robot reaches the required pose. Check both local evidence and the matching peer phase before moving.

## 9. Demonstrate and prepare for the interview

- **Objective.** Complete the four-cube relay reliably and prepare evidence for each grading item.
- **Prerequisites.** A complete one-cube run through ROS and fixes for the independent and joint failures found earlier.
- **Deliverable.** A scenario record, arena image, video, and a package of the team’s own project files. Keep the version list and the instructor’s clarifications with the record.
- **Verification.** Run the cases below from documented starting conditions. Check Drive access, the form deadline, and that every student can explain the indexed goal, physical transfer, ROS statuses, and a fault scenario.
- **Challenge.** Show the tile reading and both sides of each handoff clearly enough to trace a cube from pickup to its zone. Schedule the batching challenge after the baseline passes.

| Scenario | Acceptance evidence |
| --- | --- |
| PDF example | Four correct pickups in order. Yellow goes to blue, green to green, red to yellow, and blue to red. For each cube show the raised-area transfer, empty crossing, far-side receipt, and stable placement. |
| Rearranged board | Change visible tile order in Webots, reset the run, and form a different job list from the new reading. Include a cube whose destination color differs from its own color. |
| Repeatability | Use three consecutive clean runs as a team target. Check crossing clearance and empty custody on both directions and verify the final count and stop. Measure near-dock clearance with the instructor’s interpretation of the divider rule. |
| Perception or physical failure | An obscured tile, failed grasp, dropped cube, or failed docking leaves the affected job incomplete. The base stops on fault and the log identifies the blocked phase. |
| Peer and reset failure | A duplicate or stale status cannot trigger a second transfer. An absent peer produces a bounded wait. A coordinated reset starts a clean run. |
| Optional two-cube challenge | Use the next two consecutive jobs. Show both cubes together during Robot 1’s outbound transport, Robot 2’s relay, and Robot 1’s far-side receipt. Verify placement according to the same matrix pairing. |
