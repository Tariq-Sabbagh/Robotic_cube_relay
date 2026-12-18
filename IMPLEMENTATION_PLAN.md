# Student implementation roadmap

Work from independent tests to a one-cube relay and then a complete four-cube run. Keep a short record of measured limits and decisions alongside the phase that produced them. The checks below are planned student activities.

## 1. Robot selection and feasibility

- **Objective.** Evaluate two stock R2025a single-arm KUKA youBots for the mandatory four-cube relay. Carry one cube at a time in the gripper between exchanges. Keep the rear plate empty in the baseline. The +2 batching challenge is a separate decision after the baseline works.
- **Prerequisites.** Read the five-page PDF, work through its example by hand, and review the [verified model notes and sensing choices](ARCHITECTURE.md#phase-1-youbot-feasibility). Confirm the acceptable handoff and crossing boundary, tile rules, and permitted evidence for docking and custody.
- **Deliverable.** A paper feasibility decision, a provisional sketch with floor stations and platform-side docks, and a list of the dimensions and observations to gather later. Record the single-arm model and empty-plate policy as the baseline for evaluation. Leave cube dimensions, platform height, final sensor mounts, and adoption of the pair open.
- **Verification.** Walk through the route from the cube’s pickup station to its indexed destination and identify the grasp, travel, and release evidence for both robots. Account for the minimum platform size, both wall-side gaps, and the empty crossing route in the sketch. The paper review establishes the candidate for later trials. Use the Phase 5 reach, grip, and clearance results to confirm model suitability.
- **Challenge.** Robot 1 works from floor level and Robot 2 works from the raised surface. The two arms must access the same handoff locations with space to approach and withdraw. If one Robot 2 pose cannot reach both sides, check whether two stopped poses and a short safe route fit on the platform.

### Measurements for the later feasibility trials

These are planned checks for after the documentation review. Record the dock position, target height and offset, cube size and mass, observed clearances, and feedback used for each trial.

| Trial | Pass evidence | First adjustment if it fails |
| --- | --- | --- |
| Gripper opening, lift, and carry | A cube fits with opening clearance, the fingers hold it through a short lift and a representative drive and stop, and release leaves it resting on the target. An empty or obstructed grasp is distinguishable from a successful lift. | Review gripping faces, cube size and friction, and the planned carry pose. Recheck the feedback used to confirm possession. |
| Robot 1 floor and platform reach | From stopped docks, reach a floor pickup, the near-side offer position, the far-side receipt position, and each required floor-zone release. The arm and cube clear the base and platform through each approach and retreat. | Adjust dock positions and platform height within assignment constraints. Check wrist orientation before extending reach. |
| Robot 2 near-to-far transfer | Acquire at the near site and return at the far site while maintaining base support on the platform and clearing the platform edge. Check a single position first, then two positions if needed. | Move the handoff sites within the approved layout or test a short repositioning route on top. |
| Shared handoff | With platform pads, both arms independently reach each agreed pad and can take turns entering. With direct transfer, a stationary donor and receiver can grip the same cube pose without interference and can withdraw after release. | Adjust the shared pose or the approved pad position while preserving the divider rule. |
| Feedback and crossing | Robot 1 can read the eight tiles and check a requested cube color. Both robots can distinguish possession, clearance, and receipt using permitted observations. The worst observed docking and stopping errors fit within the chosen margins. Robot 1 can make both legs of the floor crossing with its gripper and plate empty. | Calibrate the view or one permitted docking aid, then retest before changing the controller architecture. |

Select the youBot for both roles if the required positions and transfers pass with repeatable margin. If either role still fails after the geometry adjustments above, compare an alternate for that role against the same criteria. Keep the environment and later tests unexecuted until the team has reviewed Phase 1.

## 2. Verify the development environment

- **Objective.** Make ROS and Python work on their own before introducing Webots. Build understanding from the TA’s publisher/subscriber exercise and keep the simulator check small.
- **Prerequisites.** Review the [manual ROS setup guide](ROS_SETUP.md) with the team. The prepared stack is Ubuntu 24.04, system Python 3.12, ROS 2 Jazzy, Webots R2025a, and the driver version that targets R2025a. The team runs installation commands after review.
- **Deliverable.** A version record and evidence for four checkpoints. Confirm Jazzy and its Python imports, exchange one harmless topic in two terminals, build and explain the TA’s Python exercise in a scratch workspace, then verify the driver package and two distinct robot bindings in a minimal scene.
- **Verification.** At the CLI checkpoint, explain the topic, type, and endpoint counts. At the exercise checkpoint, predict what changes in the subscriber output after changing the publisher’s text or timer. At the Webots checkpoint, match a device reading and harmless status to each binding, then observe pause and reset behavior. Review those results together before Phase 3.
- **Challenge.** A ROS package can be installed but unavailable in an unsourced terminal. A scratch workspace overlay can mask the intended package, and the old virtual environment can change which Python modules are visible. Start each check in a clean terminal and add only the setup files needed for that check.

## 3. Lay out the new virtual arena

- **Objective.** Build the arena geometry and place the pickup stations, tile board, fixed destinations, and robot starting poses.
- **Prerequisites.** Use candidate footprints, the PDF layout rules, a provisional handoff method, and the stack from Phase 2.
- **Deliverable.** The [first arena world](worlds/cube_relay.wbt) has a centered square platform, two equal halves, four physical colored cubes, eight independently editable tiles, and four fixed colored zones. [Phase 3 notes](PHASE_3.md) record the dimensions, docks, empty crossing route, and Mecanum contact reference. Load the saved scene to restore the starting poses.
- **Verification.** Open paused and check both platform dimensions and gaps. Swap the first two tiles and read the changed sequence while the cubes and zones stay fixed. Inspect the base stops and handoff marks and capture a top-down review image. Camera visibility and arm reach are measured in the later sensing and manipulation trials.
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
- **Deliverable.** The completed Phase 1 trial record, including device names and units, repeatable docking tolerances, usable joint poses, calibrated cube and gripper dimensions, and the chosen robots for the two roles.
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
- **Prerequisites.** Both controllers work independently and share the same geometry, color vocabulary, and state meanings. Reuse the topic inspection workflow learned in Phase 2 to examine both relay directions.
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
