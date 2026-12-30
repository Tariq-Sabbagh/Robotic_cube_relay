# Two-robot cube relay

This Webots and ROS 2 project covers the Damascus University fifth-year AI robotics lab assignment for 2026–2027. Two single-arm KUKA youBots relay four cubes, one at a time, according to the eight tiles on the arena floor.

## Robots and arena

Each robot carries one cube in its gripper and uses the marked pads on the raised platform for handoffs. The controllers use simulated GPS and inertial readings to navigate, a downward-facing camera to read colors and locate cubes, and joint and finger feedback to grasp them. The two ROS status topics carry the run ID, job index, cube color, and current handoff phase. [Arena fields and tile editing](PHASE_3.md) · [Robot state machines](STATE_MACHINE.md)

The teal arrow illustrates Robot 1’s empty route around the platform after handing off a cube. Robot 1 drives through the same corridor in reverse between jobs. The arrow is for viewers. Robot 1 navigates using waypoints and sensor feedback.

## Open directly in Webots

The examples below use Bash. In Zsh, use `source /opt/ros/jazzy/setup.zsh` in each terminal. For the optional workspace overlay, use its `setup.zsh` file too. Run `ps -p $$ -o comm=` to check your current shell.

With ROS 2 Jazzy installed, close any open Webots window and run these commands from the project directory.

```bash
source /opt/ros/jazzy/setup.bash
webots --mode=pause worlds/cube_relay.wbt
```

The world already assigns `cube_relay_controller` to both youBots. To check or restore the assignments, expand `ROBOT_1` and `ROBOT_2` in the Scene Tree and set each `controller` field to `cube_relay_controller`. Keep their `name` fields as `robot_1` and `robot_2`. Press **Play** to start the four-cube relay. The Python controller uses the same `Robot` and `while robot.step(...)` pattern as the lab projects, and ROS carries the handoff messages. [Webots controller programming](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/docs/guide/controller-programming.md)

For the bonus, set both robots’ `controllerArgs` to `["bonus"]`, save the world, and reset the simulation before pressing Play. Use `["bonus", "split"]` for the one-on-plate and one-in-gripper mode. Use an empty list for the regular relay.

Use a second terminal to monitor ROS during the run.

```bash
source /opt/ros/jazzy/setup.bash
ros2 node list
ros2 topic echo /cube_relay/robot1/status
# Stop the first echo with Ctrl+C, then watch Robot 2.
ros2 topic echo /cube_relay/robot2/status
```

## Run the current build

To have ROS start Webots instead, run these commands from the project directory with ROS 2 Jazzy and Webots R2025a installed.

```bash
source /opt/ros/jazzy/setup.bash
cd ros_ws
colcon build --packages-select cube_relay
source install/setup.bash
export ROS2_WEBOTS_HOME=/usr/local/webots
ros2 launch cube_relay relay.launch.py
```

The default launch runs all four jobs. In another Jazzy terminal, echo `/cube_relay/robot1/status` and `/cube_relay/robot2/status` to follow the handoffs. When both controllers report `RELAY robot_1 PASS` and `RELAY robot_2 PASS`, the sequence is finished. Stop the launch with Ctrl+C. Close and relaunch Webots for a fresh run with both controllers and the scene reset together. After editing tiles, rebuild to refresh the installed world or pass the edited file as `world:=/absolute/path/to/edited.wbt`. [ROS setup](ROS_SETUP.md) · [Verification record](CHECKPOINTS.md)

Run `ros2 launch cube_relay relay.launch.py stage:=bonus observe:=true` for the two-cube challenge. The first two cubes travel side by side on each youBot’s built-in rear plate. At each edge of the existing raised platform, the donor sets the cubes down individually at two separate positions and clears the area. The receiver loads both before moving. Jobs 3 and 4 use the regular relay. To compare the one-on-plate and one-in-gripper mode, add `cargo:=split`. [Complete project guide](PROJECT_GUIDE.md)

## Change the colors with the panel

Add `panel:=true` to choose the colors before the robots start. After pulling this change, rebuild the package first.

```bash
ros2 launch cube_relay relay.launch.py panel:=true
```

Webots loads the world, pauses it, and opens the panel in your default web browser. The panel sets the eight tiles and the cube color at each pickup station. Choose a speed and click **Start robots**. The Play button in Webots also starts them. Pickup tiles and cubes each use every color once, so choosing a color that is already used swaps the two.

The panel works with every stage, such as `panel:=true stage:=bonus observe:=true`. It ignores the `mode` argument. The colors lock once the robots start, because Robot 1 reads the board once. Relaunch to use another board. The panel edits a temporary copy of the world, so `worlds/cube_relay.wbt` never changes.

If the browser tab was closed, right-click the `relay_panel` robot in the Scene Tree and choose **Show Robot Window**.

## Reproduce the tests

Run `python3 tests/check_webots.py native` from the project directory with Jazzy sourced to verify the local Webots controller in regular and bonus modes.

Run these commands from the project directory after building the package.

```bash
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash
python3 -m unittest discover -s tests -p 'test_*.py' -v
python3 tests/check_webots.py relay
```

The relay check runs three copies of the original board by default, a reordered board, a board assigning all four cubes to the same zone, a board with an unreadable tile, and the color variations below. For repeated destination colors, the robots use distinct drop positions inside the selected zone. The test observer tracks the pickups, both handoff pads, the final drop positions, empty crossings, and both ROS topics.

Run `python3 tests/check_webots.py colors` for the color variations alone. One run changes all eight tiles. Another changes the board and swaps the four colors among the cubes at their marked stations. The check also expects both robots to stop for a duplicate pickup tile or a missing requested cube color. The script edits temporary copies of the world. [Expected deliveries and results](CHECKPOINTS.md)

Run `python3 tests/check_webots.py bonus` to test both carrying modes on the original board and the two-on-plate mode on a changed board. The observer tracks each cube relative to the loaded robot, checks both platform exchanges, and verifies all four deliveries and five empty crossings.

Use `stage:=devices` to inspect device bindings. Echo `/cube_relay/robot_1/devices` and `/cube_relay/robot_2/devices` to check that each reports four wheel readings, five arm readings, and two finger readings.

For the base test, run `ros2 launch cube_relay relay.launch.py stage:=motion mode:=fast gui:=false` in the same sourced environment. Both robots drive forward, strafe, turn, and return to their starting pose. The wheels stop at each target and the test checks the settled position and heading. The controller reads the on-board simulated GPS and inertial unit and applies a small proportional correction to the four wheel speeds. A passing run logs `MOTION robot_1 PASS` and `MOTION robot_2 PASS`. Stop the launch with Ctrl+C.

For the arm test, use `stage:=arm`. Robot 1 picks up the yellow cube, carries it in the jaws, and sets it on the near mark. The arm works through a hover, grasp, lift, and carry sequence using joint and finger position feedback. A separate test observer checks that the physical cube lifted and came to rest on the platform. Expect both `ARM robot_1 PASS` and `ARM_OBSERVER PASS`.

For the color test, run `python3 tests/check_webots.py vision` from the project root after sourcing `ros_ws/install/setup.bash`. Robot 1 moves along the board in order, reads the RGB pixels at each tile center, and pairs the first four readings with the last four. It checks the actual cube color at each station. The test runs the original board and a temporary copy with the first two tiles swapped.

Use `stage:=one` to watch the controllers handle the first job. Each robot advances a simple state variable using local feedback and the current peer phase. After placing a cube on either handoff mark, the donor raises its arm and backs away before advertising that the other robot can enter. `python3 -m unittest discover -s tests -p 'test_*.py'` checks state guards from the sourced project environment.

Run `python3 tests/check_webots.py one` from the project root for an independent check. The observer reads Webots ground truth and subscribes to the two ROS topics. It verifies that the yellow cube came to rest on both handoff marks and in the blue zone, Robot 1 crossed empty, and both controllers reached their completion states. The observer has no control over either robot.

## Assignment checklist

The [assignment PDF](../2026_2027_مشروع_مقرر_الروبوتية_عملي_مخبر_1.pdf) is the source for the following requirements.

| PDF section | Requirement |
| --- | --- |
| I, pages 1–2 | Divide an arena into two equal floor halves with a visible line. Center a raised square platform on the divider, with half the platform on each side and a gap to each of the left and right walls. Both platform dimensions must be at least three times the robot width. The diagram illustrates the arrangement and leaves the exact layout open. |
| I, pages 1–2 | Put one movable cube of each color in Half 1. The four colors are yellow, red, green, and blue. Put eight separate colored tiles on the floor of Half 1. Their order must be editable during the interview, so give each tile an editable world object or appearance. |
| I, page 2 | Put four fixed destination zones in Half 2, one for each color. The zones may be painted onto the floor. Robot 1 starts in Half 1 and Robot 2 starts on the platform. Built-in, external, and custom robot models are all eligible with equal preference. Black navigation guide lines are optional. |
| II, pages 2–3 | Robot 1 reads the tile sequence first. The first four positions determine cube pickup order. Positions 5–8 determine the destination for each corresponding cube. Robot 1 hands each cube to Robot 2 on the near side, crosses empty, retrieves the cube from Robot 2 on the far side, and places it in its assigned zone. Robot 1 returns empty between deliveries. Complete all four cubes. |
| III, page 3 | Use Webots connected to ROS and write the project in Python. The ROS distribution is open. |
| IV, pages 3–4 | Two compensatory challenges are available. Carry and receive at least two consecutive cubes together on at least one transfer, following the matrix order, and use ROS communication between the robots. The batching challenge requires the cubes to travel together through the relay. |

For the PDF example, the pickup sequence is **yellow, green, red, blue** and the destination sequence is **blue, green, yellow, red**. Read the mapping as follows.

| Delivery | Cube | Destination zone |
| --- | --- | --- |
| 1 | Yellow | Blue |
| 2 | Green | Green |
| 3 | Red | Yellow |
| 4 | Blue | Red |

The roadmap uses this positional mapping. Confirm the grading table’s wording about placement by color, which is less explicit than the worked example. Also confirm the acceptable handoff method and the intended meaning of crossing the divider while carrying a cube. [Open decisions](RISKS.md)

## Grading evidence

| Grading item from page 4 | Points | Evidence to capture |
| --- | ---: | --- |
| Required arena | 1 | Arena image and a geometry check, including an edit to the tile order |
| ROS connected to Webots | 2 | Two robot instances in Webots and a live ROS observation tied to simulator activity |
| Robot 1 picks up a cube | 0.5 per cube, 2 total | Video of the lift and cube retention |
| Robot 1 picks the cube requested by the tile sequence | 0.5 per cube, 2 total | Scanned sequence and pickup event log |
| Cube reaches the raised area | 0.5 per cube, 2 total | Visible near-side transfer using the agreed handoff method |
| Far-side receipt | 0.5 per cube, 2 total | Video of Robot 2 returning the cube to Robot 1 as described in the worked example |
| Cube is placed in a colored zone | 0.5 per cube, 2 total | Video or final view of release and stable placement |
| Cube is placed in the correct zone | 0.5 per cube, 2 total | Match each stable cube to its indexed destination tile |
| At least one two-cube transfer and joint receipt | 2 compensatory | A continuous clip showing the consecutive cubes traveling together and being received together |
| Robot-to-robot ROS communication | 3 compensatory | Topic, service, or action evidence tied to real coordination. The plan uses status topics. |

The rubric totals **15 base points + 5 compensatory points**. The default run uses ROS coordination. The separate bonus run demonstrates the two-cube challenge. [Verification record](CHECKPOINTS.md)

## Coursework and submission

- A team has four or five students. The written assignment calls for a fresh project and original controller work and includes restrictions on ready-made projects, controller code, and AI use. The team reports that its TA permits AI assistance provided everyone fully understands what they build and how it works. Keep the student project original and review each phase together so everyone can explain its behavior and evidence.
- Submit the project file, a video showing the robots carrying out the task, and an arena image. Check that the Drive folder opens with the intended permissions. The submission cutoff is **Friday, 1 January 2027** and appears as `12 مساءً` in the PDF. Verify the exact time in the course channel or form. [Submission form linked on PDF page 5](https://forms.gle/4PYbvu5KouMQa4Ct7)
- Interviews take place on **Sunday, 3 January 2027**. They are individual, and grades can differ based on each student’s understanding and execution. The PDF allows small changes after form submission and requires a submitted form for the group to be interviewed.
- The PDF text layer contains a white-on-white code-comment instruction on pages 3–4. It is absent from the rendered pages and awaits verification against the instructor’s copy.

## How to use this directory

| File | Contents |
| --- | --- |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Lab findings, robot comparison, and component responsibilities |
| [IMPLEMENTATION_PLAN.md](IMPLEMENTATION_PLAN.md) | Nine phases with prerequisites, deliverables, and verification |
| [STATE_MACHINE.md](STATE_MACHINE.md) | Robot states, handoff evidence, ROS coordination, and recovery |
| [AGENTS.md](AGENTS.md) | Source material, current progress, and the team’s phase-by-phase review instructions |
| [RISKS.md](RISKS.md) | Confirmations and experiments needed to settle technical decisions |
| [ROS_SETUP.md](ROS_SETUP.md) | TA guide analysis, manual Jazzy commands, and Phase 2 review checks |
| [PHASE_3.md](PHASE_3.md) | Arena dimensions, how to edit the board, and the review checklist |
| [CHECKPOINTS.md](CHECKPOINTS.md) | Tested milestones and measured outcomes |
| [PROJECT_GUIDE.md](PROJECT_GUIDE.md) | Full workflow, file and function reference, setup, and troubleshooting |

The arena lives in `worlds/`. The Python ROS package lives in `ros_ws/src/cube_relay/`.
