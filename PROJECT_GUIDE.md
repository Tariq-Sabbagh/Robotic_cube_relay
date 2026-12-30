# Cube Relay Project Guide

## What you are building

Two single-arm KUKA youBots sort four cubes in Webots. Robot 1 reads the board and handles the pickup and destination areas. Robot 2 stays on the raised platform and transfers cargo from one edge to the other. The robots coordinate through ROS 2 Jazzy topics. Python code makes decisions one Webots update at a time.

The arena has four marked pickup stations, eight editable tiles, two platform handoff pads, and four fixed destination zones. Read the tiles from west to east. Tiles 1–4 give the pickup colors in order. Tiles 5–8 give their corresponding destinations. For example, the starting board gives **yellow → blue, green → green, red → yellow, blue → red**. Each pickup color must appear once. Destination colors can repeat.

### A full run, from start to finish

1. Open the world in Webots and press Play. Webots starts one Python controller for each robot. Each controller waits for valid readings from the robot’s wheel, arm, gripper, GPS, and heading sensors. The automated ROS launch offers another way to start the same mission.
2. Robot 1 starts a fresh ROS run. Robot 2 moves to its near observation dock and announces readiness. Robot 1 reads the eight floor tiles with its downward-facing camera.
3. Robot 1 checks the default station for the requested cube. If the camera does not find it there, it checks the remaining marked stations. It moves to the observed cube position and grips and lifts the cube.
4. In the regular relay, Robot 1 sets the cube on the near pad and backs away. Robot 2 picks it up, confirms custody, and carries it across the platform. Robot 1 uses the south corridor to cross the divider empty. The teal arrow helps viewers recognize that corridor. GPS, heading, and waypoints control navigation.
5. Robot 2 sets the cube on the far pad and clears the area. Robot 1 checks the color, retrieves the cube, and places it in its assigned zone. The program uses a different slot for each cube assigned to the same zone.
6. Robot 1 returns empty between deliveries. Robot 2 resets at its near observation dock. After the fourth placement and final clearance, the controllers finish and stop their bases.
7. In the optional bonus mode, Robot 1 loads the first two cubes side by side on its stock rear plate and carries them to the platform. It sets the cubes down at two positions on the near edge. Robot 2 picks up and loads both before moving across the platform. At the far edge, Robot 2 unloads the pair and Robot 1 picks up both before driving to the destinations. Robot 1 retrieves and delivers them in board order. Jobs 3 and 4 use the regular relay.

### How the robots communicate

```mermaid
sequenceDiagram
    participant R1 as Robot 1
    participant R2 as Robot 2
    R1->>R2: start with a new run ID
    R2->>R1: ready
    R1->>R2: offered after clearing the near pad
    R2->>R1: accepted after pickup
    Note over R1,R2: Robot 1 crosses empty while Robot 2 carries the cargo
    R1->>R2: far_dock
    R2->>R1: presented after clearing the far pad
    R1->>R2: received after pickup
    R2->>R1: ready for the next job or clear after the last
    R1->>R2: complete after final placement and clearance
```

Robot 1 publishes to `/cube_relay/robot1/status` and subscribes to `/cube_relay/robot2/status`. Robot 2 does the reverse. Both use `std_msgs/msg/String` with a JSON payload. For instance, `{"run":"0123456789abcdef0123456789abcdef","index":1,"color":"yellow","phase":"offered"}` describes the first cube of one run. Each receiver checks the run ID, job index, and expected phase. It checks color when the current state has an expected color. The current status is sent again periodically so both robots can stay in sync even when their updates occur at different times.

The bonus uses the same topics and fields. Phases `pair_offered`, `pair_accepted`, `pair_far_dock`, `pair_presented`, and `pair_received` refer to the same two-cube batch. They use index 2 and an empty color field. The next `ready` is for job 3. The separate `/cube_relay/robot_1/devices` and `/cube_relay/robot_2/devices` topics report device counts for diagnosis.

The controllers use their own sensor readings. The optional observer reads simulator ground truth and both ROS topics to verify the run. It issues no robot or cargo commands.

The stock plate’s main collision surface is 0.25 m by 0.17 m. The arm targets two cube centers 0.108 m apart near the front of that plate. To reach behind the body within the stock joint limits, it raises the gripper at the front, swings around with the wrist tilted slightly, then lowers and straightens the wrist to handle the cube. The controllers track which plate positions were loaded. The observer measures actual cube positions relative to the moving robot and checks that each pair reached both exchange areas. [R2025a youBot model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/protos/Youbot.proto)

## File structure

All paths are relative to the `cube_relay_project` directory. The Python controller modules live in `ros_ws/src/cube_relay/cube_relay/`.

| File | Purpose |
| --- | --- |
| `worlds/cube_relay.wbt` | Main Webots arena, robot names and external bindings, handoff marks, sensors, and editable colors. |
| `worlds/.cube_relay.wbproj` | Saved Webots window and view settings for the main world. |
| `controllers/cube_relay_controller/cube_relay_controller.py` | Local Webots Python controller assigned to both youBots. The robot name selects its role. |
| `ros_ws/src/cube_relay/launch/relay.launch.py` | Starts Webots with a temporary copy of the world and external bindings. Can add the test observer and the color panel. |
| `plugins/robot_windows/relay_panel/relay_panel.html` | Color panel page that Webots opens in the browser when `panel:=true` is used. |
| `ros_ws/src/cube_relay/package.xml` | ROS package metadata and runtime dependencies. |
| `ros_ws/src/cube_relay/setup.py` | Installs the Python package, launch file, resources, and world files for ROS. |
| `ros_ws/src/cube_relay/resource/cube_relay` | Empty marker that lets the ament index discover the installed package. |
| `ros_ws/src/cube_relay/resource/driver.urdf` | Tells the Webots ROS driver to load `RelayDriver` for each youBot. |
| `ros_ws/src/cube_relay/resource/observer.urdf` | Loads `TrialObserver` for the single-arm test. |
| `ros_ws/src/cube_relay/resource/relay_observer.urdf` | Loads `RelayObserver` for end-to-end runs with observation enabled. |
| `tests/check_webots.py` | Starts fresh simulations, generates temporary color variants, and checks result logs. |
| `tests/native_observer.py` | Runs the read-only observer in tests where Webots starts the local controllers. |
| `tests/test_relay.py` | `RelayGuards` unit tests for stale status, bad messages, loaded crossing, a peer timeout, and board validation. |
| `.gitignore` | Keeps Python caches and the generated `ros_ws/build`, `install`, and `log` trees out of Git. |
| `README.md` | Quick start, test commands, assignment mapping, and grading evidence. |
| `AGENTS.md` | Maintainer handoff, project constraints, source map, and progress. |
| `ARCHITECTURE.md` | Prior lab review, youBot feasibility, and responsibilities. |
| `IMPLEMENTATION_PLAN.md` | Engineering roadmap from robot choice through verification. |
| `PHASE_3.md` | Arena coordinates, materials, camera view, and board editing. |
| `ROS_SETUP.md` | ROS background, TA exercise, and setup verification. |
| `STATE_MACHINE.md` | Relay responsibilities, transitions, and fault rules. |
| `RISKS.md` | Course decisions and technical limits that need attention. |
| `CHECKPOINTS.md` | Verified stages, simulation cases, and reproduction commands. |
| `PROJECT_GUIDE.md` | This self-contained technical and setup guide. |

## Python classes and important functions

Parameters named `now` use Webots simulation seconds. A pose target is `(x, y, yaw)`, a pick or place target is `(x, y, z)`, distances are meters, and angles are radians. Constructors receive the current Webots devices and, where needed, a ROS node.

| Module | What to know |
| --- | --- |
| `__init__.py` | Package initializer. Python uses it to recognize the module directory. |
| `arena.py` | Shared board, station, dock, pad, and zone coordinates. `destination_point(jobs, index)` calculates the numbered drop slot for a job, counting earlier jobs with the same destination. `placement_route(point)` picks an approach route above or below the two rows of zones. |
| `devices.py` | `YouBotDevices(robot)` looks up the stock motors and enables sensors by name. `device(name)` looks up a named device and raises an error if it is missing. `sensor(name)` also enables sampling. `pose()` returns `(x, y, z, yaw)` from GPS and the inertial unit. `drive(forward, left, turn)` converts body-relative speeds into four wheel commands. `dock(target, speed)` makes one proportional correction and returns true when inside the position and heading tolerances. `stop()` zeros wheel velocities. `read_positions()` reads wheels, arm joints, and fingers. `ready()` checks that those readings and the pose are finite. `angle_error(target, current)` wraps an angle difference to its shortest signed turn. |
| `vision.py` | `color_of(red, green, blue)` classifies a camera pixel using brightness and channel ratios. `jobs_from_tiles(colors)` validates the eight readings and pairs the two groups of four. `Vision(devices)` enables the camera. `pixel_color(image, column, row)` reads one BGRA pixel. `pixels(image)` yields classified pixels. `tile_color()` votes over the frame’s center patch. `cube_position(color, point)` projects pixels of the requested color to world coordinates near the expected position and returns their centroid or `None`. `TileReader(devices, vision)` owns the ordered tile readings. Its `step(now)` docks, waits for the camera, reads the next tile, and enforces a read deadline. |
| `arm.py` | `downward_pose(x, y, z, cube_heading, tilt)` calculates the five arm angles for a local grip. A small optional wrist tilt makes the high plate approach reachable. `Arm(devices)` configures joint speeds and finger force. `start(point, pick, now, heading)` creates a pick or place sequence. `command_move(now)` sends the next arm and gripper targets. `command_arm(target, synchronized)` checks limits and can scale joint speeds so they reach their targets together. `start_plate(slot, pick, now)` uses the original arm to load or recover one cube at a rear plate position. The arm rises, turns over the plate, lowers at the slot, then returns to the front. `angles_reached(target)` checks measured angles. `holding()` tests the commanded grasp and measured finger gap. `step(now)` waits for a motion to settle or reports a timeout. `stop()` holds joint positions without opening the jaws. |
| `status.py` | `read_status(raw)` validates a JSON status string. `RelayStatus(node, role)` connects the two ROS endpoints for one robot. `receive(message)` updates the last valid incoming status. `matches(run, index, phase, color)` checks the fields required by the current state. The optional color defaults to any valid value. `send(run, index, color, phase, now)` publishes a changed status immediately and repeats it on a timer. |
| `relay.py` | `Relay(devices, node, role, total)` owns the regular task, timers, current job, arm, camera, and ROS state. `step(now)` sends status, checks faults and deadlines, and invokes `robot_one(now)` or `robot_two(now)`. Their explicit branches run the floor-side or platform-side states. `go(state, now, timeout)` enters a state and sets its deadline. `report(phase, color)` selects the outgoing status. `drive(targets, now, speed, loaded)` follows one waypoint at a time, waits after docking, and checks grip for loaded segments. `find_cube(point, now, next_state)` advances on a successful camera observation. `start_pickup_search(now)` queues the unused stations with the usual station first. `station_route(x)` provides the camera viewing waypoint for a station. `fail(reason)` stops the base and arm and publishes a fault. `pass_run()` stops and records completion. |
| `bonus.py` | `BonusRelay(devices, node, role, cargo)` adds the pair states and reuses the regular pickup search and jobs 3–4. `pair_pad(near, slot)` locates one of the two cube positions on the existing platform. `facing_dock(point, heading, reach)` places the base within arm reach. `start_pad(near, pick, state, now)` prepares a two-cube exchange, `step_pad(now)` runs its per-cube camera and arm steps, and `next_pad_slot()` advances after a verified arm operation. `after_floor_pick(now)` starts the next pickup or the near exchange. `start_pair_delivery(now)` begins ordered placement on the east floor. `robot_one(now)` and `robot_two(now)` advance the floor and platform states. |
| `driver.py` | `RelayDriver.start(robot, stage, cargo)` creates the devices and ROS node and selects the task. The local controller calls it directly. The external driver calls it through `init(webots_node, properties)`. `step()` checks devices, services ROS callbacks, and advances the task. `stop()` destroys the ROS node. |
| `motion_trial.py` | `MotionTrial(devices).step(now)` tests forwarding, strafing, turning, stopping, and returning to the starting pose on each surface. |
| `arm_trial.py` | `ArmTrial(devices).step(now)` picks the yellow cube, carries and releases it on the near pad, then clears the pad. |
| `vision_trial.py` | `VisionTrial(devices).step(now)` reads eight tiles and verifies all four visible cube colors at their original stations. This calibration trial expects the original pickup-station colors. |
| `observer.py` | `TrialObserver.init(webots_node, properties)` finds the yellow cube. Its `step()` measures the lift and stable release, and `stop()` is a no-op. `RelayObserver.init(webots_node, properties)` finds the cubes, board, zones, and both robots. `color_rgb(node, shape_index)` reads a shape’s ground-truth color. `receive(role, message)` records ROS phases. `local_position(position, origin, rotation)` converts a cube center into robot coordinates. `track_pair(positions, now)` checks the three paired travel legs and both settled exchanges. `handoff_observed(index, color)` checks the physical handoff and required topics for a job. `step()` checks pickup order, handoffs, crossings, and final positions. `finish(result)` prints a single verdict, and `stop()` destroys the observer’s ROS node. |
| `panel.py` | `PanelController` pauses Webots, applies the colors chosen on the panel page to the tiles and cubes, and starts the simulation. `send_board()` reports the current colors, `set_colors(fields, colors)` changes them, `start(speed)` resumes Webots, and `run()` reads page messages. It issues no robot commands. |

In `relay.launch.py`, `generate_launch_description()` declares launch arguments, then `start_world(context)` uses their values to construct and start the simulation processes. In `tests/check_webots.py`, `run_stage(stage, expected, world, observe, expect_fault, cargo)` starts the external ROS launch, and `check_native()` checks the regular and bonus worlds using local controllers. `test_environment()` configures the test ROS domain. `check_run(command, expected, env, stage, expect_fault)` monitors log output and shuts down each simulation. `paint(source, node, rgb)` edits a color in a temporary world, `paint_board(source, pickups, destinations)` fills the eight tiles, and `reorder_tiles(source)` swaps the first two tiles. `check_color_variations()` tests color edits, `check_bonus()` tests paired transport, and `main()` selects a suite. The unit test class uses `setUp()` for fake devices and `peer(run, index, color, phase)` for controlled ROS messages. The `main()` in `tests/native_observer.py` steps the same test observer from Webots.

## Setup on a second computer

The tested combination is Ubuntu 24.04 on amd64, system Python 3.12, ROS 2 Jazzy, Webots R2025a, and `webots_ros2_driver` in the 2025.0.0 release series. Use a UTF-8 locale and an Internet connection for installation and the first download of the youBot model. The runtime and build commands below are the ones used for local verification. The installation commands are for a fresh Ubuntu machine. [Webots R2025a release](https://github.com/cyberbotics/webots/releases/tag/R2025a) · [Jazzy Ubuntu installation](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/Ubuntu-Install-Debs.rst) · [Matching ROS driver release](https://github.com/cyberbotics/webots_ros2/releases/tag/2025.0.0)

The examples use Bash. If `ps -p $$ -o comm=` shows `zsh`, use `source /opt/ros/jazzy/setup.zsh` in every terminal. When sourcing the built workspace, use `source ros_ws/install/setup.zsh` from the project root or `source install/setup.zsh` from `ros_ws`.

### 1. Check Ubuntu and install Webots

Copy the complete project directory to the new machine, including `worlds`, `ros_ws/src`, and `tests`. You can omit generated build directories. The remaining steps use `~/cube_relay_project` as the copy location. Use your actual path if it differs.

```bash
lsb_release -ds
dpkg --print-architecture
locale charmap
/usr/bin/python3 --version
sudo apt update
sudo apt install curl software-properties-common
cd /tmp
curl -fLO https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb
sudo apt install ./webots_2025a_amd64.deb
cat /usr/local/webots/resources/version.txt
```

Expect Ubuntu 24.04, `amd64`, `UTF-8`, Python 3.12, and the version text `R2025a`. The tested native installation sits at `/usr/local/webots`. If you install the same native version elsewhere, use its installation root for `ROS2_WEBOTS_HOME`. [Cyberbotics installation instructions](https://cyberbotics.com/doc/guide/installation-procedure) · [R2025a package](https://github.com/cyberbotics/webots/releases/tag/R2025a)

If `locale charmap` gives a different encoding, enable a UTF-8 locale before installing ROS. [Jazzy locale setup](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/_Ubuntu-Set-Locale.rst)

```bash
sudo apt install locales
sudo locale-gen en_US.UTF-8
export LANG=en_US.UTF-8
locale charmap
```

### 2. Install ROS

If the computer already has working Jazzy APT sources, continue at the `sudo apt update` after the source installation. The published `noble` source package configures the ROS package repository for Ubuntu 24.04. [ROS APT source release used in setup](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0)

```bash
sudo add-apt-repository universe
curl -fL -o /tmp/ros2-apt-source_1.3.0.noble_all.deb \
  https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb
sudo apt install /tmp/ros2-apt-source_1.3.0.noble_all.deb
sudo apt update
apt-cache policy ros-jazzy-ros-base
sudo apt install ros-jazzy-ros-base
source /opt/ros/jazzy/setup.bash
printenv ROS_DISTRO
/usr/bin/python3 -c 'import rclpy; from std_msgs.msg import String; print(String())'
```

Check for `jazzy` and a successful Python import. Use the system Python supplied with Ubuntu. This setup is enough to run the local controller.

### 3. Open the world and check the robot bindings

Close any open Webots windows, then start Webots from a Jazzy terminal so the Python controllers inherit the ROS environment.

```bash
cd ~/cube_relay_project
source /opt/ros/jazzy/setup.bash
/usr/local/webots/webots --mode=pause worlds/cube_relay.wbt
```

The world already contains both assignments. In the Scene Tree, expand `ROBOT_1` and `ROBOT_2`. Their `name` fields should be `robot_1` and `robot_2`, and both `controller` fields should be `cube_relay_controller`. If needed, select `cube_relay_controller` in the `controller` field. Keep `numberOfArms` at `1` and preserve `base_gps`, `base_imu`, and `color_camera` in each youBot’s `bodySlot`. Press Play. The Webots Console prints `BOARD`, the state transitions, the four `DELIVERED` lines, and `RELAY ... PASS` for both robots. [Webots controller programming](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/docs/guide/controller-programming.md)

The controller file uses `Robot()` and `while robot.step(timestep) != -1`, like the previous labs. Inside that loop it calls the shared driver, which reads the devices and advances the task. The two controller processes communicate using `rclpy` and the existing ROS topics. The controller’s `main()` reads the stage and cargo choice from Webots’ `controllerArgs`. Leave both argument lists empty for the regular relay, add one string entry `bonus` for each robot to run the two-cube mode, or add a second entry `split` to compare the carrying approaches. Save and reset the simulation after changing arguments so both robots start from a fresh scene.

To change the board, expand `TILE_BOARD` and each desired `TILE_01` through `TILE_08` node. Edit **Shape → appearance → baseColor** and save an edited world under a new filename. Use the four RGB values in this table for the tiles or to swap the colors of cubes. Take one of each pickup color and keep one cube of each color on the marked stations.

| Color | Webots baseColor |
| --- | --- |
| Yellow | `0.92 0.66 0.045` |
| Red | `0.76 0.085 0.075` |
| Green | `0.10 0.46 0.24` |
| Blue | `0.075 0.31 0.73` |

For a first edit, set tile 5 to red and restart from the edited world. Predict `DELIVERED 1 yellow -> red` from the two tile positions, then check the result in the terminal. With the rest of the starting board, the fourth cube also goes to red and uses a different slot.

### 4. Observe ROS from a second terminal

With Webots playing, open a second terminal and run these commands. The controllers create their ROS nodes when they start.

```bash
source /opt/ros/jazzy/setup.bash
ros2 node list
ros2 topic info /cube_relay/robot1/status --verbose
ros2 topic echo /cube_relay/robot1/status
# Stop echo with Ctrl+C, then check Robot 2.
ros2 topic echo /cube_relay/robot2/status
```

### 5. Use the external ROS launch when needed

Install the development tools and matching R2025a driver for the automated launch workflow. The launch creates a temporary world with external bindings and connects one driver to each youBot. [Webots ROS driver release](https://github.com/cyberbotics/webots_ros2/releases/tag/2025.0.0)

```bash
sudo apt install ros-dev-tools ros-jazzy-webots-ros2-driver
cd ~/cube_relay_project/ros_ws
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix webots_ros2_driver
dpkg-query -W ros-jazzy-webots-ros2-driver
colcon build --packages-select cube_relay
source install/setup.bash
ros2 pkg prefix cube_relay
export ROS2_WEBOTS_HOME=/usr/local/webots
ros2 launch cube_relay relay.launch.py
```

The last command opens Webots and starts the regular relay. The terminal prints `BOARD`, named states, four `DELIVERED` lines, and `RELAY robot_1 PASS 4 cube(s)` and `RELAY robot_2 PASS 4 cube(s)`. Stop the launch with Ctrl+C and relaunch between runs to reset both controllers and the world together. To run the bonus, replace the last command with this one.

```bash
ros2 launch cube_relay relay.launch.py stage:=bonus observe:=true
```

The default `cargo:=plate` carries both cubes on the rear plate. Add `cargo:=split` to keep cube 1 on the plate and cube 2 in the gripper during paired travel. In split mode, Robot 1 moves the second cube to the second plate position on the east side before delivering cube 1.

Expect `BONUS robot_1 PASS 4 cube(s)`, `BONUS robot_2 PASS 4 cube(s)`, and the observer line containing `pair carried and received together` along with the carrying mode and the maximum position error. Realtime mode can take several minutes. For a faster check without a window, add `gui:=false mode:=fast`. To use an edited scene, add a quoted argument such as `world:="$PWD/../worlds/my_board.wbt"` when your current directory is `ros_ws`. The `world` argument reads a file directly. Rebuild after source changes if launching the default installed copy.

### 6. Reproduce the tests

Stop other project launches first. Use the sourced workspace from the project root. The automated checks use temporary scenes and an isolated local ROS test domain.

```bash
cd ~/cube_relay_project
source /opt/ros/jazzy/setup.bash
python3 tests/check_webots.py native
source ros_ws/install/setup.bash
export ROS2_WEBOTS_HOME=/usr/local/webots
python3 -m unittest discover -s tests -p 'test_*.py' -v
python3 tests/check_webots.py motion
python3 tests/check_webots.py arm
python3 tests/check_webots.py vision
python3 tests/check_webots.py one
python3 tests/check_webots.py relay
python3 tests/check_webots.py bonus
```

`colors` runs only the extra regular-relay color cases. `relay --repeat 1` reduces the number of original-board repetitions while retaining every variant. The regular observer checks seven empty crossings and four individual deliveries. In the bonus, it checks five crossings, both cubes staying in their assigned load positions through three loaded travel legs and settling at the two existing platform edges, four correctly placed cubes, and both ROS topics. A fault test is successful when both controllers report its expected fault. [Verified runs](CHECKPOINTS.md)

## Troubleshooting

| Symptom | Check and fix |
| --- | --- |
| The setup script looks for `setup.sh` in the project, then `ros2` is missing | In Zsh, source `/opt/ros/jazzy/setup.zsh` and run `command -v ros2`. Then start Webots again from that terminal so its controllers inherit the ROS environment. |
| `ros2: command not found` or `No module named rclpy` | Source `/opt/ros/jazzy/setup.bash` in Bash or `/opt/ros/jazzy/setup.zsh` in Zsh. Use the Ubuntu Python 3.12 interpreter. Leave any prior Conda or lab virtual environment, then retry the import. |
| `Package 'cube_relay' not found` | Build from `ros_ws` after sourcing Jazzy. Source `ros_ws/install/setup.bash` or `ros_ws/install/setup.zsh` from the project root and check with `ros2 pkg prefix cube_relay`. |
| APT shows no Jazzy package candidate | Verify Noble, Universe, and the ROS repository source package. Check that the Ubuntu sources include `noble-updates` and `noble-backports`, then rerun `sudo apt update`. Follow the Jazzy source instructions if a pinned repository asset becomes unavailable. |
| Wrong Webots starts or Webots is missing | Set `ROS2_WEBOTS_HOME` to the R2025a root. Verify `resources/version.txt` there. Keep the driver in the R2025a-compatible release series. |
| Webots cannot load `Youbot` | The world references the R2025a model on GitHub. Check network access and the simulator’s asset-download messages. Wait for the model to load before checking the controller connections. |
| Webots cannot load `cube_relay_controller` or finds a missing device | Open the world inside `cube_relay_project/worlds`, keep the adjacent `controllers` folder, check both exact robot names, and restore the original sensor names. Start Webots from the sourced Jazzy terminal. |
| The automated ROS launch is waiting for an external controller | Check both robot names and whether another simulator is using port 1234. Use `port:=1235` to select a different port. |
| Topics are empty | Source Jazzy in both terminals, use the exact topic paths, and match `ROS_DOMAIN_ID` and discovery settings across terminals. Check `ros2 node list` and `ros2 topic info`. The automated tests use domain 73 with local discovery. |
| `could not read tile N` or `expected each pickup color once` | Check tile N’s RGB values and the eight positions. First four must be a permutation of yellow, red, green, and blue. Save the edit and restart both robots from the initial world. |
| `could not find COLOR at a pickup station` | Check that there is one cube of each palette color at the four marked stations. Restore the camera and cube poses if changed. Run the appropriate regular color or bonus test again. |
| An arm, plate pickup, or peer step times out | Identify the first robot and state that reported `FAIL`. Check that both youBots have their stock single-arm geometry and that the platform and cubes have their original dimensions. Restart the complete simulation to recover a known cargo position. The second robot’s peer fault is a response to the first fault. |
| Colors or controllers look unchanged after editing | In Webots, save and reset the simulation. For the automated ROS launch, rebuild the installed package or pass the full edited world path to `world:=`. |
| GUI will not open | Test locally in an Ubuntu desktop session, or use `gui:=false mode:=fast` to verify the controller without the GUI. |

The demonstrated design uses simulated pose sensors and sets cubes onto the existing platform between grippers. Course acceptance of the handoff and sensing method is a separate review decision. [Recorded course decisions](RISKS.md)
