# Robotic Final Project

Two single-arm KUKA youBots sort four cubes in Webots. Robot 1 reads a color board and sorts the cubes. Robot 2 carries them across the raised platform so Robot 1 can cross the center line empty. The same Python file controls both robots. ROS 2 carries their handoff messages.

## Run it

From this project folder, open the world in a terminal with ROS sourced. Use the line for your shell.

```bash
# Bash
source /opt/ros/jazzy/setup.bash
webots --mode=pause worlds/robotic_final_project.wbt
```

```zsh
# Zsh
source /opt/ros/jazzy/setup.zsh
webots --mode=pause worlds/robotic_final_project.wbt
```

Press **Play**. The world already assigns `cube_relay_controller` to both youBots. If you edit the world, keep their names as `robot_1` and `robot_2`. Webots starts the controller from `controllers/`, and Python imports `rclpy` directly from Jazzy.

Select the mode in the **Scene Tree** by giving both robots the same `controllerArgs`. Save and reset the simulation before playing again.

| Arguments | What runs |
| --- | --- |
| Empty or `relay` | Four deliveries, one cube per trip |
| `bonus` | First two cubes together on the built-in rear plate, then two individual deliveries |
| `bonus` followed by `split` | First two together with one on the plate and one in the original gripper |
| `one` | First delivery only |

The Webots Console shows `BOARD`, the robot states, and a `DELIVERED` line for each cube. Both robots print `PASS` when their mission finishes. For a fresh run, reset the world so the robots, arm positions, and cubes all return to their starting positions.

### See the ROS messages

While Webots is playing, open a second terminal and source Jazzy with the same shell-specific command used above. Then run these commands.

```bash
ros2 node list
ros2 topic echo /cube_relay/robot1/status
# Stop the first echo with Ctrl+C, then watch Robot 2.
ros2 topic echo /cube_relay/robot2/status
```

The two status topics carry JSON inside `std_msgs/msg/String`. Each message includes the run ID, delivery index, color, and phase. A phase such as `accepted` tells Robot 1 that Robot 2 has picked up the cube. Bonus handoff phases start with `pair_` and use index 2. Device counts are available at `/cube_relay/robot_1/devices` and `/cube_relay/robot_2/devices`.

## How the mission works

1. **Read the board.** Robot 1 drives along the eight floor tiles from left to right. Its camera reads the center of each tile. Tiles 1–4 give the order of the four pickups. Tiles 5–8 give their corresponding destinations. The default pairs are yellow → blue, green → green, red → yellow, and blue → red.
2. **Find the cube.** Robot 1 checks the usual station for the requested color first. If the camera cannot see that color there, it checks the other unused stations. The camera estimates the cube center near the station, and the arm uses that position to pick it up.
3. **Offer the load.** Robot 1 places the cube at the near edge of the platform and backs away. It publishes `offered`. Robot 2 uses its camera and gripper to take the cube, then publishes `accepted`.
4. **Cross and receive.** Robot 1 goes around the south side of the platform with an empty gripper and plate. Robot 2 moves to the far edge. When Robot 1 reports its arrival, Robot 2 puts the cube down, backs away, and sends `presented`. Robot 1 picks it up and sends `received`.
5. **Deliver and repeat.** Robot 1 places the cube in the selected zone. When several cubes share a destination color, the controller uses different positions inside that zone. Robot 1 returns empty for the next pickup. Robot 2 resets on the platform and reports `ready`.
6. **Bonus trip.** The first two pickups use the stock rear plate and gripper. Each robot loads both cubes before traveling, and each handoff uses two separate spots on the existing platform. Robot 1 delivers those cubes in board order. The shared mission states handle the last two deliveries one at a time.

GPS and the inertial unit guide the base to the known waypoints. The arm uses joint and finger sensors to decide when each move is complete. A failed board reading, missed cube, lost grasp, or missing peer message stops the run and reports a fault. The state machine advances once per Webots tick, so both robots can receive ROS messages while they move.

To try other colors, edit **Shape → appearance → baseColor** under `TILE_01` through `TILE_08` in the Scene Tree. Keep all four colors represented once in the first four tiles. Destinations can repeat. You can also swap colors on the four pickup cubes while keeping one cube of each color at the four stations. Save and reset before playing.

| Palette color | RGB |
| --- | --- |
| Yellow | `0.92 0.66 0.045` |
| Green | `0.10 0.46 0.24` |
| Red | `0.76 0.085 0.075` |
| Blue | `0.075 0.31 0.73` |

## Where to read the code

| File | Purpose |
| --- | --- |
| `worlds/robotic_final_project.wbt` | Arena, robot names and devices, editable tiles, cubes, and zones |
| `controllers/cube_relay_controller/cube_relay_controller.py` | The single mission controller for both youBots |
| `tests/check_project.py` | Reproducible simulation checks with a test-only Webots Supervisor |
| `.gitignore` | Keeps generated Webots view settings and Python caches out of Git |

The controller uses the familiar `Robot` class and `while robot.step(...)` loop from the labs. The file groups the code by task so you can read one part at a time. In the function names below, `now` means simulation time in seconds, `index` counts pickups from 1, and `slot` counts the two plate positions from 0.

### Base and arena

- **`YouBot`** extends Webots' `Robot`. Its `__init__()` gets the devices by name and enables the sensors. `device(name)` gets a required device, and `sensor(name)` also enables it. `pose()` returns `(x, y, z, yaw)`. `read_positions()` reads the wheels, arm joints, and fingers, and `ready()` checks that all readings are finite.
- `drive(forward, left, turn)` sets the four wheel speeds. `dock(target, speed)` makes one correction toward an `(x, y, yaw)` target and calls `stop()` when it arrives. `angle_error(target, current)` gives the shortest signed turn.
- `destination_point(jobs, index)` selects a spot in the requested zone, and `placement_route(point)` gives the approach waypoints. `pair_pad(near, slot)` selects one of the two spots at a platform edge. `facing_dock(point, heading, reach)` positions the base within arm reach.

### Arm and camera

- **`Arm`** configures the five joints and fingers in `__init__(devices)`. `downward_pose(x, y, z, cube_heading, tilt)` calculates the joint angles for a gripper target. `start(point, pick, now, heading)` prepares a floor or platform move, while `start_plate(slot, pick, now)` prepares a move to the rear plate.
- `start_moves(approach, grip, pick, now, plate_move)` builds the approach, grip or release, and retreat. `command_move(now)` starts the current pose, `command_arm(target, synchronized)` checks joint limits and sends targets, and `angles_reached(target)` checks feedback. `holding()` checks the finger gap. `step(now)` advances the sequence or reports a timeout. `stop()` holds the current joint angles.
- **`Camera`** enables the camera in `__init__(devices)`. `pixel_color(image, column, row)` reads a pixel and calls `color_of(red, green, blue)` to classify it. `pixels(image)` walks the image. `tile_color()` takes a vote over the center pixels. `cube_position(color, point)` estimates the center of a matching cube near a known point.

### ROS and the mission

- **`Radio`** creates the two ROS connections in `__init__(node, role)`. `send(run, index, color, phase, now)` publishes the current status. `receive(message)` uses `read_status(raw)` to validate and save a message. `matches(run, index, phase, color)` checks if it is the message the robot is waiting for.
- **`Mission`** sets up the mode and state variables in `__init__(robot, node, stage, cargo)`. `read_board(now)` reads the eight tiles, and `jobs_from_tiles(colors)` validates their sequence and builds the job list. `start_pickup(now)` prepares the station search. `see_cube(point, next_state, now)` checks the requested color and advances when the camera finds a cube.
- `go(state, now, timeout)` sets the next state and its deadline. `drive(targets, now, speed, loaded)` follows the route and checks the grasp when carrying in the gripper. `report(phase, color)` selects the outgoing status. `report_handoff(phase)` and `peer_handoff(phase)` apply the single-cube or paired message format.
- `start_pair_pad(state, near, picking, now)` prepares a paired handoff, `step_pair_pad(now)` handles each cube at that edge, and `next_pad_slot()` moves to the next position. `start_pair_delivery(now)` sets up the first placement after joint transport.
- `step_robot_1(now)` runs the floor states. `step_robot_2(now)` runs the platform states. `step(now)` checks faults and deadlines and calls the right role. `fail(reason)` stops movement and sets a fault status. `finish()` stops the base and records success.
- **`main()`** reads `controllerArgs`, starts Webots devices and the ROS node, calls the mission once per simulation tick, and prints the outcome.

### Test code

`tests/check_project.py` has its own `main()` for choosing scenarios. `run_case(label, scene, stage, cargo, fault)` starts a fresh temporary world. `paint(scene, node, rgb)` and `paint_board(scene, colors)` edit its colors. `wait_for_result(process, log_path, expected, delivery_count)` checks the simulation logs and delivery order.

In test worlds, `observe(stage, cargo)` runs **`Observer`**. Its `__init__(robot, stage, cargo)` reads the scene and subscribes to both robot topics. `color_rgb(node, shape_index)` reads a world object's palette color, `receive(role, message)` records ROS events, and `local_position(position, origin, rotation)` measures a cube relative to its robot. `track_pair(positions, now)` checks the joint trips, and `handoff_observed(index, color)` checks each transfer. `step()` monitors the cubes, crossings, and final placement. `finish(result)` prints the verdict, and `stop()` closes the test ROS node. The observer only watches the scene.

## Setup on another computer

The verified configuration is **Ubuntu 24.04 amd64**, system Python 3.12, **Webots R2025a**, and **ROS 2 Jazzy**. Copy this project folder with its `worlds/` and `controllers/` folders together. The stock youBot model loads from the R2025a assets. [Webots R2025a download](https://github.com/cyberbotics/webots/releases/tag/R2025a) · [ROS Jazzy Ubuntu setup](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

On a fresh Ubuntu 24.04 amd64 system, install Webots and ROS Base. Run each download successfully before installing its package. [ROS repository package](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0)

```bash
sudo apt update
sudo apt install curl software-properties-common
cd /tmp
curl -fLO https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb
sudo apt install ./webots_2025a_amd64.deb

sudo add-apt-repository universe
curl -fLO https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb
sudo apt install ./ros2-apt-source_1.3.0.noble_all.deb
sudo apt update
sudo apt install ros-jazzy-ros-base
```

Open a new terminal, source the ROS setup for your shell, and run these checks.

```bash
webots --version
ros2 --help
/usr/bin/python3 -c 'import rclpy; from std_msgs.msg import String; print("ROS Python is ready")'
```

Go to the folder where you copied the project and follow **Run it** above. The only required runtime installations are Webots and ROS Base. If a Webots window is already open from a terminal without Jazzy sourced, close it before starting this project. Match the `ROS_DOMAIN_ID` in both terminals when you set it manually. [ROS shell setup](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

## Test it

From the project directory, source Jazzy and run `python3 tests/check_project.py`. Use a case name such as `colors`, `bonus`, `bonus-colors`, or `split` to run a single check. The tests use temporary scenes and a local ROS domain. They check actual cube positions and both sides of the ROS exchange.

| Checks run on Webots R2025a and ROS 2 Jazzy | Result |
| --- | --- |
| Original board, changed tiles and cube colors, and four cubes sent to one zone | All four cubes delivered in order and seven empty crossings in each run |
| Bonus with both cubes on the rear plate on the original and changed layouts | All four cubes delivered and five empty crossings in each run. Maximum observed offsets during paired travel were 10 mm and 11 mm. |
| Bonus with one cube in the gripper | All four cubes delivered and five empty crossings. Maximum observed offset during paired travel was 13 mm. |
| One-cube mode | First cube delivered and one empty crossing |
| Unreadable tile, duplicate pickup tile, and missing requested cube | Both controllers stopped with the expected fault messages in each case |

The observer received the required messages on both ROS topics in every successful run.
