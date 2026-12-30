# Build checkpoints

A checked box means the listed behavior passed. Use the commit description or the [run instructions](README.md) to reproduce it. The optional two-cube challenge follows the single-cube baseline.

- [x] Phase 1. Review the stock single-arm youBot, its device model, and the proposed one-cube transfer. Reach and grasp are treated as separate physical tests below.
- [x] Phase 2. Install and exercise ROS 2 Jazzy. The team reported passing the CLI and Python exercise, and the workspace has the Jazzy packages and Webots driver installed.
- [x] Phase 3. Create and load the original arena. The paused render verified both robots, all cubes, eight editable tile nodes, four zones, both handoff marks, and the crossing guide.
- [x] Phase 4. Launch both youBots through ROS and verify all stock motor and position sensor bindings. Both ROS device topics reported four wheel sensors, five arm sensors, and two finger sensors after receiving finite values from Webots.
- [x] Phase 5a. Verify base movement, turning, docking, and stopping in Webots. Both robots passed the four-dock trial, with worst settled errors of 0.008 m and 0.020 rad on the floor and platform.
- [x] Phase 5b. Verify physical grasp, lift, carry, and release from floor to platform. The test observer measured a 0.191 m peak cube height and a stable release within 11 mm of the near mark. Platform pickup and far-side return are exercised in Phase 8.
- [x] Phase 6. Read the editable RGB board, pair the four jobs, and verify all four pickup colors. The original board produced yellow→blue, green→green, red→yellow, blue→red. Swapping its first two tiles changed the first jobs to green→blue and yellow→green.
- [x] Phase 7. Implement both state sequences and verify their guards. Five unit tests passed, including stale and malformed messages, a loaded crossing request, and peer timeout. Both controllers completed the one-cube state sequence in Webots.
- [x] Phase 8. Transfer one cube across the platform using ROS status messages in both directions. A test observer saw the cube settle on each platform mark and in the blue zone, recorded one empty crossing, and received the expected messages on both topics.
- [x] Phase 9. Verify the full four-cube relay and fault handling. The independent Webots observer passed three original-board runs, the reordered board, and a board assigning all four cubes to blue. It confirmed both handoff pads, all four placements, seven empty divider crossings per run, and both ROS status topics. With an unreadable first tile, Robot 1 stopped and Robot 2 stopped after receiving its fault.
- [x] Color variations. Verify a fully changed board, a changed board with all four cubes recolored, and the two invalid color setups below.
- [x] Optional bonus. Carry the first two cubes together using the stock youBots, reload both at each platform exchange, then finish all four deliveries in order.
- [x] Local Webots controller. Webots started both controller processes from the world with only Jazzy sourced. The observer verified all four placements, both ROS topics, and seven empty crossings for the regular relay or five for the two-cube bonus.

The Phase 9 build also passed all five controller unit tests and the motion, grasp, vision, and single-cube Webots regression checks. Build and source the workspace as described in the [README](README.md), then run `python3 tests/check_webots.py relay` from the project root to reproduce the relay scenarios.

## Additional color trials

`python3 tests/check_webots.py colors` runs the following Webots and ROS 2 trials in temporary worlds. The color pairs below list the observed deliveries in order.

| Trial | Verified result |
| --- | --- |
| Change every board tile | Blue → yellow, red → blue, yellow → red, green → green |
| Recolor all four cubes at their stations and change the board | Red → red, blue → yellow, green → green, yellow → blue |
| Repeat yellow among the first four tiles | Robot 1 rejected the board before pickup, and Robot 2 stopped after receiving its fault. |
| Paint the requested yellow cube gray | Robot 1 checked the available stations, stopped when yellow was missing, and sent a fault to Robot 2. |

In each valid trial, the independent observer verified pickup order, use of both handoff pads, final positions, seven empty crossings, and messages on both ROS topics.

On the updated controller, all five unit tests and the `motion`, `arm`, `vision`, and `one` Webots checks passed. The `relay --repeat 1` run passed the original game board, the reordered board, the shared blue destination, and both new valid layouts. It also produced the expected faults for an unreadable tile, a duplicate pickup tile, and a missing cube color.

## Two-cube bonus trials

Run `python3 tests/check_webots.py bonus` after rebuilding and sourcing the workspace. Both modes carry yellow and green together on the original board and place them in blue and green. The changed-board trial uses two cubes on the rear plate and carries blue and red together to red and blue.

| Configuration | Single-robot load, drive, and unload trial | Full two-robot relay |
| --- | --- | --- |
| Two cubes side by side on the stock rear plate | Both cubes stayed within 9.7 mm of their intended plate centers during forward, lateral, and turning motion. Both were retrieved and released. | Original and changed boards passed. Maximum moving offset was 10 mm and 11 mm, respectively. |
| One cube on the rear plate and one in the stock gripper | The first cube stayed within 9.3 mm of its plate center, and the second stayed within 13.0 mm of its intended gripper pose. Both were released. | Original board passed. Maximum moving offset was 13 mm. |

The observer checked all three loaded trips, both cubes stable at the two positions on each platform edge, pickup order, the last two individual handoffs, four correct destinations, five empty divider crossings, and handoff phases on both ROS topics. Both controllers reported success. [Setup and walkthrough](PROJECT_GUIDE.md)

The two-on-plate mode is the default. It showed smaller position offsets in the load trial, passed both boards, and lets the donor set the cubes down in board order at each exchange. The split mode sets the gripped cube down first, then retrieves the first cube from the plate. Both modes place cubes in board order at the final destinations.

The stock-plate build also passed all six unit tests and the `motion`, `arm`, `vision`, `one`, and `relay --repeat 1` Webots regression checks. The last command included all regular-relay color variations and expected faults.

## Local controller trials

From the project root, source `/opt/ros/jazzy/setup.bash` and run `python3 tests/check_webots.py native`. The regular relay passed with the world’s default controller arguments. The bonus passed after setting `bonus` in both robots’ `controllerArgs`. In both trials, Webots started the shared local Python controller twice and the independent observer received the required handoff phases on both ROS topics. [How to open and assign the controller](README.md#open-directly-in-webots)

Separate `ros2 topic echo` processes received Robot 1’s `start` and Robot 2’s `ready` from a directly opened simulation. The external ROS launch also passed the movement test, both vision layouts, and a full run of the regular and bonus missions using the installed world. All six unit tests passed.

The direct startup and both ROS topics were also verified from Zsh using `/opt/ros/jazzy/setup.zsh`. The optional workspace overlay resolved `cube_relay` after sourcing `ros_ws/install/setup.zsh`.

## Color panel trials

These trials used `panel:=true` on Windows with ROS 2 Jazzy in WSL. The panel changed the tiles and cubes while Webots was paused, and the `BOARD` line from Robot 1 matched the chosen tiles in every run.

| Trial | Result |
| --- | --- |
| Page controls in headless Chrome: shuffle, assignment example, color swap, and start | Passed with no page errors |
| `one` with changed tiles and cubes | Passed, including the observer |
| `relay` with changed tiles and cubes | Passed, including the observer |
| `bonus` with the same changed board | Finished in 1 of 6 runs before the grip fix below |
| `motion` and `relay` on the original board without the panel | Passed |

The changed board used tiles blue, green, red, yellow, red, green, yellow, red and cubes blue, yellow, green, red from Station 1 to Station 4. The failed bonus runs stopped with an arm timeout while Robot 1 delivered the second cube from its rear plate. A run of the same board without the panel failed in the same place, while another finished. A position trace of that failure showed the gripper pushing the second cube out of position instead of gripping it. The grip fix below resolves this.

All six unit tests passed at that point. Starting the robots with the Play button in Webots has not been tested.

## Bonus grip fix

Both fingers used to close toward 0.001 m, which they cannot reach around a 50 mm cube. They pushed with equal force, so the closed jaws slid sideways as the arm turned. Each cube landed about 11 mm from its plate slot, touching the open finger. The second cube then turned about 2.5 degrees during travel and slipped out of the next grasp.

`CLOSED` in `arm.py` is now 0.0115 m, just inside the 0.0138 m position each finger has around a centered cube. This limits the sideways slide to about 2 mm. `HOLDING_GAP` still tells a held cube from an empty gripper.

| Trial after the fix, on Windows with ROS 2 Jazzy in WSL | Result |
| --- | --- |
| `bonus` on the board that failed in the panel trials | Passed 4 of 4 runs, maximum moving offset 2 mm |
| `bonus` on the original board, `plate` and `split` | Passed, maximum moving offset 2 mm and 3 mm |
| `bonus` on the changed board from `check_webots.py` | Passed, maximum moving offset 2 mm |
| `relay` on the original board and with four blue destinations | Passed |
| `arm`, `one`, and the missing-cube fault | Passed |

These runs used prepared world files with the panel closed. All seven unit tests passed, including a new check of the grip limits. The runs used a longer time limit than the 110 seconds in `check_webots.py` because this computer is slower.
