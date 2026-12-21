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
- [x] Optional bonus. Transport and receive the first two cubes together on a removable carrier, then finish all four deliveries in order.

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

Run `python3 tests/check_webots.py bonus` after rebuilding and sourcing the workspace. The original board carried yellow and green together and assigned them to blue and green. The changed board carried blue and red together and assigned them to red and blue.

For both runs, the observer checked that the pair traveled from the west floor together, rested together on the near pad, traveled across the platform, rested together on the far pad, and traveled together in Robot 1’s custody to the east floor. It also checked pickup order, the last two individual handoffs, four final cube positions, five empty divider crossings, and the handoff phases on both ROS topics. Both controllers reported success. [Setup and walkthrough](PROJECT_GUIDE.md)

The bonus build also passed all five unit tests and the `motion`, `arm`, `vision`, `one`, and `relay --repeat 1` regression checks, including all existing color variations and expected faults.
