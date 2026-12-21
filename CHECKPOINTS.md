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
- [ ] Optional bonus. Transport and receive two cubes together.

The final build also passed all five controller unit tests and the motion, grasp, vision, and single-cube Webots regression checks. Build and source the workspace as described in the [README](README.md), then run `python3 tests/check_webots.py relay` from the project root to reproduce the Phase 9 scenarios.
