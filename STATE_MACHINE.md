# Robot states and ROS coordination

One cube is active per regular relay cycle. Robot 1 owns the job list and its index. Robot 2 moves the cube across the platform and reports custody and clearance. The single-arm youBots hold the active cube in the gripper during loaded travel. Before Robot 1 crosses, confirm its gripper is empty and Robot 2 has accepted the cube. Keep states and their physical prerequisites explicit. [Phase 1 feasibility](ARCHITECTURE.md#phase-1-youbot-feasibility)

In `stage:=bonus`, Robot 1 loads the first two cubes on its stock plate. It sets the cubes down at `y = 0.20` and `y = 0.38` m on the near platform edge, then clears the area. Robot 2 picks the cubes in order, loads them both, and reports acceptance. Robot 1 checks its plate and gripper are empty before crossing. Robot 2 travels with the pair and repeats the two-position exchange at the far edge. Robot 1 receives the pair and delivers the cubes in board order. Both robots return to the regular sequence at job 3.

The pair uses the regular status fields with `index=2`, an empty `color`, and `pair_offered`, `pair_accepted`, `pair_far_dock`, `pair_presented`, or `pair_received`. The 290-second offer deadline in bonus mode allows time for both pickups and for both first-pair deliveries before the third offer. In `cargo:=split` the second cube stays in the gripper during paired travel, so the donor sets that cube down first during each platform exchange. Pickup and final delivery still follow the board. [Walkthrough and run commands](PROJECT_GUIDE.md)

The implemented baseline uses marked near and far pads on the platform, pending course confirmation. A direct transfer would add the grip-and-release checks described below. Near and far refer to the starting half and destination half respectively.

## Robot 1

| State | Work in this state | Advance when |
| --- | --- | --- |
| Start and read tiles | Verify the enabled devices and open a fresh ROS run with Robot 2. Read eight distinct tile positions in order from the current scene and form four ordered jobs. | Robot 2 has joined the run and the readings satisfy the agreed board rules. Unknown or missing readings get a bounded reread. |
| Find and pick | Check the default station for the active pickup color first if it is still unused. If the camera cannot confirm the color there, check the other unused pickup stations. Use the position read from the camera to dock, close the gripper, and lift. | Continue after the camera finds the requested color and the arm completes the grasp and lift with finger feedback. Stop and report a fault if the color is missing from all unused stations. |
| Approach the near dock | Move to the near-side stop pose with the cube held, keeping the required margin to the divider. | Dock position and orientation are within tolerance and the base is stopped. |
| Offer and hand off | Confirm Robot 2 is ready. Place the cube on the near pad, raise the arm, and reverse to clear the entry. | The cube has left Robot 1, its arm and base are clear, and Robot 2 has confirmed acceptance of the active cube. |
| Cross empty and dock far | Use the tested route around the platform. Maintain the local empty-custody guard while crossing. | Robot 1 reaches and stops at the far dock, and can report it is ready to receive. |
| Receive | Wait for the expected far-side status. Acquire the cube, verify the lift, and clear the handoff area. | Robot 1 holds the cube and both the transfer motion and required arm clearance are complete. |
| Place and verify | Travel within Half 2 and release the cube into the destination associated with the active index. | The cube is stable in the expected zone and the arm is clear. Count the delivery once. |
| Return empty or finish | Return to Half 1 before the next pickup. After the fourth delivery, stop at a clear pose and report the completed run. | Robot 1 is back in Half 1 without a cube and can proceed to the next job. Final completion requires the fourth placement and confirmation that Robot 2 is clear. |
| Fault | Stop the base, avoid new arm motion, retain any securely held cube, and report the fault and active phase. | The team resets the world and both controllers together for a new run. |

## Robot 2

| State | Work in this state | Advance when |
| --- | --- | --- |
| Start and wait near | Initialize devices, reach a clear ready pose on the platform, and join the run announced by Robot 1. | The active near-side offer matches this run and cube index, with the required clear condition for the selected handoff. |
| Acquire near side | Pick from the near pad after Robot 1 is clear, or acquire the cube during the approved direct exchange. | The cube follows a verified lift, Robot 1 has relinquished it, and the arms are clear. Confirm acceptance. |
| Relay on platform | Carry the cube in the gripper to the far-side handoff position. Use a stationary base if both transfers are reachable. Use the tested platform route if the arm needs a second dock. | The relay pose is stable and Robot 1 reports that it is stopped at the far dock and ready to receive. |
| Present and return | Put the cube on the far pad, raise the arm, and back away from the edge. | Robot 1 confirms receipt of the same cube and Robot 2 has relinquished it. |
| Clear and reset | Move back to the ready pose safely and report readiness for the next index. After the final cube, report clear and wait for the run to end. | Robot 2 is ready for the next near-side offer or has finished the final exchange. |
| Fault | Stop base motion, keep any secure grasp, and publish the failed phase. | The team resets both robots and the world together. |

## Handoff sequence with platform pads

```mermaid
sequenceDiagram
    participant R1 as Robot 1
    participant R2 as Robot 2
    R1->>R2: Start run
    R2-->>R1: Ready at near side
    loop Four ordered cubes
        Note over R1: Verify pickup and dock near
        R1->>R2: Cube stable on near pad, arm clear
        Note over R2: Grasp and verify lift
        R2-->>R1: Accepted cube, crossing can begin
        Note over R1: Cross empty and dock far
        R1->>R2: Stopped at far dock, ready to receive
        R2-->>R1: Cube stable on far pad, arm clear
        R1->>R2: Cube received and transfer area clear
        R2-->>R1: Ready for next cube or clear after final cube
        Note over R1: Verify placement and return empty if more remain
    end
    R1->>R2: Run complete
```

For direct exchange, the donor presents the cube while holding it. The receiver verifies its grip and reports that evidence before the donor opens its gripper. The donor then confirms release and withdrawal. Do this in each direction. Robot 1’s empty crossing still requires positive Robot 2 acceptance and local evidence of release. Agree on the exact clearance and what counts as verified grip during Phase 5.

## Topic and message behavior

The [TA topic exercise](ROS_SETUP.md#4-work-through-the-tas-python-exercise) verifies one publisher-to-subscriber direction with a plain string. In this relay, each robot publishes its own status and listens to the other. The expected phase and local physical observations determine whether the controller can advance. During Phase 8, run `ros2 topic info <topic> --verbose` and `ros2 topic echo <topic>` on each status topic before testing stale or repeated messages.

- Use one ROS status topic per direction, such as `/cube_relay/robot1/status` and `/cube_relay/robot2/status`. Use the same small message format in both directions. Include the run identifier, cube index from 1 to 4 when a job is active, cube color, and current phase. Run startup and final completion can omit the active cube fields. Destination color stays with Robot 1. The phase names can match the state tables and logs.
- Use reliable delivery with volatile history and repeat the current status while waiting for the next peer phase. Each robot accepts only the phase it is expecting for the run and cube. Robot 2 joins a run while idle and echoes the run identifier before the first offer. Keep the far-side receipt status available until Robot 2 reports reset or final clearance. Robot 1 may place while awaiting that status and waits for readiness before making the next offer.
- Advance a physical motion once, on state entry or the first tick with the required evidence. Repeated status messages stay safe because the local state must permit the transition. Malformed messages, wrong colors, inactive runs, and out-of-order phases leave the current motion unchanged. The verified run, cube identity, and state need to agree before acting.
- Set state deadlines from the measured motion times and publish cadence. Use simulation time for motion checks so they track simulator pauses. Missing peer progress, lost custody, unexpected pose, or a failed placement enters the fault state. Record the robot, run, cube index, state, and failure observation. A coordinated reset clears stale statuses and restores the starting arena configuration. The new run gets a fresh identifier.

A status reports the result of an observation. Examples include the cube following the gripper after lift, a cube stable on a pad with the arm withdrawn, or a dock reached at a stopped pose. Confirming a motor command was sent is insufficient to confirm any of those observations. The simulator evidence used to establish these checks must follow the instructor’s allowed-sensing rules.
