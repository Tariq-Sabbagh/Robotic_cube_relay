# Phase 3 arena review

The [Webots world](worlds/cube_relay.wbt) follows your sketch. The left half contains the pickup stations, Robot 1, and the editable tile board. The right half contains the four destination zones. Robot 2 starts on the centered platform. The blue dots on the floor mark Robot 1’s near and far docking positions. The two small white marks on top of the platform show the handoff sites. The teal dashed arrow follows the “Empty crossing” shown in your sketch and points in the direction of Robot 1’s outward crossing after the handoff. Robot 1 also uses the same corridor in reverse when returning empty. The arrow is a visual guide for the demo. The controller uses fixed waypoints with GPS and heading feedback. One continuous floor provides the collision surface. [Crossing waypoints](ros_ws/src/cube_relay/cube_relay/arena.py)

## What to do in Webots

1. **Open the world paused.** Source `/opt/ros/jazzy/setup.bash` in Bash or `/opt/ros/jazzy/setup.zsh` in Zsh. Run `webots --mode=pause worlds/cube_relay.wbt` from the project directory and press Play to run both local controllers. [Webots startup options](https://cyberbotics.com/doc/guide/starting-webots) · [Local controller setup](README.md#open-directly-in-webots)
2. **Check the layout from above.** Reopen the updated world for the saved straight-down, orthographic view with the pickup half on the left. To straighten an open view in place, deselect any object and choose **View → Change View → Top View**, then **View → Orthographic Projection**. Count the two robots, four cubes, eight tiles, and four destinations. Check that the divider bisects the platform and that the teal route has room for Robot 1 to cross after giving up its cube. [Webots View menu](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/docs/guide/the-user-interface.md#view-menu)
3. **Prove the tiles can change independently.** In the Scene Tree, expand `TILE_BOARD`, then `TILE_01` and `TILE_02`. Open each tile’s `Shape → appearance → baseColor` and swap their RGB values. Only those two tiles should change. Read west to east, in increasing `x`. After the swap, the first two jobs should be **green → blue** and **yellow → green**. Restore the colors when finished, or save the edited board as a separate review scene.
4. **Inspect the two handoff sites from a side view.** The blue floor dots are base stops, and the white platform marks are candidate cube locations. Check that the floor is below the platform, Robot 2’s wheels start above the platform surface, and the marks leave room near the platform edge. Arm reach and the instructor’s accepted handoff method will determine the final locations.
5. **Capture a top-down review image.** Include both halves, the platform, both docks, the tiles, and the destinations. Note each change you want to make to the geometry before reviewing the world together.

To try more changes, edit the eight tiles’ `baseColor` fields in a copy of the world before launching the relay. Tiles 1–4 must contain each of the four pickup colors once. Tiles 5–8 can use any of the four destination colors, including repeats. To change the cube colors at the pickup stations, swap their `Shape → appearance → baseColor` values while keeping one cube of each color. The RGB values are listed below. [Automated color trials](README.md#reproduce-the-tests)

## World variable reference

These are the settings defined in [cube_relay.wbt](worlds/cube_relay.wbt) and its companion [view settings file](worlds/.cube_relay.wbproj). The stock youBot’s internal joints and geometry come from the R2025a PROTO. In this scene, `x` increases to the right, `y` to the top, and `z` upwards. Positions and dimensions use meters, rotations are `(axis x, axis y, axis z, angle in radians)`, and colors are RGB values between 0 and 1. A child’s `translation` is relative to its parent. A geometry or material defined with `DEF` and referenced by `USE` is shared.

### World, camera, and lighting

| Node or file | Field | Current value |
| --- | --- | --- |
| `EXTERNPROTO` | Robot asset | KUKA youBot from the pinned Webots R2025a model |
| `WorldInfo` | `title`, `info` | Cube Relay, Phase 3 Arena. Notes describe the south crossing and tile read order. |
| `WorldInfo` | `coordinateSystem`, `basicTimeStep` | `ENU`, 16 ms |
| Wheel contacts | `material1`, `coulombFriction`, `forceDependentSlip`, `bounce` | `InteriorWheelMat` and `ExteriorWheelMat`. Both use `[0, 2, 0]`, `[10, 0]`, and `0` respectively. |
| Wheel contacts | `frictionRotation` | Interior `(-0.785398, 0)`, exterior `(0.785398, 0)` |
| Cube contacts | `material1`, `coulombFriction`, `bounce` | `relay_cube`, `[1.3]`, `0` |
| `Viewpoint` | `position`, `orientation` | `(0, 0, 16)`. Straight down with `+x` right and `+y` up. Saved axis-angle is `(-0.577350269189626, 0.577350269189626, 0.577350269189626, 2.094395102393195)`. |
| `Viewpoint` | `fieldOfView`, `description`, `followType` | `0.90` rad for perspective mode, `Top-down arena`, `None` |
| `Viewpoint` | `near`, `far` | 0.1 m and 40 m. This clipping range keeps thin floor markings visible in the orthographic view. |
| `.cube_relay.wbproj` | `projectionMode`, `orthographicViewHeight` | `ORTHOGRAPHIC`, 6.1 m of vertical framing |
| `Background` | `skyColor` | `(0.17, 0.21, 0.25)` |
| First `DirectionalLight` | `direction`, `intensity`, `ambientIntensity`, `castShadows` | `(-0.35, -0.5, -1)`, `2`, `0.45`, `TRUE` |
| Second `DirectionalLight` | `direction`, `intensity` | `(0.4, 0.5, -1)`, `0.65`. The remaining light fields use Webots defaults. |

### Arena, platform, and markings

| Scene Tree node | `translation` | Geometry and related settings |
| --- | --- | --- |
| `FLOOR` | `(0, 0, -0.06)` | Physical box `(6, 5, 0.12)`, with the top at `z = 0` |
| `FIRST_HALF`, `SECOND_HALF` | `(-1.50, 0, -0.06)`, `(1.50, 0, -0.06)` | Visual boxes share `FLOOR_HALF` size `(3, 5, 0.12)` |
| `DIVIDER` | `(0, 0, 0.001)` | Dark marking box `(0.045, 5, 0.002)` beneath the platform |
| `NORTH_WALL`, `SOUTH_WALL` | `(0, 2.54, 0.09)`, `(0, -2.54, 0.09)` | Matching visual and collision boxes `(6, 0.08, 0.18)` |
| `WEST_WALL`, `EAST_WALL` | `(-3.04, 0, 0.09)`, `(3.04, 0, 0.09)` | Matching visual and collision boxes `(0.08, 5.16, 0.18)` |
| `PLATFORM` | `(0, 0, 0.06)` | `PLATFORM_BOX` size `(1.50, 1.50, 0.12)` is shared by the visible shape and collision box |
| `NEAR_HANDOFF_MARK`, `FAR_HANDOFF_MARK` | `(-0.68, 0.29, 0.061)`, `(0.68, 0.29, 0.061)` relative to `PLATFORM` | White marks share the `(0.12, 0.12, 0.002)` box |
| `NEAR_DOCK`, `FAR_DOCK` | `(-1.075, 0.29, 0.001)`, `(1.075, 0.29, 0.001)` | White ring radius 0.12 m and blue center radius 0.088 m. Both cylinders are 0.002 m high with 32 subdivisions. The center is 0.002 m above the dock pose. |
| `PICKUP_STATIONS` | `x = -2.49, -2.02, -1.55, -1.08`, each at `y = 1.68, z = 0.001` | Four neutral marker boxes share size `(0.21, 0.21, 0.002)` |
| `EMPTY_CROSSING_GUIDE` | Dashes are all at `z = 0.001`. See the table below for their floor positions. | Shared dash box `(0.15, 0.032, 0.002)`. Each dash can be turned around the `z` axis. |

The platform top is at `z = 0.12`, with 2.25 m to each side wall and 1.75 m to the north and south walls. The nominal youBot wheel collision width is 0.388 m, based on wheel centers at `y = ±0.158` and a wheel width of 0.072 m. The 1.50 m square exceeds three times that model width. Docking clearance, arm reach, turning margins, and the final handoff method still need review. [R2025a youBot dimensions](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/protos/Youbot.proto) · [Wheel collision geometry](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/protos/InteriorWheel.proto) · [Reference wheel contacts](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/kuka/youbot/worlds/youbot.wbt)

| Crossing segment | Dash centers `(x, y)` | Rotation about `z` |
| --- | --- | --- |
| Near approach | `(-1.29, -0.43)`, `(-1.29, -0.68)`, `(-1.29, -0.93)` | `1.570796327` |
| Near curve | `(-1.24, -1.17)`, `(-1.09, -1.39)`, `(-0.87, -1.51)` | `-1.12`, `-0.69`, `-0.22` |
| South crossing | `x = -0.62, -0.37, -0.12, 0.12, 0.37, 0.62` at `y = -1.54` | `0` |
| Far curve | `(0.87, -1.51)`, `(1.09, -1.39)`, `(1.24, -1.17)` | `0.22`, `0.69`, `1.12` |
| Far approach and arrow | `(1.29, -0.93)`, `(1.29, -0.68)`, `(1.25, -0.40)`, `(1.33, -0.40)` | `1.570796327`, `1.570796327`, `1.05`, `-1.05` |

### Robot spawns, cubes, zones, and tile positions

| Robot node | `name` | `translation` | Heading about `z` |
| --- | --- | --- | --- |
| `ROBOT_1` | `robot_1` | `(-1.98, -0.22, 0.106)` | `0` rad, faces east |
| `ROBOT_2` | `robot_2` | `(0, 0, 0.226)` | `3.141592654` rad, faces west |

Both use `numberOfArms 1` and `controller "cube_relay_controller"`. The local controller uses the exact robot names to choose its role. In the automated ROS launch, a temporary copy uses the external controller bindings instead.
Both robots now carry an origin-aligned `GPS` called `base_gps` and an `InertialUnit` called `base_imu` in `bodySlot` for closed-loop motion.
Each robot has a downward-facing `color_camera` at local `(0.42, 0, 0.24)`, with a 0.72 rad field of view and 64 × 64 pixels. Robot 1 reads the tiles and pickup stations. The same mount on Robot 2 supports checking the platform handoff.

| Color | Cube `translation` | Destination `translation` | RGB used for cube, zone, and matching tiles |
| --- | --- | --- | --- |
| Yellow | `(-2.49, 1.68, 0.025)` | `(1.79, 1.75, 0.003)` | `(0.92, 0.66, 0.045)` |
| Red | `(-2.02, 1.68, 0.025)` | `(2.41, 1.75, 0.003)` | `(0.76, 0.085, 0.075)` |
| Green | `(-1.55, 1.68, 0.025)` | `(1.79, 1.13, 0.003)` | `(0.10, 0.46, 0.24)` |
| Blue | `(-1.08, 1.68, 0.025)` | `(2.41, 1.13, 0.003)` | `(0.075, 0.31, 0.73)` |

`CUBE_YELLOW` through `CUBE_BLUE` use a visible and collision box of `(0.05, 0.05, 0.05)` each. Their physics use `mass 0.055` kg and `density -1`, which tells Webots to use the explicit mass. `ZONE_YELLOW` through `ZONE_BLUE` use a shared colored `ZONE_BOX` of `(0.43, 0.43, 0.002)` and a visual border of `(0.48, 0.48, 0.002)` at local `z = -0.002`. The zones have no collision volume.

The board backing is centered at `(-1.79, -2.12, 0.001)` with size `(1.97, 0.32, 0.002)`. The tiles share a `TILE_BOX` of `(0.20, 0.24, 0.004)` and each has an independent `baseColor`. All tile poses have `y = -2.12` and `z = 0.004`.

| Tile | `x` | Starting color | Role |
| --- | ---: | --- | --- |
| `TILE_01` | -2.63 | Yellow | First cube |
| `TILE_02` | -2.39 | Green | Second cube |
| `TILE_03` | -2.15 | Red | Third cube |
| `TILE_04` | -1.91 | Blue | Fourth cube |
| `TILE_05` | -1.67 | Blue | First destination |
| `TILE_06` | -1.43 | Green | Second destination |
| `TILE_07` | -1.19 | Yellow | Third destination |
| `TILE_08` | -0.95 | Red | Fourth destination |

### Other materials

All authored shapes use `metalness 0`. The cubes, colored zones and tiles, walls, and platform use `roughness 0.85`. The remaining markings and floor halves use `roughness 1`.

| Surface | `baseColor` RGB |
| --- | --- |
| First and second floor halves | `(0.67, 0.76, 0.83)` and `(0.71, 0.82, 0.75)` |
| Divider | `(0.075, 0.095, 0.12)` |
| Walls and platform | `(0.23, 0.30, 0.35)` and `(0.38, 0.43, 0.51)` |
| Handoff marks | `(0.96, 0.96, 0.94)` |
| Dock rings and centers | `(0.97, 0.97, 0.95)` and `(0.09, 0.32, 0.62)` |
| Crossing dashes | `(0.08, 0.48, 0.40)` |
| Pickup markers, board backing, and destination borders | `(0.95, 0.95, 0.92)`, `(0.94, 0.94, 0.91)`, and `(0.96, 0.96, 0.93)` |

When adjusting the platform height in the world file, update the third component of `PLATFORM_BOX.size`, set `PLATFORM.translation.z` to half the new height, put both handoff marks 1 mm above the top in the platform’s local coordinates, and set `ROBOT_2.translation.z` to the new height plus `0.106`. This keeps the base spawn aligned with the top surface.

**Review checkpoint.** Confirm the tile swap, overall dimensions, the empty crossing route, and the proposed dock locations. Raise any handoff interpretation or reach concerns before moving on to device interfaces and controllers. [Roadmap](IMPLEMENTATION_PLAN.md#3-lay-out-the-new-virtual-arena)
