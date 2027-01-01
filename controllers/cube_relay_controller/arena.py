"""Arena coordinates in meters and headings in radians."""

import math


CUBE_STATIONS = {"yellow": -2.49, "red": -2.02, "green": -1.55, "blue": -1.08}
CUBE_COLORS = tuple(CUBE_STATIONS)
STATION_Y = 1.68
FLOOR_CUBE_Z = 0.025
PLATFORM_CUBE_Z = 0.145
NEAR_DOCK = (-1.075, 0.29, 0.0)
FAR_DOCK = (1.075, 0.29, math.pi)
NEAR_PAD = (-0.68, 0.29, PLATFORM_CUBE_Z)
FAR_PAD = (0.68, 0.29, PLATFORM_CUBE_Z)
TILE_X = (-2.63, -2.39, -2.15, -1.91, -1.67, -1.43, -1.19, -0.95)
TILE_Y = -2.12
CAMERA_FORWARD = 0.42
CAMERA_Z = 0.24
ZONE_CENTERS = {
    "yellow": (1.79, 1.75),
    "red": (2.41, 1.75),
    "green": (1.79, 1.13),
    "blue": (2.41, 1.13),
}
ZONE_SLOT_X = (0.0, -0.095, 0.100, -0.177)
NEAR_LOOK = (NEAR_PAD[0] + CAMERA_FORWARD, NEAR_PAD[1], math.pi)
FAR_LOOK = (FAR_PAD[0] + CAMERA_FORWARD, FAR_PAD[1], math.pi)
RELAY_NEAR = (-0.32, NEAR_PAD[1], math.pi)
RELAY_FAR = (0.32, FAR_PAD[1], 0.0)
WEST_CROSSING = (-1.32, -1.54, 0.0)
EAST_CROSSING = (1.32, -1.54, math.pi)


def destination_point(jobs, index):
    """Give repeated destination colors separate spots inside the same zone."""
    zone = jobs[index - 1][1]
    occurrence = sum(previous_zone == zone for _, previous_zone in jobs[:index - 1])
    x, y = ZONE_CENTERS[zone]
    return x + ZONE_SLOT_X[occurrence], y, FLOOR_CUBE_Z


def placement_route(point):
    x, y, _ = point
    if y > 1.5:
        return [(1.34, 0.66, -math.pi / 2), (1.34, 2.11, -math.pi / 2), (x, y + 0.36, -math.pi / 2)]
    return [(1.34, 0.66, math.pi / 2), (x, 0.66, math.pi / 2), (x, y - 0.36, math.pi / 2)]


PAIR_INDEX = 2
PAD_OFFSET = 0.09


def pair_pad(near, slot):
    """Two side-by-side drop spots on each edge of the raised platform."""
    x, y, z = NEAR_PAD if near else FAR_PAD
    return x, y + (-PAD_OFFSET if slot == 0 else PAD_OFFSET), z


def facing_dock(point, heading, reach):
    """Base stop for a gripper that faces east or west."""
    return point[0] - math.cos(heading) * reach, point[1], heading
