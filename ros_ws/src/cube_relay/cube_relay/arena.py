"""Positions from cube_relay.wbt, in Webots ENU meters."""

import math


CUBE_COLORS = ("yellow", "red", "green", "blue")
CUBE_STATIONS = dict(zip(CUBE_COLORS, (-2.49, -2.02, -1.55, -1.08)))
STATION_Y = 1.68
FLOOR_CUBE_Z = 0.025
PLATFORM_CUBE_Z = 0.145
NEAR_DOCK = (-1.075, 0.29, 0.0)
FAR_DOCK = (1.075, 0.29, math.pi)
NEAR_PAD = (-0.68, 0.29, PLATFORM_CUBE_Z)
FAR_PAD = (0.68, 0.29, PLATFORM_CUBE_Z)
