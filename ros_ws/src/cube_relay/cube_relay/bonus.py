"""First two board jobs travel on one removable, physical carrier."""

import math

from .arena import (
    EAST_CROSSING, FAR_LOOK, FAR_PAD, NEAR_DOCK, NEAR_PAD,
    RELAY_FAR, RELAY_NEAR, WEST_CROSSING, destination_point, placement_route,
)
from .relay import Relay


TRAY_WEST = (-2.02, 0.73, 0.0)
TRAY_EAST = (2.14, 0.02, 0.0)
TRAY_NEAR = (*NEAR_PAD[:2], 0.12)
TRAY_FAR = (*FAR_PAD[:2], 0.12)
POCKET_Y = 0.089
PAIR_INDEX = 2


def handle(center, clearance=0.0):
    return center[0], center[1], center[2] + 0.035 + clearance


def pocket(center, index, reversed_tray=False):
    direction = -1 if (index == 1) != reversed_tray else 1
    return center[0], center[1] + direction * POCKET_Y, center[2] + 0.033


def tray_dock(point, heading, distance=0.36):
    return (
        point[0] - math.cos(heading) * distance,
        point[1] - math.sin(heading) * distance,
        heading,
    )


class BonusRelay(Relay):
    def __init__(self, devices, node, role):
        super().__init__(devices, node, role, 4)
        self.unload_route = []
        # The first offer includes both pickups. The third follows both deliveries.
        self.offer_timeout = 240.0

    def mount(self, point, pick, now, state, carrier=False):
        self.arm.start(point, pick, now, level=carrier)
        self.go(state, now)

    def locate_handle(self, center):
        return self.vision.cube_position("handle", handle(center), radius=0.10, top_height=0.027)

    def west_pair_visible(self, point):
        center = (*point[:2], TRAY_WEST[2])
        return all(
            self.vision.cube_position(color, pocket(center, index)) is not None
            for index, (color, _) in enumerate(self.jobs[:PAIR_INDEX], 1)
        )

    def station_route(self, x):
        route = super().station_route(x)
        if len(self.stations_to_check) == len(self.unused_stations):
            if self.index == 1:
                return [(-1.46, 0.73, math.pi / 2), (-1.46, 1.26, math.pi / 2), *route]
            if self.index == PAIR_INDEX:
                return [(-2.38, 1.26, math.pi / 2), *route]
        return route

    def robot_one(self, now):
        if self.index > PAIR_INDEX or self.state in (
            "read", "look at station", "verify station cube", "dock at cube", "pick",
            "return empty", "wait for next cube",
        ):
            super().robot_one(now)
        elif self.state == "near dock":
            point = pocket(TRAY_WEST, self.index)
            dock = tray_dock(point, 0.0)
            if self.drive([(dock[0], 1.23, 0.0), dock], now, 0.14, loaded=True):
                self.mount(point, False, now, "load west pocket")
        elif self.state == "load west pocket":
            self.arm.step(now)
            if self.arm.done:
                if self.index == 1:
                    self.index = PAIR_INDEX
                    self.color, self.zone = self.jobs[1]
                    self.start_pickup_search(now)
                else:
                    self.go("dock at west carrier", now)
        elif self.state == "dock at west carrier":
            if self.drive([tray_dock(TRAY_WEST, 0.0, 0.42)], now, 0.12):
                self.go("find west handle", now, 3.0)
        elif self.state == "find west handle":
            point = self.locate_handle(TRAY_WEST)
            if point is not None and self.west_pair_visible(point):
                self.cube_position = point
                self.go("dock to lift west carrier", now)
        elif self.state == "dock to lift west carrier":
            if self.drive([tray_dock(self.cube_position, 0.0)], now, 0.12):
                self.mount(self.cube_position, True, now, "lift west carrier", carrier=True)
        elif self.state == "lift west carrier":
            self.arm.step(now)
            if self.arm.done:
                self.go("carry pair to near dock", now)
        elif self.state == "carry pair to near dock":
            if self.drive([NEAR_DOCK], now, 0.10, loaded=True):
                self.mount(handle(TRAY_NEAR), False, now, "set pair on near pad", carrier=True)
        elif self.state == "set pair on near pad":
            self.arm.step(now)
            if self.arm.done:
                self.go("clear near pair", now)
        elif self.state == "clear near pair":
            if self.drive([(-1.31, NEAR_DOCK[1], 0.0)], now, 0.12):
                self.report("pair_offered", "")
                self.go("wait for pair acceptance", now)
        elif self.state == "wait for pair acceptance":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_accepted"):
                if self.arm.holding():
                    self.fail("crossing requires an empty gripper")
                else:
                    self.go("cross empty for pair", now)
        elif self.state == "cross empty for pair":
            if self.drive([WEST_CROSSING, EAST_CROSSING, FAR_LOOK], now):
                self.report("pair_far_dock", "")
                self.go("wait for returned pair", now)
        elif self.state == "wait for returned pair":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_presented"):
                point = self.locate_handle(TRAY_FAR)
                if point is not None:
                    self.cube_position = point
                    self.go("dock for returned pair", now)
        elif self.state == "dock for returned pair":
            if self.drive([tray_dock(self.cube_position, math.pi, 0.385)], now, 0.12):
                self.mount(self.cube_position, True, now, "receive both cubes", carrier=True)
        elif self.state == "receive both cubes":
            self.arm.step(now)
            if self.arm.done:
                self.report("pair_received", "")
                self.go("carry pair to east staging", now)
        elif self.state == "carry pair to east staging":
            if self.drive([tray_dock(TRAY_EAST, math.pi)], now, 0.10, loaded=True):
                self.mount(handle(TRAY_EAST, 0.022), False, now, "park east carrier", carrier=True)
        elif self.state == "park east carrier":
            self.arm.step(now)
            if self.arm.done:
                self.index = 1
                self.color, self.zone = self.jobs[0]
                self.unload_route = []
                self.go("look at east pocket", now)
        elif self.state == "look at east pocket":
            point = pocket(TRAY_EAST, self.index, reversed_tray=True)
            if self.drive([*self.unload_route, tray_dock(point, math.pi, 0.42)], now):
                self.go("verify east pocket", now, 3.0)
        elif self.state == "verify east pocket":
            self.find_cube(pocket(TRAY_EAST, self.index, reversed_tray=True), now, "dock at east pocket")
        elif self.state == "dock at east pocket":
            if self.drive([tray_dock(self.cube_position, math.pi)], now, 0.12):
                self.mount(self.cube_position, True, now, "unload east pocket")
        elif self.state == "unload east pocket":
            self.arm.step(now)
            if self.arm.done:
                self.go("deliver cube from pair", now)
        elif self.state == "deliver cube from pair":
            point = destination_point(self.jobs, self.index)
            if self.drive([(2.50, 0.55, math.pi), *placement_route(point)], now, 0.14, loaded=True):
                self.mount(point, False, now, "place cube from pair")
        elif self.state == "place cube from pair":
            self.arm.step(now)
            if self.arm.done:
                self.log.info(f"DELIVERED {self.index} {self.color} -> {self.zone}")
                if self.index == PAIR_INDEX:
                    self.go("return empty", now)
                else:
                    route = placement_route(destination_point(self.jobs, self.index))
                    self.unload_route = [*reversed(route[:-1]), (2.50, 0.55, math.pi)]
                    self.index = PAIR_INDEX
                    self.color, self.zone = self.jobs[1]
                    self.go("look at east pocket", now)

    def robot_two(self, now):
        if self.index > PAIR_INDEX or self.state in ("wait_start", "near observation dock", "reset relay"):
            super().robot_two(now)
        elif self.state == "wait for offer":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_offered"):
                point = self.locate_handle(TRAY_NEAR)
                if point is not None:
                    self.cube_position = point
                    self.index = PAIR_INDEX
                    self.go("dock at near carrier", now)
        elif self.state == "dock at near carrier":
            if self.drive([RELAY_NEAR], now, 0.12):
                self.mount(self.cube_position, True, now, "accept both cubes", carrier=True)
        elif self.state == "accept both cubes":
            self.arm.step(now)
            if self.arm.done:
                self.report("pair_accepted", "")
                self.go("carry pair across platform", now)
        elif self.state == "carry pair across platform":
            if self.drive([(0, 0.12, 0.0), RELAY_FAR], now, 0.10, loaded=True):
                self.go("wait for far dock for pair", now)
        elif self.state == "wait for far dock for pair":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_far_dock"):
                self.mount(handle(TRAY_FAR, 0.027), False, now, "set pair on far pad", carrier=True)
        elif self.state == "set pair on far pad":
            self.arm.step(now)
            if self.arm.done:
                self.go("clear far pair", now)
        elif self.state == "clear far pair":
            if self.drive([(0.10, RELAY_FAR[1], 0.0)], now, 0.12):
                self.report("pair_presented", "")
                self.go("wait for pair receipt", now)
        elif self.state == "wait for pair receipt":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_received"):
                self.go("reset relay", now)
