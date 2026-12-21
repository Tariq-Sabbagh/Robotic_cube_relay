"""Relay the first two jobs on stock single-arm youBots."""

import math

from .arena import (
    CUBE_COLORS, EAST_CROSSING, FAR_LOOK, FAR_PAD, NEAR_PAD, WEST_CROSSING,
    destination_point, placement_route,
)
from .relay import Relay


PAIR_INDEX = 2
PAD_OFFSET = 0.09


def pair_pad(near, slot):
    x, y, z = NEAR_PAD if near else FAR_PAD
    return x, y + (-PAD_OFFSET if slot == 0 else PAD_OFFSET), z


def facing_dock(point, heading, reach):
    return point[0] - math.cos(heading) * reach, point[1], heading


class BonusRelay(Relay):
    def __init__(self, devices, node, role, cargo):
        super().__init__(devices, node, role, 4)
        self.cargo = cargo
        self.on_plate = set()
        self.offer_timeout = 290.0
        self.delivery_entry = []

    def start_pad(self, near, pick, state, now):
        self.pad_near = near
        self.pad_pick = pick
        self.pad_slots = [0, 1] if pick or self.cargo == "plate" else [1, 0]
        self.pad_step = "look" if pick else "dock"
        self.go(state, now, 115.0)

    def next_pad_slot(self):
        self.pad_slots.pop(0)
        self.route_index = 0
        self.arrived_at = None
        self.pad_step = "look" if self.pad_pick else "dock"
        return not self.pad_slots

    def step_pad(self, now):
        """Read or place both positions on the existing raised platform."""
        slot = self.pad_slots[0]
        point = pair_pad(self.pad_near, slot)
        heading = 0.0 if self.pad_near == (self.role == 1) else math.pi
        reach = 0.395 if self.role == 1 else 0.36
        if self.pad_step == "look":
            if self.drive([facing_dock(point, heading, 0.42)], now, 0.12):
                self.route_index = 0
                self.pad_step = "find"
        elif self.pad_step == "find":
            colors = (self.jobs[slot][0],) if self.role == 1 else CUBE_COLORS
            for color in colors:
                position = self.vision.cube_position(color, point)
                if position is not None:
                    self.cube_position = position
                    self.pad_step = "dock"
                    break
        elif self.pad_step == "dock":
            in_gripper = not self.pad_pick and slot not in self.on_plate
            if self.drive([facing_dock(point, heading, reach)], now, 0.12, loaded=in_gripper):
                if self.pad_pick:
                    self.arm.start(self.cube_position, True, now)
                    self.pad_step = "pick"
                elif slot in self.on_plate:
                    self.arm.start_plate(slot, True, now)
                    self.pad_step = "retrieve"
                else:
                    self.arm.start(point, False, now)
                    self.pad_step = "place"
        else:
            self.arm.step(now)
            if self.arm.done:
                if self.pad_step == "pick" and (slot == 0 or self.cargo == "plate"):
                    self.arm.start_plate(slot, False, now)
                    self.pad_step = "stow"
                elif self.pad_step == "retrieve":
                    self.on_plate.remove(slot)
                    self.arm.start(point, False, now)
                    self.pad_step = "place"
                else:
                    if self.pad_step == "stow":
                        self.on_plate.add(slot)
                    return self.next_pad_slot()
        return False

    def after_floor_pick(self, now):
        if self.index == 1:
            self.index = PAIR_INDEX
            self.color, self.zone = self.jobs[1]
            self.start_pickup_search(now)
        else:
            self.start_pad(True, False, "offer pair", now)

    def robot_one(self, now):
        if self.index > PAIR_INDEX or self.state in (
            "read", "look at station", "verify station cube", "dock at cube", "pick",
            "return empty", "wait for next cube",
        ):
            super().robot_one(now)
        elif self.state == "near dock":
            if self.index == PAIR_INDEX and self.cargo == "split":
                self.after_floor_pick(now)
            else:
                self.arm.start_plate(self.index - 1, False, now)
                self.go("stow floor cube", now)
        elif self.state == "stow floor cube":
            self.arm.step(now)
            if self.arm.done:
                self.on_plate.add(self.index - 1)
                self.after_floor_pick(now)
        elif self.state == "offer pair":
            if self.step_pad(now):
                self.go("clear near pair", now)
        elif self.state == "clear near pair":
            if self.drive([(-1.31, NEAR_PAD[1], 0.0)], now, 0.12):
                self.report("pair_offered", "")
                self.go("wait for pair acceptance", now)
        elif self.state == "wait for pair acceptance":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_accepted"):
                if self.on_plate or self.arm.holding():
                    self.fail("crossing requires an empty plate and gripper")
                else:
                    self.go("cross empty for pair", now)
        elif self.state == "cross empty for pair":
            if self.drive([WEST_CROSSING, EAST_CROSSING, FAR_LOOK], now):
                self.report("pair_far_dock", "")
                self.go("wait for returned pair", now)
        elif self.state == "wait for returned pair":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_presented"):
                self.start_pad(False, True, "receive pair", now)
        elif self.state == "receive pair":
            if self.step_pad(now):
                self.report("pair_received", "")
                self.go("carry pair from far pad", now)
        elif self.state == "carry pair from far pad":
            if self.drive([(1.36, 0.66, math.pi / 2)], now, 0.12, loaded=self.cargo == "split"):
                if self.cargo == "split":
                    self.arm.start_plate(1, False, now)
                    self.go("stow second for ordered delivery", now)
                else:
                    self.start_pair_delivery(now)
        elif self.state == "stow second for ordered delivery":
            self.arm.step(now)
            if self.arm.done:
                self.on_plate.add(1)
                self.start_pair_delivery(now)
        elif self.state == "dock to deliver from plate":
            goal = destination_point(self.jobs, self.index)
            if self.drive([*self.delivery_entry, *placement_route(goal)], now, 0.13):
                self.arm.start_plate(self.index - 1, True, now)
                self.go("retrieve for delivery", now)
        elif self.state == "retrieve for delivery":
            self.arm.step(now)
            if self.arm.done:
                self.on_plate.remove(self.index - 1)
                self.arm.start(destination_point(self.jobs, self.index), False, now)
                self.go("place cube from pair", now)
        elif self.state == "place cube from pair":
            self.arm.step(now)
            if self.arm.done:
                self.log.info(f"DELIVERED {self.index} {self.color} -> {self.zone}")
                if self.index == PAIR_INDEX:
                    self.go("return empty", now)
                else:
                    route = placement_route(destination_point(self.jobs, self.index))
                    self.delivery_entry = list(reversed(route[:-1]))
                    self.index = PAIR_INDEX
                    self.color, self.zone = self.jobs[1]
                    self.go("dock to deliver from plate", now)

    def start_pair_delivery(self, now):
        self.index = 1
        self.color, self.zone = self.jobs[0]
        self.delivery_entry = []
        self.go("dock to deliver from plate", now)

    def robot_two(self, now):
        if self.index > PAIR_INDEX or self.state in ("wait_start", "near observation dock", "reset relay"):
            super().robot_two(now)
        elif self.state == "wait for offer":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_offered"):
                self.index = PAIR_INDEX
                self.start_pad(True, True, "accept pair", now)
        elif self.state == "accept pair":
            if self.step_pad(now):
                self.report("pair_accepted", "")
                self.go("carry pair across platform", now)
        elif self.state == "carry pair across platform":
            if self.drive([(0, 0.12, 0.0), (0.32, FAR_PAD[1], 0.0)], now, 0.10, loaded=self.cargo == "split"):
                self.go("wait for far dock for pair", now)
        elif self.state == "wait for far dock for pair":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_far_dock"):
                self.start_pad(False, False, "present pair", now)
        elif self.state == "present pair":
            if self.step_pad(now):
                self.go("clear far pair", now)
        elif self.state == "clear far pair":
            if self.drive([(0.10, FAR_PAD[1], 0.0)], now, 0.12):
                self.report("pair_presented", "")
                self.go("wait for pair receipt", now)
        elif self.state == "wait for pair receipt":
            if self.radio.matches(self.run, PAIR_INDEX, "pair_received"):
                self.go("reset relay", now)
