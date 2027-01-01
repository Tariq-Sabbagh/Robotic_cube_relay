"""One nonblocking state machine for each robot."""

import math
import uuid

from arena import (
    CAMERA_FORWARD, CUBE_COLORS, CUBE_STATIONS, EAST_CROSSING, FAR_DOCK, FAR_LOOK, FAR_PAD,
    FLOOR_CUBE_Z, NEAR_DOCK, NEAR_LOOK, NEAR_PAD, PAIR_INDEX, RELAY_FAR, RELAY_NEAR, STATION_Y,
    TILE_X, TILE_Y, WEST_CROSSING, destination_point, facing_dock, pair_pad, placement_route,
)
from vision import jobs_from_tiles


class Mission:
    def __init__(self, movement, arm, camera, radio, stage, cargo):
        self.movement = movement
        self.log = radio.log
        self.role = radio.role
        self.total = 1 if stage == "one" else 4
        self.pair = stage == "bonus"
        self.cargo = cargo
        self.offer_timeout = 290.0 if self.pair else 150.0
        self.arm = arm
        self.camera = camera
        self.radio = radio

        self.run_id = uuid.uuid4().hex if self.role == 1 else None
        self.outgoing = (0, "", "start")
        self.state = "read board" if self.role == 1 else "wait for start"
        self.deadline = 110.0
        self.route_index = 0
        self.arrived_at = None
        self.result = None

        self.tiles = []
        self.tile_arrival = None
        self.tile_deadline = None
        self.jobs = []
        self.index = 1
        self.color = ""
        self.zone = ""
        self.cube_position = None
        self.unused_stations = list(CUBE_STATIONS.values())
        self.stations_to_check = []
        self.station_read_until = 0.0

        self.on_plate = set()
        self.delivery_entry = []

    def go(self, state, now, timeout=65.0):
        self.state = state
        self.deadline = now + timeout
        self.route_index = 0
        self.arrived_at = None
        self.log(f"STATE robot_{self.role} {self.index} {state}")

    def report(self, phase, color=""):
        self.outgoing = (self.index, color, phase)

    def report_handoff(self, phase):
        if self.pair:
            self.report("pair_" + phase)
        else:
            self.report(phase, self.color)

    def peer_handoff(self, phase):
        if self.pair:
            return self.radio.matches(self.run_id, PAIR_INDEX, "pair_" + phase, "")
        return self.radio.matches(self.run_id, self.index, phase, self.color)

    def fail(self, reason):
        self.movement.stop()
        self.arm.stop()
        self.report("fault", self.color)
        self.result = f"FAIL {self.state}: {reason}"

    def finish(self):
        self.movement.stop()
        self.result = f"PASS {self.total} cube(s)"

    def drive(self, targets, now, speed=0.20, loaded=False):
        """Follow one base target at a time and let the pose settle at each one."""
        if loaded and not self.arm.holding():
            self.fail("gripper feedback indicates a lost cube")
            return False
        if self.arrived_at is None:
            if self.movement.dock(targets[self.route_index], speed):
                self.arrived_at = now
            return False
        if now - self.arrived_at < 0.20:
            return False
        self.arrived_at = None
        self.route_index += 1
        return self.route_index == len(targets)

    def read_board(self, now):
        """Move the camera over each of the eight tiles and wait for a clear color."""
        if len(self.tiles) == 8:
            return True
        if self.tile_deadline is None:
            self.tile_deadline = now + 28.0
        tile = len(self.tiles)
        if now > self.tile_deadline:
            self.fail(f"could not read tile {tile + 1}")
        elif self.tile_arrival is None:
            if self.movement.dock((TILE_X[tile], TILE_Y + CAMERA_FORWARD, -math.pi / 2)):
                self.tile_arrival = now
        elif now - self.tile_arrival >= 0.16:
            color = self.camera.tile_color()
            if color is not None:
                self.tiles.append(color)
                self.tile_arrival = None
                self.tile_deadline = now + 12.0
        return len(self.tiles) == 8

    def start_pickup(self, now):
        self.color, self.zone = self.jobs[self.index - 1]
        self.stations_to_check = self.unused_stations.copy()
        first_station = CUBE_STATIONS[self.color]
        if first_station in self.stations_to_check:
            self.stations_to_check.remove(first_station)
            self.stations_to_check.insert(0, first_station)
        self.go("look at station", now)

    def see_cube(self, point, next_state, now):
        position = self.camera.cube_position(self.color, point)
        if position is None:
            return False
        self.cube_position = position
        self.go(next_state, now)
        return True

    def start_pair_pad(self, state, near, picking, now):
        """Prepare to load or unload both cubes at one platform edge."""
        self.pad_near = near
        self.pad_pick = picking
        # In split mode the held cube must be set down before retrieving the plate cube.
        self.pad_slots = [0, 1] if picking or self.cargo == "plate" else [1, 0]
        self.pad_step = "look" if picking else "dock"
        self.go(state, now, 115.0)

    def next_pad_slot(self):
        self.pad_slots.pop(0)
        self.route_index = 0
        self.arrived_at = None
        self.pad_step = "look" if self.pad_pick else "dock"
        return not self.pad_slots

    def step_pair_pad(self, now):
        """Look, dock and handle one cube at a time, keeping both in the batch."""
        slot = self.pad_slots[0]
        point = pair_pad(self.pad_near, slot)
        if self.role == 1:
            heading = 0.0 if self.pad_near else math.pi
            reach = 0.395
        else:
            heading = math.pi if self.pad_near else 0.0
            reach = 0.36

        if self.pad_step == "look":
            if self.drive([facing_dock(point, heading, 0.42)], now, 0.12):
                self.route_index = 0
                self.pad_step = "find"
        elif self.pad_step == "find":
            colors = (self.jobs[slot][0],) if self.role == 1 else CUBE_COLORS
            for color in colors:
                position = self.camera.cube_position(color, point)
                if position is not None:
                    self.cube_position = position
                    self.pad_step = "dock"
                    break
        elif self.pad_step == "dock":
            holding_for_placement = not self.pad_pick and slot not in self.on_plate
            if self.drive([facing_dock(point, heading, reach)], now, 0.12, loaded=holding_for_placement):
                if self.pad_pick:
                    self.arm.start(self.cube_position, True, now)
                    self.pad_step = "pick"
                elif slot in self.on_plate:
                    self.arm.start_plate(slot, True, now)
                    self.pad_step = "retrieve"
                else:
                    self.arm.start(point, False, now)
                    self.pad_step = "place"
        elif self.arm.step(now):
            if self.pad_step == "pick" and (slot == 0 or self.cargo == "plate"):
                self.arm.start_plate(slot, False, now)
                self.pad_step = "store"
            elif self.pad_step == "retrieve":
                self.on_plate.remove(slot)
                self.arm.start(point, False, now)
                self.pad_step = "place"
            else:
                if self.pad_step == "store":
                    self.on_plate.add(slot)
                return self.next_pad_slot()
        return False

    def start_pair_delivery(self, now):
        self.index = 1
        self.color, self.zone = self.jobs[0]
        self.delivery_entry = []
        self.go("deliver", now)

    def step_robot_1(self, now):
        # Read the task and collect the requested cube from a visually verified station.
        if self.state == "read board":
            if self.read_board(now) and self.radio.matches(self.run_id, 1, "ready"):
                try:
                    self.jobs = jobs_from_tiles(self.tiles)
                except ValueError as error:
                    self.fail(str(error))
                    return
                self.log(f"BOARD {self.jobs}")
                self.start_pickup(now)
        elif self.state == "look at station":
            x = self.stations_to_check[0]
            if self.drive([(x, STATION_Y - CAMERA_FORWARD, math.pi / 2)], now):
                self.station_read_until = now + 1.0
                self.go("verify station cube", now)
        elif self.state == "verify station cube":
            x = self.stations_to_check[0]
            if self.see_cube((x, STATION_Y, FLOOR_CUBE_Z), "dock at cube", now):
                self.unused_stations.remove(x)
            elif now >= self.station_read_until:
                self.stations_to_check.pop(0)
                if self.stations_to_check:
                    self.go("look at station", now)
                else:
                    self.fail(f"could not find {self.color} at a pickup station")
        elif self.state == "dock at cube":
            x, y, _ = self.cube_position
            if self.drive([(x, y - 0.36, math.pi / 2)], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("pick", now)
        elif self.state == "pick":
            if self.arm.step(now):
                if not self.pair:
                    self.go("near dock", now)
                elif self.index == PAIR_INDEX and self.cargo == "split":
                    self.start_pair_pad("offer", near=True, picking=False, now=now)
                else:
                    self.arm.start_plate(self.index - 1, False, now)
                    self.go("store picked cube", now)
        elif self.state == "store picked cube":
            if self.arm.step(now):
                self.on_plate.add(self.index - 1)
                if self.index == 1:
                    self.index = PAIR_INDEX
                    self.start_pickup(now)
                else:
                    self.start_pair_pad("offer", near=True, picking=False, now=now)

        # Offer the load and cross only when Robot 2 accepts it.
        elif self.state == "near dock":
            if self.drive([NEAR_DOCK], now, 0.14, loaded=True):
                self.arm.start(NEAR_PAD, False, now)
                self.go("offer", now)
        elif self.state == "offer":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.go("clear near handoff", now)
        elif self.state == "clear near handoff":
            if self.drive([(-1.31, NEAR_PAD[1], 0.0)], now, 0.12):
                self.report_handoff("offered")
                self.go("wait for acceptance", now)
        elif self.state == "wait for acceptance":
            if self.peer_handoff("accepted"):
                if self.on_plate or self.arm.holding():
                    self.fail("crossing requires an empty plate and gripper")
                else:
                    self.go("cross empty", now)
        elif self.state == "cross empty":
            if self.drive([WEST_CROSSING, EAST_CROSSING, FAR_LOOK], now):
                self.report_handoff("far_dock")
                self.go("wait for returned load", now)
        elif self.state == "wait for returned load":
            if self.peer_handoff("presented"):
                if self.pair:
                    self.start_pair_pad("receive", near=False, picking=True, now=now)
                else:
                    self.see_cube(FAR_PAD, "far dock", now)
        elif self.state == "far dock":
            if self.drive([FAR_DOCK], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("receive", now)
        elif self.state == "receive":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.report_handoff("received")
                self.go("carry pair away" if self.pair else "deliver", now)

        # Deliver in board order. The first two share one crossing in bonus mode.
        elif self.state == "carry pair away":
            if self.drive([(1.36, 0.66, math.pi / 2)], now, 0.12, loaded=self.cargo == "split"):
                if self.cargo == "split":
                    self.arm.start_plate(1, False, now)
                    self.go("store second cube", now)
                else:
                    self.start_pair_delivery(now)
        elif self.state == "store second cube":
            if self.arm.step(now):
                self.on_plate.add(1)
                self.start_pair_delivery(now)
        elif self.state == "deliver":
            point = destination_point(self.jobs, self.index)
            route = placement_route(point)
            if self.pair:
                if self.drive(self.delivery_entry + route, now, 0.13):
                    self.arm.start_plate(self.index - 1, True, now)
                    self.go("retrieve for delivery", now)
            elif self.drive(route, now, 0.14, loaded=True):
                self.arm.start(point, False, now)
                self.go("place", now)
        elif self.state == "retrieve for delivery":
            if self.arm.step(now):
                self.on_plate.remove(self.index - 1)
                self.arm.start(destination_point(self.jobs, self.index), False, now)
                self.go("place", now)
        elif self.state == "place":
            if self.arm.step(now):
                self.log(f"DELIVERED {self.index} {self.color} -> {self.zone}")
                if self.index == self.total:
                    self.go("finish", now)
                elif self.pair and self.index == 1:
                    route = placement_route(destination_point(self.jobs, self.index))
                    self.delivery_entry = list(reversed(route[:-1]))
                    self.index = PAIR_INDEX
                    self.color, self.zone = self.jobs[1]
                    self.go("deliver", now)
                else:
                    self.go("return empty", now)
        elif self.state == "return empty":
            route = placement_route(destination_point(self.jobs, self.index))
            if self.drive([*reversed(route[:-1]), EAST_CROSSING, WEST_CROSSING], now):
                self.go("wait for next cube", now)
        elif self.state == "wait for next cube":
            if self.radio.matches(self.run_id, self.index + 1, "ready"):
                self.index += 1
                self.pair = False
                self.start_pickup(now)
        elif self.state == "finish":
            if self.radio.matches(self.run_id, self.index, "clear"):
                self.report("complete", self.color)
                self.finish()

    def step_robot_2(self, now):
        if self.state == "wait for start":
            start = self.radio.latest
            if start and start["phase"] == "start" and start["index"] == 0:
                self.run_id = start["run"]
                self.report("ready")
                self.go("near observation dock", now)
        elif self.state == "near observation dock":
            if self.drive([(0, 0.10, math.pi), NEAR_LOOK], now, 0.12):
                self.report("ready")
                self.go("wait for offer", now, self.offer_timeout)

        # The driving and ROS sequence is shared by the single cube and the pair.
        elif self.state == "wait for offer":
            if self.pair:
                if self.peer_handoff("offered"):
                    self.index = PAIR_INDEX
                    self.start_pair_pad("accept", near=True, picking=True, now=now)
            elif self.radio.matches(self.run_id, self.index, "offered"):
                self.color = self.radio.latest["color"]
                self.see_cube(NEAR_PAD, "near dock", now)
        elif self.state == "near dock":
            if self.drive([RELAY_NEAR], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("accept", now)
        elif self.state == "accept":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.report_handoff("accepted")
                self.go("relay on platform", now)
        elif self.state == "relay on platform":
            speed = 0.10 if self.pair else 0.12
            carrying_in_gripper = not self.pair or self.cargo == "split"
            if self.drive([(0, 0.12, 0.0), RELAY_FAR], now, speed, loaded=carrying_in_gripper):
                self.go("wait for far dock", now)
        elif self.state == "wait for far dock":
            if self.peer_handoff("far_dock"):
                if self.pair:
                    self.start_pair_pad("present", near=False, picking=False, now=now)
                else:
                    self.arm.start(FAR_PAD, False, now)
                    self.go("present", now)
        elif self.state == "present":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.go("clear far handoff", now)
        elif self.state == "clear far handoff":
            if self.drive([(0.10, FAR_PAD[1], 0.0)], now, 0.12):
                self.report_handoff("presented")
                self.go("wait for receipt", now)
        elif self.state == "wait for receipt":
            if self.peer_handoff("received"):
                self.go("reset relay", now)
        elif self.state == "reset relay":
            if self.index == self.total:
                if self.drive([(0, 0, math.pi)], now, 0.12):
                    self.report("clear")
                    self.go("wait for completion", now)
            elif self.drive([(0, 0.10, math.pi), NEAR_LOOK], now, 0.12):
                self.index += 1
                self.pair = False
                self.report("ready")
                self.go("wait for offer", now, self.offer_timeout)
        elif self.state == "wait for completion":
            if self.radio.matches(self.run_id, self.index, "complete", self.color):
                self.finish()

    def step(self, now):
        if self.run_id is not None:
            self.radio.send(self.run_id, *self.outgoing, now)
        if self.result or now < 0.5:
            return
        if self.radio.latest and self.radio.latest["run"] == self.run_id and self.radio.latest["phase"] == "fault":
            self.fail("peer reported a fault")
        elif now > self.deadline:
            self.fail("timed out")
        elif self.arm.error:
            self.fail(self.arm.error)
        elif self.role == 1:
            self.step_robot_1(now)
        else:
            self.step_robot_2(now)
