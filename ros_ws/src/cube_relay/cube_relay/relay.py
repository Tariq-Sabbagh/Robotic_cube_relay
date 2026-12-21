"""The two relay roles. Each step both checks evidence and yields to Webots."""

import math
import uuid

from .arena import (
    CAMERA_FORWARD, CUBE_STATIONS, EAST_CROSSING, FAR_DOCK, FAR_LOOK, FAR_PAD,
    FLOOR_CUBE_Z, NEAR_DOCK, NEAR_LOOK, NEAR_PAD, RELAY_FAR, RELAY_NEAR,
    STATION_Y, WEST_CROSSING, destination_point, placement_route,
)
from .arm import Arm
from .status import RelayStatus
from .vision import TileReader, Vision, jobs_from_tiles


class Relay:
    def __init__(self, devices, node, role, total):
        self.devices = devices
        self.log = node.get_logger()
        self.role = role
        self.total = total
        self.arm = Arm(devices)
        self.vision = Vision(devices)
        self.radio = RelayStatus(node, role)
        self.reader = TileReader(devices, self.vision) if role == 1 else None
        self.run = uuid.uuid4().hex if role == 1 else None
        self.state = "read" if role == 1 else "wait_start"
        self.outgoing = (0, "", "start")
        self.index = 1
        self.jobs = []
        self.color = ""
        self.zone = ""
        self.cube_position = None
        self.unused_stations = list(CUBE_STATIONS.values())
        self.stations_to_check = []
        self.station_read_until = 0.0
        self.deadline = 110.0
        self.offer_timeout = 150.0
        self.arrived_at = None
        self.route_index = 0
        self.result = None

    def go(self, state, now, timeout=65.0):
        self.state = state
        self.deadline = now + timeout
        self.arrived_at = None
        self.route_index = 0
        self.log.info(f"STATE robot_{self.role} {self.index} {state}")

    def report(self, phase, color=None):
        self.outgoing = (self.index, self.color if color is None else color, phase)

    def fail(self, reason):
        self.devices.stop()
        self.arm.stop()
        self.report("fault")
        self.result = f"FAIL {self.state}: {reason}"

    def pass_run(self):
        self.devices.stop()
        self.result = f"PASS {self.total} cube(s)"

    def drive(self, targets, now, speed=0.20, loaded=False):
        if loaded and not self.arm.holding():
            self.fail("gripper feedback indicates a lost cube")
            return False
        if self.arrived_at is None:
            if self.devices.dock(targets[self.route_index], speed):
                self.arrived_at = now
            return False
        if now - self.arrived_at < 0.20:
            return False
        self.arrived_at = None
        self.route_index += 1
        return self.route_index == len(targets)

    def find_cube(self, point, now, next_state):
        observed = self.vision.cube_position(self.color, point)
        if observed is None:
            return False
        self.cube_position = observed
        self.go(next_state, now)
        return True

    def start_pickup_search(self, now):
        default_station = CUBE_STATIONS[self.color]
        self.stations_to_check = sorted(self.unused_stations, key=lambda x: x != default_station)
        self.go("look at station", now)

    def station_route(self, x):
        return [(x, STATION_Y - CAMERA_FORWARD, math.pi / 2)]

    def step(self, now):
        if self.run is not None:
            self.radio.send(self.run, *self.outgoing, now)
        if self.result or now < 0.5:
            return
        peer = self.radio.latest
        if peer and self.run == peer["run"] and peer["phase"] == "fault":
            self.fail("peer reported a fault")
        elif now > self.deadline:
            self.fail("timed out")
        elif self.arm.error:
            self.fail(self.arm.error)
        elif self.role == 1:
            self.robot_one(now)
        else:
            self.robot_two(now)

    def robot_one(self, now):
        if self.state == "read":
            self.reader.step(now)
            if self.reader.error:
                self.fail(self.reader.error)
            elif len(self.reader.colors) == 8 and self.radio.matches(self.run, 1, "ready"):
                try:
                    self.jobs = jobs_from_tiles(self.reader.colors)
                except ValueError as error:
                    self.fail(str(error))
                    return
                self.log.info(f"BOARD {self.jobs}")
                self.color, self.zone = self.jobs[0]
                self.start_pickup_search(now)
        elif self.state == "look at station":
            x = self.stations_to_check[0]
            if self.drive(self.station_route(x), now):
                self.station_read_until = now + 1.0
                self.go("verify station cube", now)
        elif self.state == "verify station cube":
            x = self.stations_to_check[0]
            if self.find_cube((x, STATION_Y, FLOOR_CUBE_Z), now, "dock at cube"):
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
            self.arm.step(now)
            if self.arm.done:
                self.go("near dock", now)
        elif self.state == "near dock":
            if self.drive([NEAR_DOCK], now, 0.14, loaded=True):
                self.arm.start(NEAR_PAD, False, now)
                self.go("offer on platform", now)
        elif self.state == "offer on platform":
            self.arm.step(now)
            if self.arm.done:
                self.go("clear near handoff", now)
        elif self.state == "clear near handoff":
            if self.drive([(-1.31, NEAR_DOCK[1], 0.0)], now, 0.12):
                self.report("offered")
                self.go("wait for acceptance", now)
        elif self.state == "wait for acceptance":
            if self.radio.matches(self.run, self.index, "accepted", self.color):
                if self.arm.holding():
                    self.fail("crossing requires an empty gripper")
                else:
                    self.go("cross empty", now)
        elif self.state == "cross empty":
            if self.drive([WEST_CROSSING, EAST_CROSSING, FAR_LOOK], now):
                self.report("far_dock")
                self.go("wait for returned cube", now)
        elif self.state == "wait for returned cube":
            if self.radio.matches(self.run, self.index, "presented", self.color):
                self.find_cube(FAR_PAD, now, "reach returned cube")
        elif self.state == "reach returned cube":
            if self.drive([FAR_DOCK], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("receive", now)
        elif self.state == "receive":
            self.arm.step(now)
            if self.arm.done:
                self.report("received")
                self.go("deliver", now)
        elif self.state == "deliver":
            point = destination_point(self.jobs, self.index)
            if self.drive(placement_route(point), now, 0.14, loaded=True):
                self.arm.start(point, False, now)
                self.go("place", now)
        elif self.state == "place":
            self.arm.step(now)
            if self.arm.done:
                self.log.info(f"DELIVERED {self.index} {self.color} -> {self.zone}")
                if self.index == self.total:
                    self.go("finish", now)
                else:
                    self.go("return empty", now)
        elif self.state == "return empty":
            route = placement_route(destination_point(self.jobs, self.index))
            if self.drive([*reversed(route[:-1]), EAST_CROSSING, WEST_CROSSING], now):
                self.go("wait for next cube", now)
        elif self.state == "wait for next cube":
            if self.radio.matches(self.run, self.index + 1, "ready"):
                self.index += 1
                self.color, self.zone = self.jobs[self.index - 1]
                self.start_pickup_search(now)
        elif self.state == "finish":
            if self.radio.matches(self.run, self.index, "clear"):
                self.report("complete")
                self.pass_run()

    def robot_two(self, now):
        if self.state == "wait_start":
            start = self.radio.latest
            if start and start["phase"] == "start" and start["index"] == 0:
                self.run = start["run"]
                self.report("ready", "")
                self.go("near observation dock", now)
        elif self.state == "near observation dock":
            if self.drive([(0, 0.10, math.pi), NEAR_LOOK], now, 0.12):
                self.report("ready", "")
                self.go("wait for offer", now, self.offer_timeout)
        elif self.state == "wait for offer":
            if self.radio.matches(self.run, self.index, "offered"):
                self.color = self.radio.latest["color"]
                self.find_cube(NEAR_PAD, now, "reach offered cube")
        elif self.state == "reach offered cube":
            if self.drive([RELAY_NEAR], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("acquire", now)
        elif self.state == "acquire":
            self.arm.step(now)
            if self.arm.done:
                self.report("accepted")
                self.go("relay on platform", now)
        elif self.state == "relay on platform":
            if self.drive([(0, 0.12, 0.0), RELAY_FAR], now, 0.12, loaded=True):
                self.go("wait for far dock", now)
        elif self.state == "wait for far dock":
            if self.radio.matches(self.run, self.index, "far_dock", self.color):
                self.arm.start(FAR_PAD, False, now)
                self.go("return cube", now)
        elif self.state == "return cube":
            self.arm.step(now)
            if self.arm.done:
                self.go("clear far handoff", now)
        elif self.state == "clear far handoff":
            if self.drive([(0.10, RELAY_FAR[1], 0.0)], now, 0.12):
                self.report("presented")
                self.go("wait for receipt", now)
        elif self.state == "wait for receipt":
            if self.radio.matches(self.run, self.index, "received", self.color):
                self.go("reset relay", now)
        elif self.state == "reset relay":
            if self.index == self.total:
                if self.drive([(0, 0, math.pi)], now, 0.12):
                    self.report("clear", "")
                    self.go("wait for completion", now)
            else:
                if self.drive([(0, 0.10, math.pi), NEAR_LOOK], now, 0.12):
                    self.index += 1
                    self.report("ready", "")
                    self.go("wait for offer", now, self.offer_timeout)
        elif self.state == "wait for completion":
            if self.radio.matches(self.run, self.index, "complete", self.color):
                self.pass_run()
