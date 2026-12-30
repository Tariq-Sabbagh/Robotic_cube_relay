"""Test observer. Controllers never receive positions from this supervisor."""

import math
import os

import rclpy
from std_msgs.msg import String

from .arena import CUBE_COLORS, FAR_PAD, NEAR_PAD, destination_point
from .arm import PLATE_SLOTS
from .bonus import PAIR_INDEX, pair_pad
from .status import read_status


class TrialObserver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.cube = self.robot.getFromDef("CUBE_YELLOW")
        self.highest = 0.0
        self.stable_since = None
        self.reported = False

    def stop(self):
        pass

    def step(self):
        if self.reported:
            return
        now = self.robot.getTime()
        x, y, z = self.cube.getPosition()
        self.highest = max(self.highest, z)
        if self.highest > 0.17 and math.dist((x, y, z), NEAR_PAD) < 0.035:
            if self.stable_since is None:
                self.stable_since = now
            elif now - self.stable_since > 1.0:
                print(f"ARM_OBSERVER PASS cube peak {self.highest:.3f} m, resting at {(x, y, z)}", flush=True)
                self.reported = True
        else:
            self.stable_since = None
        if now > 47.0 and not self.reported:
            print(f"ARM_OBSERVER FAIL cube peak {self.highest:.3f} m, now at {(x, y, z)}", flush=True)
            self.reported = True


class RelayObserver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        stage = os.getenv("CUBE_RELAY_STAGE")
        self.total = 1 if stage == "one" else 4
        self.jobs = None
        self.cargo = os.getenv("CUBE_RELAY_CARGO") if stage == "bonus" else None
        self.pair_stage = 0
        self.pair_start = None
        self.pair_lost_since = None
        self.pads_stable_since = None
        self.pair_error = 0.0
        self.first = self.robot.getFromDef("ROBOT_1")
        self.second = self.robot.getFromDef("ROBOT_2")
        self.side = -1
        self.crossings = 0
        self.lifted = []
        self.pad_times = {}
        self.at_pad = set()
        self.msgs = set()
        self.stable_since = None
        self.reported = False
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("relay_verification")
        self.subscriptions = [
            self.node.create_subscription(
                String, f"/cube_relay/robot{role}/status",
                lambda message, role=role: self.receive(role, message), 10,
            )
            for role in (1, 2)
        ]

    def read_board(self):
        # The zones keep their colors even when the cubes are repainted.
        color_keys = {
            self.color_rgb(self.robot.getFromDef(f"ZONE_{color.upper()}"), 1): color
            for color in CUBE_COLORS
        }
        cube_nodes = [self.robot.getFromDef(f"CUBE_{color.upper()}") for color in CUBE_COLORS]
        self.cubes = {color_keys[self.color_rgb(node)]: node for node in cube_nodes}
        tiles = [
            color_keys[self.color_rgb(self.robot.getFromDef(f"TILE_{index:02}"))]
            for index in range(1, 9)
        ]
        self.jobs = list(zip(tiles[:4], tiles[4:]))[:self.total]

    def stop(self):
        self.node.destroy_node()

    @staticmethod
    def color_rgb(node, shape_index=0):
        shape = node.getField("children").getMFNode(shape_index)
        appearance = shape.getField("appearance").getSFNode()
        return tuple(appearance.getField("baseColor").getSFColor())

    def receive(self, role, message):
        status = read_status(message.data)
        if status is not None:
            self.msgs.add((role, status["index"], status["phase"], status["color"]))

    def finish(self, result):
        print(f"RELAY_OBSERVER {result}", flush=True)
        self.reported = True

    @staticmethod
    def local_position(position, origin, rotation):
        delta = [cube - base for cube, base in zip(position, origin)]
        return tuple(sum(rotation[3 * row + axis] * delta[row] for row in range(3)) for axis in range(3))

    def track_pair(self, positions, now):
        if self.pair_stage == 5:
            return
        colors = [color for color, _ in self.jobs[:PAIR_INDEX]]
        if self.pair_stage in (1, 3):
            settled = all(
                math.dist(positions[color], pair_pad(self.pair_stage == 1, slot)) < 0.039
                and math.hypot(*self.cubes[color].getVelocity()[:3]) < 0.035
                for slot, color in enumerate(colors)
            )
            if not settled:
                self.pads_stable_since = None
            elif self.pads_stable_since is None:
                self.pads_stable_since = now
            elif now - self.pads_stable_since > 0.24:
                self.pair_stage += 1
                self.pads_stable_since = None
            return

        base = self.second if self.pair_stage == 2 else self.first
        origin = base.getPosition()
        rotation = base.getOrientation()
        expected = PLATE_SLOTS if self.cargo == "plate" else (PLATE_SLOTS[0], (0.35, 0.0, 0.085))
        error = max(
            math.dist(self.local_position(positions[color], origin, rotation), seat)
            for color, seat in zip(colors, expected)
        )
        aboard = error < 0.031
        if not aboard:
            if self.pair_start is not None:
                if self.pair_lost_since is None:
                    self.pair_lost_since = now
                elif now - self.pair_lost_since > 0.20:
                    self.finish(f"FAIL pair left its load positions on travel leg {self.pair_stage // 2 + 1}")
            return

        self.pair_lost_since = None
        speed = math.hypot(*base.getVelocity()[:2])
        if self.pair_start is None:
            if speed < 0.045:
                return
            self.pair_start = origin
        if speed >= 0.045:
            self.pair_error = max(self.pair_error, error)
        x, y, _ = origin
        finished = (x > -1.16 and 0.12 < y < 0.46, x > 0.25 and y > 0.16, x > 1.30 and y > 0.55)
        distance = (0.5, 0.42, 0.22)[self.pair_stage // 2]
        if finished[self.pair_stage // 2] and math.dist(self.pair_start, origin) > distance:
            self.pair_stage += 1
            self.pair_start = None

    def handoff_observed(self, index, color):
        events = ((1, "offered"), (2, "accepted"), (1, "far_dock"), (2, "presented"), (1, "received"))
        if self.cargo and index <= PAIR_INDEX:
            return self.pair_stage == 5 and all(
                (role, PAIR_INDEX, "pair_" + phase, "") in self.msgs for role, phase in events
            )
        return all((color, pad) in self.at_pad for pad in ("near", "far")) and all(
            (role, index, phase, color) in self.msgs for role, phase in events
        )

    def step(self):
        if self.reported:
            return
        if self.jobs is None:
            # Read on the first step because the panel can change colors before that.
            self.read_board()
        rclpy.spin_once(self.node, timeout_sec=0)
        now = self.robot.getTime()
        positions = {color: node.getPosition() for color, node in self.cubes.items()}
        if self.cargo:
            self.track_pair(positions, now)
            if self.reported:
                return
        x, y, _ = self.first.getPosition()
        if self.second.getPosition()[2] < 0.20:
            self.finish("FAIL Robot 2 left the raised platform")
            return
        if x * self.side < -0.08:
            if y > -1.10 or any(
                math.hypot(x - position[0], y - position[1]) < 0.52 and position[2] > 0.075
                for position in positions.values()
            ):
                self.finish("FAIL Robot 1 crossed outside the empty south route")
                return
            self.crossings += 1
            self.side *= -1
        for color, position in positions.items():
            if position[0] < 0 and position[2] > 0.13 and color not in self.lifted:
                self.lifted.append(color)
                if self.lifted != [job[0] for job in self.jobs[:len(self.lifted)]]:
                    self.finish(f"FAIL incorrect pickup order {self.lifted}")
                    return
            for label, pad in (("near", NEAR_PAD), ("far", FAR_PAD)):
                key = (color, label)
                if math.dist(position, pad) < 0.055 and math.hypot(*self.cubes[color].getVelocity()[:3]) < 0.04:
                    since = self.pad_times.setdefault(key, now)
                    if now - since > 0.24:
                        self.at_pad.add(key)
                else:
                    self.pad_times.pop(key, None)
        ready = all(
            math.dist(positions[color], destination_point(self.jobs, index)) < 0.06
            and math.hypot(*self.cubes[color].getVelocity()[:3]) < 0.025
            and self.handoff_observed(index, color)
            for index, (color, _) in enumerate(self.jobs, 1)
        )
        expected_crossings = 5 if self.cargo else self.total * 2 - 1
        if ready and self.crossings == expected_crossings:
            if self.stable_since is None:
                self.stable_since = now
            elif now - self.stable_since > 1.0:
                evidence = (
                    f", pair carried and received together ({self.cargo}, max travel offset {self.pair_error:.3f} m)"
                    if self.cargo else ""
                )
                self.finish(f"PASS {self.total} cube(s), {self.crossings} empty crossing(s), both ROS topics{evidence}")
        else:
            self.stable_since = None
        if now > (900 if self.cargo else 650) and not self.reported:
            self.finish(
                f"FAIL expected {self.jobs}, positions {positions}, pads {self.at_pad}, "
                f"crossings {self.crossings}, pair stage {self.pair_stage}"
            )
