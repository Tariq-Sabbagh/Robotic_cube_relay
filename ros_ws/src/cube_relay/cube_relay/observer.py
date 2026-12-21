"""Test observer. Controllers never receive positions from this supervisor."""

import math
import os

import rclpy
from std_msgs.msg import String

from .arena import CUBE_COLORS, FAR_PAD, NEAR_PAD, destination_point
from .bonus import PAIR_INDEX, POCKET_Y, TRAY_EAST, TRAY_FAR, TRAY_NEAR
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
        stage = os.getenv("CUBE_RELAY_STAGE")
        self.total = 1 if stage == "one" else 4
        self.jobs = list(zip(tiles[:4], tiles[4:]))[:self.total]
        self.tray = self.robot.getFromDef("PAIR_TRAY") if stage == "bonus" else None
        self.tray_stage = 0
        self.tray_lost_since = None
        self.tray_still_since = None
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

    def track_pair(self, positions, now):
        if self.tray_stage == 6:
            return
        origin = self.tray.getPosition()
        rotation = self.tray.getOrientation()
        seats = set()
        for color, _ in self.jobs[:PAIR_INDEX]:
            delta = [cube - tray for cube, tray in zip(positions[color], origin)]
            x, y, z = [sum(rotation[3 * row + axis] * delta[row] for row in range(3)) for axis in range(3)]
            if abs(x) < 0.038 and abs(abs(y) - POCKET_Y) < 0.033 and abs(z - 0.033) < 0.023:
                seats.add(y > 0)
        aboard = len(seats) == PAIR_INDEX
        if self.tray_stage and not aboard:
            if self.tray_lost_since is None:
                self.tray_lost_since = now
            elif now - self.tray_lost_since > 0.15:
                self.finish(f"FAIL separated the pair in carrier stage {self.tray_stage}")
        else:
            self.tray_lost_since = None

        x, _, z = origin
        if self.tray_stage in (0, 2, 4):
            moving_together = (
                -1.84 < x < -1.30 and z > 0.032,
                abs(x) < 0.25 and z > 0.152,
                1.42 < x < 2.00 and z > 0.032,
            )
            if aboard and moving_together[self.tray_stage // 2]:
                self.tray_stage += 1
            return
        rest = (TRAY_NEAR, TRAY_FAR, TRAY_EAST)[self.tray_stage // 2]
        settled = math.dist(origin, rest) < 0.037 and math.hypot(*self.tray.getVelocity()[:3]) < 0.035
        if settled and aboard:
            if self.tray_still_since is None:
                self.tray_still_since = now
            elif now - self.tray_still_since > 0.24:
                self.tray_stage += 1
                self.tray_still_since = None
        else:
            self.tray_still_since = None

    def handoff_observed(self, index, color):
        events = ((1, "offered"), (2, "accepted"), (1, "far_dock"), (2, "presented"), (1, "received"))
        if self.tray and index <= PAIR_INDEX:
            return self.tray_stage == 6 and all(
                (role, PAIR_INDEX, "pair_" + phase, "") in self.msgs for role, phase in events
            )
        return all((color, pad) in self.at_pad for pad in ("near", "far")) and all(
            (role, index, phase, color) in self.msgs for role, phase in events
        )

    def step(self):
        if self.reported:
            return
        rclpy.spin_once(self.node, timeout_sec=0)
        now = self.robot.getTime()
        positions = {color: node.getPosition() for color, node in self.cubes.items()}
        if self.tray:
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
        expected_crossings = 5 if self.tray else self.total * 2 - 1
        if ready and self.crossings == expected_crossings:
            if self.stable_since is None:
                self.stable_since = now
            elif now - self.stable_since > 1.0:
                evidence = ", pair carried and received together" if self.tray else ""
                self.finish(f"PASS {self.total} cube(s), {self.crossings} empty crossing(s), both ROS topics{evidence}")
        else:
            self.stable_since = None
        if now > 650 and not self.reported:
            self.finish(
                f"FAIL expected {self.jobs}, positions {positions}, pads {self.at_pad}, "
                f"crossings {self.crossings}, carrier stage {self.tray_stage}"
            )
