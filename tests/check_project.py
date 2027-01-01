"""Run temporary Webots worlds and verify real cube positions and ROS handoffs."""

import argparse
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time


PROJECT = Path(__file__).resolve().parents[1]
WORLD = PROJECT / "worlds/robotic_final_project.wbt"
PALETTE = {
    "yellow": "0.92 0.66 0.045",
    "green": "0.10 0.46 0.24",
    "red": "0.76 0.085 0.075",
    "blue": "0.075 0.31 0.73",
}

# This copy of the test runs as a Supervisor only inside a temporary world.
if len(sys.argv) > 1 and sys.argv[1] == "--observe":
    sys.path.insert(0, str(PROJECT / "controllers/cube_relay_controller"))
    from controller import Supervisor
    import rclpy
    from std_msgs.msg import String
    from arena import CUBE_COLORS, FAR_PAD, NEAR_PAD, PAIR_INDEX, destination_point, pair_pad
    from arm import PLATE_SLOTS
    from communication import read_status


class Observer:
    def __init__(self, robot, stage, cargo):
        self.robot = robot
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
        self.total = 1 if stage == "one" else 4
        self.jobs = list(zip(tiles[:4], tiles[4:]))[:self.total]
        self.cargo = cargo if stage == "bonus" else None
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
        self.run_id = None
        self.stable_since = None
        self.reported = False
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
        if status is None:
            return
        if role == 1 and status["phase"] == "start" and status["index"] == 0:
            self.run_id = status["run"]
        if status["run"] == self.run_id:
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


def observe(stage, cargo):
    rclpy.init(args=[])
    robot = Supervisor()
    observer = Observer(robot, stage, cargo)
    try:
        while robot.step(int(robot.getBasicTimeStep())) != -1:
            observer.step()
    finally:
        observer.stop()
        rclpy.try_shutdown()


def paint(scene, node, rgb):
    pattern = rf"(DEF {node} (?:Pose|Solid) \{{[^}}]*?baseColor )([\d. ]+?)( roughness)"
    scene, count = re.subn(pattern, lambda match: match[1] + rgb + match[3], scene)
    if count != 1:
        raise ValueError(f"Expected one baseColor for {node}, found {count}")
    return scene


def paint_board(scene, colors):
    for index, color in enumerate(colors, 1):
        scene = paint(scene, f"TILE_{index:02}", PALETTE[color])
    return scene


def wait_for_result(process, log_path, expected, delivery_count):
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        log = log_path.read_text(errors="replace")
        if all(marker in log for marker in expected):
            deliveries = re.findall(r"DELIVERED (\d+) ", log)
            if deliveries != [str(index) for index in range(1, delivery_count + 1)]:
                raise RuntimeError(f"Wrong delivery order: {deliveries}\n{log}")
            for line in log.splitlines():
                if any(marker in line for marker in expected):
                    print(line, flush=True)
            return
        if process.poll() is not None or re.search(r"Traceback|RELAY_OBSERVER FAIL", log):
            break
        if delivery_count and re.search(r"(?:RELAY|BONUS|ONE) robot_\d FAIL", log):
            break
        time.sleep(0.2)
    raise RuntimeError(f"Missing test result {expected}\n{log}")


def run_case(label, scene, stage="relay", cargo="plate", fault=None):
    """Run the actual local controller, optionally adding the read-only observer."""
    print(f"\n{label}", flush=True)
    total = 0 if fault else (1 if stage == "one" else 4)
    if fault:
        expected = [f"RELAY robot_1 FAIL {fault}", "RELAY robot_2 FAIL wait for offer: peer reported a fault"]
    else:
        crossings = 5 if stage == "bonus" else total * 2 - 1
        expected = [
            f"{stage.upper()} robot_1 PASS {total} cube(s)",
            f"{stage.upper()} robot_2 PASS {total} cube(s)",
            f"RELAY_OBSERVER PASS {total} cube(s), {crossings} empty crossing(s), both ROS topics",
        ]
    with tempfile.TemporaryDirectory(prefix="cube-relay-final-") as directory:
        root = Path(directory)
        controllers = root / "controllers"
        controllers.mkdir()
        (controllers / "cube_relay_controller").symlink_to(PROJECT / "controllers/cube_relay_controller")
        worlds = root / "worlds"
        worlds.mkdir()
        if total:
            observer = controllers / "test_observer"
            observer.mkdir()
            (observer / "test_observer.py").symlink_to(Path(__file__).resolve())
            scene += (
                '\nRobot { name "relay_observer" supervisor TRUE controller "test_observer"\n'
                f'  controllerArgs ["--observe" "{stage}" "{cargo}"]\n}}\n'
            )
        if stage != "relay":
            scene = scene.replace('controller "cube_relay_controller"',
                                  f'controller "cube_relay_controller"\n  controllerArgs ["{stage}" "{cargo}"]')
        world = worlds / WORLD.name
        world.write_text(scene)
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = "75"
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        env["XDG_CONFIG_HOME"] = str(root / "config")
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            port = listener.getsockname()[1]
        webots = shutil.which("webots")
        if webots is None:
            raise RuntimeError("Add Webots R2025a to PATH before starting the tests.")
        command = [webots, "--batch", "--minimize", "--no-rendering", "--mode=fast", "--stdout",
                   "--stderr", f"--port={port}", str(world)]
        log_path = root / "webots.log"
        with log_path.open("w") as log:
            process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            wait_for_result(process, log_path, expected, total)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("case", nargs="?", default="all",
                        choices=["all", "regular", "colors", "repeated", "bonus", "bonus-colors", "split", "one", "faults"])
    choice = parser.parse_args().case
    source = WORLD.read_text()
    changed = paint_board(source, ("blue", "red", "yellow", "green", "yellow", "blue", "red", "green"))
    for name, color in (("yellow", "blue"), ("red", "green"), ("green", "yellow"), ("blue", "red")):
        changed = paint(changed, f"CUBE_{name.upper()}", PALETTE[color])

    if choice in ("all", "regular"):
        run_case("Original board", source)
    if choice in ("all", "colors"):
        run_case("Changed board and recolored cubes", changed)
    if choice in ("all", "repeated"):
        repeated = paint_board(source, ("yellow", "green", "red", "blue", "blue", "blue", "blue", "blue"))
        run_case("Four cubes assigned to one zone", repeated)
    if choice in ("all", "bonus"):
        run_case("Bonus with both cubes on the rear plate", source, stage="bonus")
    if choice in ("all", "bonus-colors"):
        run_case("Bonus with changed board and recolored cubes", changed, stage="bonus")
    if choice in ("all", "split"):
        run_case("Bonus with one cube on the plate and one in the gripper", source, stage="bonus", cargo="split")
    if choice in ("all", "one"):
        run_case("First cube only", source, stage="one")
    if choice in ("all", "faults"):
        run_case("Unreadable first tile", paint(source, "TILE_01", "0.35 0.35 0.35"),
                 fault="read board: could not read tile 1")
        run_case("Duplicate pickup color", paint(source, "TILE_02", PALETTE["yellow"]),
                 fault="read board: expected each pickup color once")
        run_case("Missing yellow cube", paint(source, "CUBE_YELLOW", "0.35 0.35 0.35"),
                 fault="verify station cube: could not find yellow at a pickup station")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--observe":
        observe(sys.argv[2], sys.argv[3])
    else:
        main()
