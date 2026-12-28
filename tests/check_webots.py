"""Run repeatable simulation checks from a sourced Jazzy workspace."""

import argparse
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import tempfile
import time


WORLD = Path(__file__).resolve().parents[1] / "worlds/cube_relay.wbt"
RELAY_PASSES = [
    "RELAY robot_1 PASS 4 cube(s)", "RELAY robot_2 PASS 4 cube(s)",
    "RELAY_OBSERVER PASS 4 cube(s), 7 empty crossing(s), both ROS topics",
]
PALETTE = {
    "yellow": "0.92 0.66 0.045",
    "red": "0.76 0.085 0.075",
    "green": "0.10 0.46 0.24",
    "blue": "0.075 0.31 0.73",
}


def reorder_tiles(source):
    pattern = r"(DEF TILE_0[12] Pose \{[^}]*?baseColor )([\d. ]+?)( roughness)"
    colors = [match.group(2) for match in re.finditer(pattern, source)]
    if len(colors) != 2:
        raise ValueError("could not locate the first two editable tiles")
    reordered = iter(reversed(colors))
    return re.sub(pattern, lambda match: match.group(1) + next(reordered) + match.group(3), source)


def paint(source, node, rgb):
    pattern = rf"(DEF {node} (?:Pose|Solid) \{{[^}}]*?baseColor )([\d. ]+?)( roughness)"
    updated, count = re.subn(pattern, lambda match: match.group(1) + rgb + match.group(3), source)
    if count != 1:
        raise ValueError(f"expected one editable color field for {node}, found {count}")
    return updated


def paint_board(source, pickups, destinations):
    for index, color in enumerate(pickups + destinations, 1):
        source = paint(source, f"TILE_{index:02}", PALETTE[color])
    return source


def check_color_variations():
    source = WORLD.read_text()
    # Change only the visible color of each cube. Its DEF name and station stay fixed.
    recolored = source
    for original, color in zip(PALETTE, ("blue", "green", "yellow", "red")):
        recolored = paint(recolored, f"CUBE_{original.upper()}", PALETTE[color])
    cases = (
        (
            "All eight tiles changed", source,
            ("blue", "red", "yellow", "green"), ("yellow", "blue", "red", "green"),
        ),
        (
            "All four cubes recolored and board changed", recolored,
            ("red", "blue", "green", "yellow"), ("red", "yellow", "green", "blue"),
        ),
    )
    with tempfile.TemporaryDirectory(prefix="cube-relay-colors-") as directory:
        world = Path(directory) / "variant.wbt"
        for label, scene, pickups, destinations in cases:
            print(label, flush=True)
            world.write_text(paint_board(scene, pickups, destinations))
            deliveries = [
                f"DELIVERED {index} {cube} -> {zone}"
                for index, (cube, zone) in enumerate(zip(pickups, destinations), 1)
            ]
            run_stage("relay", [*RELAY_PASSES, *deliveries], world, observe=True)

        print("Duplicate pickup color on the board", flush=True)
        world.write_text(paint(source, "TILE_02", PALETTE["yellow"]))
        run_stage("relay", [
            "RELAY robot_1 FAIL read: expected each pickup color once",
            "RELAY robot_2 FAIL wait for offer: peer reported a fault",
        ], world, expect_fault=True)

        print("Requested cube color missing from the stations", flush=True)
        world.write_text(paint(source, "CUBE_YELLOW", "0.35 0.35 0.35"))
        run_stage("relay", [
            "RELAY robot_1 FAIL verify station cube: could not find yellow at a pickup station",
            "RELAY robot_2 FAIL wait for offer: peer reported a fault",
        ], world, expect_fault=True)


def check_bonus():
    expected = [
        "BONUS robot_1 PASS 4 cube(s)", "BONUS robot_2 PASS 4 cube(s)",
        "RELAY_OBSERVER PASS 4 cube(s), 5 empty crossing(s), both ROS topics, pair carried and received together",
    ]
    original = [*expected, "DELIVERED 1 yellow -> blue", "DELIVERED 2 green -> green"]
    for cargo in ("plate", "split"):
        print(f"Bonus with original board, cargo={cargo}", flush=True)
        run_stage("bonus", [*original, f"together ({cargo},"], observe=True, cargo=cargo)

    print("Bonus with changed pickup and destination order", flush=True)
    with tempfile.TemporaryDirectory(prefix="cube-relay-bonus-") as directory:
        world = Path(directory) / "bonus-board.wbt"
        world.write_text(paint_board(
            WORLD.read_text(), ("blue", "red", "yellow", "green"), ("red", "blue", "yellow", "green")
        ))
        run_stage("bonus", [*expected, "together (plate,", "DELIVERED 1 blue -> red", "DELIVERED 2 red -> blue"],
                  world, observe=True, cargo="plate")


def check_native():
    """Let Webots start both local controllers and the test observer."""
    project = WORLD.parents[1]
    source = WORLD.read_text()
    for stage, crossings in (("relay", 7), ("bonus", 5)):
        print(f"Webots local controller, {stage}", flush=True)
        with tempfile.TemporaryDirectory(prefix="cube-relay-native-") as directory:
            fixture = Path(directory)
            controllers = fixture / "controllers"
            controllers.mkdir()
            (controllers / "cube_relay_controller").symlink_to(project / "controllers/cube_relay_controller")
            observer = controllers / "native_observer"
            observer.mkdir()
            (observer / "native_observer.py").symlink_to(project / "tests/native_observer.py")
            worlds = fixture / "worlds"
            worlds.mkdir()
            world = worlds / WORLD.name
            scene = source
            if stage == "bonus":
                scene = scene.replace('controller "cube_relay_controller"',
                                      'controller "cube_relay_controller"\n  controllerArgs ["bonus"]')
            world.write_text(scene + '\nRobot {\n  name "relay_observer"\n  supervisor TRUE\n'
                             f'  controller "native_observer"\n  controllerArgs ["{stage}"]\n}}\n')
            env = test_environment()
            env["XDG_CONFIG_HOME"] = str(fixture / "config")
            webots = Path(env["ROS2_WEBOTS_HOME"]) / "webots"
            command = [str(webots), "--batch", "--minimize", "--no-rendering", "--mode=fast",
                       "--stdout", "--stderr", str(world)]
            expected = [
                f"{stage.upper()} robot_1 PASS 4 cube(s)", f"{stage.upper()} robot_2 PASS 4 cube(s)",
                f"RELAY_OBSERVER PASS 4 cube(s), {crossings} empty crossing(s), both ROS topics",
            ]
            if stage == "bonus":
                expected.append("pair carried and received together (plate,")
            check_run(command, expected, env, stage)


def test_environment():
    env = os.environ.copy()
    env.setdefault("ROS2_WEBOTS_HOME", "/usr/local/webots")
    env["ROS_DOMAIN_ID"] = "73"
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    return env


def run_stage(stage, expected, world=WORLD, observe=False, expect_fault=False, cargo="plate"):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    command = [
        "ros2", "launch", "cube_relay", "relay.launch.py",
        "gui:=false", "mode:=fast", f"port:={port}", f"stage:={stage}", f"world:={world}",
        f"observe:={'true' if observe else 'false'}", f"cargo:={cargo}",
    ]
    check_run(command, expected, test_environment(), stage, expect_fault)


def check_run(command, expected, env, stage, expect_fault=False):
    with tempfile.TemporaryDirectory(prefix="cube-relay-check-") as directory:
        log_path = Path(directory) / "launch.log"
        with log_path.open("w") as output:
            process = subprocess.Popen(
                command, stdout=output, stderr=subprocess.STDOUT, env=env, start_new_session=True
            )
            try:
                deadline = time.monotonic() + 110
                while time.monotonic() < deadline:
                    log = log_path.read_text(errors="replace")
                    if all(marker in log for marker in expected):
                        for line in log.splitlines():
                            if any(marker in line for marker in expected):
                                print(line)
                        return
                    if re.search(r"Traceback|\[ERROR\]", log) or (
                        not expect_fault and re.search(r"(?:ARM|VISION|MOTION|ONE|RELAY|BONUS).*\bFAIL\b", log)
                    ):
                        break
                    if process.poll() is not None:
                        break
                    time.sleep(0.2)
                raise RuntimeError(f"{stage} did not pass\n{log}")
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", choices=["motion", "arm", "vision", "one", "relay", "colors", "bonus", "native"])
    parser.add_argument("--repeat", type=int, default=3, help="number of full original-board runs")
    args = parser.parse_args()
    stage = args.stage
    if stage == "motion":
        run_stage(stage, ["MOTION robot_1 PASS", "MOTION robot_2 PASS"])
    elif stage == "arm":
        run_stage(stage, ["ARM robot_1 PASS", "ARM_OBSERVER PASS"])
    elif stage == "vision":
        run_stage(stage, ["VISION robot_1 PASS yellow->blue, green->green, red->yellow, blue->red"])
        with tempfile.TemporaryDirectory(prefix="cube-relay-board-") as directory:
            world = Path(directory) / "reordered.wbt"
            world.write_text(reorder_tiles(WORLD.read_text()))
            run_stage(stage, ["VISION robot_1 PASS green->blue, yellow->green, red->yellow, blue->red"], world)
    elif stage == "one":
        run_stage(stage, [
            "ONE robot_1 PASS", "ONE robot_2 PASS",
            "RELAY_OBSERVER PASS 1 cube(s), 1 empty crossing(s), both ROS topics",
        ], observe=True)
    elif stage == "colors":
        check_color_variations()
    elif stage == "bonus":
        check_bonus()
    elif stage == "native":
        check_native()
    elif stage == "relay":
        for run in range(args.repeat):
            print(f"Original board, run {run + 1}/{args.repeat}", flush=True)
            run_stage(stage, RELAY_PASSES, observe=True)
        with tempfile.TemporaryDirectory(prefix="cube-relay-board-") as directory:
            print("Reordered board", flush=True)
            reordered = Path(directory) / "reordered.wbt"
            source = WORLD.read_text()
            reordered.write_text(reorder_tiles(source))
            run_stage(stage, [*RELAY_PASSES, "DELIVERED 1 green -> blue"], reordered, observe=True)

            print("Four cubes assigned to the same zone", flush=True)
            shared = Path(directory) / "shared-zone.wbt"
            shared.write_text(re.sub(
                r"(DEF TILE_0[5-8] Pose \{[^}]*?baseColor )([\d. ]+?)( roughness)",
                r"\g<1>0.075 0.31 0.73\3", source,
            ))
            run_stage(stage, [*RELAY_PASSES, "DELIVERED 4 blue -> blue"], shared, observe=True)

            print("Unreadable tile", flush=True)
            unreadable = Path(directory) / "unreadable.wbt"
            unreadable.write_text(re.sub(
                r"(DEF TILE_01 Pose \{[^}]*?baseColor )([\d. ]+?)( roughness)",
                r"\g<1>0.35 0.35 0.35\3", source, count=1,
            ))
            run_stage(stage, [
                "RELAY robot_1 FAIL read: could not read tile 1",
                "RELAY robot_2 FAIL wait for offer: peer reported a fault",
            ], unreadable, expect_fault=True)
        check_color_variations()


if __name__ == "__main__":
    main()
