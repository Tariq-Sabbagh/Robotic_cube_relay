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


def reorder_tiles(source):
    pattern = r"(DEF TILE_0[12] Pose \{[^}]*?baseColor )([\d. ]+?)( roughness)"
    colors = [match.group(2) for match in re.finditer(pattern, source)]
    if len(colors) != 2:
        raise ValueError("could not locate the first two editable tiles")
    reordered = iter(reversed(colors))
    return re.sub(pattern, lambda match: match.group(1) + next(reordered) + match.group(3), source)


def run_stage(stage, expected, world=WORLD, observe=False):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    env = os.environ.copy()
    env.setdefault("ROS2_WEBOTS_HOME", "/usr/local/webots")
    env["ROS_DOMAIN_ID"] = "73"
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    command = [
        "ros2", "launch", "cube_relay", "relay.launch.py",
        "gui:=false", "mode:=fast", f"port:={port}", f"stage:={stage}", f"world:={world}",
        f"observe:={'true' if observe else 'false'}",
    ]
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
                    if re.search(r"Traceback|\[ERROR\]|(?:ARM|VISION|MOTION|ONE|RELAY).*\bFAIL\b", log):
                        break
                    if all(marker in log for marker in expected):
                        for line in log.splitlines():
                            if any(marker in line for marker in expected):
                                print(line)
                        return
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
    parser.add_argument("stage", choices=["motion", "arm", "vision", "one"])
    stage = parser.parse_args().stage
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


if __name__ == "__main__":
    main()
